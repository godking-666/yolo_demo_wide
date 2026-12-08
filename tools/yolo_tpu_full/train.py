"""训练裁剪版 Tiny-YOLO:浮点训练(RepVGG 多分支) -> 融合 -> 校准 -> 2 的幂量化感知微调 -> 导出整数模型.

全画面版(yolo_tpu_full):训练图可以是 128x128(旧的中央裁剪数据)或 256x144(全画面采集),可混用;
同一批里尺寸相同,网络全卷积,导出的模型包与原版格式相同(固件照旧换算到 256x144).
--data 可给多个目录,逗号分隔;目录后加 *N 表示该目录训练集重复 N 次(新数据少时加权),例:
    python train.py --data D:/riscv/dataset_mix_w,D:/riscv/dataset_full1*3 --test-sessions mixw_t,full1_t --arch wide --out D:/riscv/yolo_fruit4_full_wide

    python tools/yolo_tpu/train.py --data D:/riscv/dataset --out D:/riscv/yolo_out --test-sessions s5
常用参数:
    --epochs 120 --qat-epochs 30      (4070 上几分钟)
    --classes cup,mouse,phone,book    (类别顺序;不给则按名字排序)
    --rot                             (相机俯拍时打开:额外做 90/180/270 度旋转增强)
先跑 autolabel.py 生成 labels.json.
输出 <out>/:model_float.pt、model_qat.pt、train_log.txt,然后自动调用 export.py 生成 model_pack/.
"""
import argparse
import json
import math
import random
import time
from pathlib import Path

import numpy as np
import torch
import torch.nn.functional as F

import common as K
import model as M


# ---------------------------------------------------------------- 数据
def parse_data(data):
    """'dirA,dirB*3' -> [(Path(dirA),1), (Path(dirB),3)]"""
    res = []
    for item in [x for x in str(data).split(',') if x]:
        rep = 1
        if '*' in item:
            item, r = item.rsplit('*', 1)
            rep = max(1, int(r))
        res.append((Path(item), rep))
    return res


def load_labels(data):
    """合并多个目录的 labels.json -> [(目录, 相对路径, 条目, 重复次数)]"""
    out = []
    for d, rep in parse_data(data):
        lab = json.loads((d / 'labels.json').read_text(encoding='utf-8'))
        out += [(d, rel, v, rep) for rel, v in lab.items()]
    return out


def load_split(data, classes, test_sessions):
    tr, te = [], []
    for root, rel, v, rep in load_labels(data):
        sess = rel.split('/')[0]
        img = K.read_rgb(root / rel)
        if v['label'] == 'background':
            tgt = []
        else:
            if v['label'] not in classes:
                continue
            if v.get('objects'):                                                 # 多类别:[[类别, x0, y0, x1, y1], ...]
                objs = [(o[0], o[1:]) for o in v['objects'] if o[0] in classes]
            else:                                                                # 一张图可有多个同类物体
                objs = [(v['label'], b) for b in (v.get('boxes') or [v['box']])]
            tgt = [(classes.index(c), float(x0), float(y0), float(x1) + 1, float(y1) + 1) for c, (x0, y0, x1, y1) in objs]
        if sess in test_sessions:
            te.append((img, tgt, rel))
        else:
            tr += [(img, tgt, rel)] * rep
    return tr, te


def size_groups(items):
    """按图像尺寸分组 -> {(h,w): [下标]};同一批训练必须同尺寸"""
    g = {}
    for i, it in enumerate(items):
        g.setdefault(it[0].shape[:2], []).append(i)
    return g


FLIP_MAP = {}          # 类别下标 -> 水平翻转后的类别下标(--flip-pairs 设置)
NO_FLIP = set()        # 含这些类别的图不做水平翻转(--no-flip,如限速数字)


def augment(imgs, tgts, rot):
    """imgs uint8 (B,H,W,3) numpy(同一批同尺寸,可以不是正方形);返回 float tensor (B,8,H,W) 与新的 targets(像素坐标)"""
    B = len(imgs)
    H, W = imgs[0].shape[:2]
    SW, SH = float(W), float(H)
    HSW, HSH = W / 2.0, H / 2.0
    square = (H == W)
    x = torch.from_numpy(np.stack(imgs)).float().permute(0, 3, 1, 2)       # B,3,H,W  0..255
    theta = torch.zeros(B, 2, 3)
    new_t = []
    for i in range(B):
        t = tgts[i]
        s = random.uniform(0.75, 1.3)                    # >1 放大
        flip = random.random() < 0.5 and not any(q[0] in NO_FLIP for q in t)
        r = (random.choice([0, 1, 2, 3]) if square else random.choice([0, 2])) if rot else 0   # 非正方形只转 180 度
        # 物体框在缩放后必须仍在画面内:按框求可行平移范围
        if t:
            k, x0, y0, x1, y1 = t[0]
            cx, cy = (x0 + x1) / 2 / HSW - 1, (y0 + y1) / 2 / HSH - 1    # [-1,1]
            hw, hh = (x1 - x0) / SW, (y1 - y0) / SH
            s = min(s, 0.95 / max(hw, hh, 1e-3))
            lo_x, hi_x = -1 + hw * s - cx * s, 1 - hw * s - cx * s
            lo_y, hi_y = -1 + hh * s - cy * s, 1 - hh * s - cy * s
            tx = random.uniform(lo_x, hi_x) if lo_x < hi_x else -cx * s
            ty = random.uniform(lo_y, hi_y) if lo_y < hi_y else -cy * s
        else:
            tx, ty = random.uniform(-0.3, 0.3), random.uniform(-0.3, 0.3)
        # 输出坐标 u = s*R*F*v + t  ->  grid_sample 需要逆变换 v = (R F)^-1 (u - t)/s
        A = np.eye(2)
        if flip:
            A = np.array([[-1.0, 0], [0, 1.0]]) @ A
        for _ in range(r):
            A = np.array([[0, -1.0], [1.0, 0]]) @ A
        Ainv = np.linalg.inv(A) / s
        theta[i, :, :2] = torch.from_numpy(Ainv).float()
        theta[i, :, 2] = torch.from_numpy(-Ainv @ np.array([tx, ty])).float()
        nt = []
        for (k, x0, y0, x1, y1) in t:
            if flip:
                k = FLIP_MAP.get(k, k)                        # 左转 <-> 右转 这类镜像类别翻转后要交换
            pts = np.array([[x0, y0], [x1, y0], [x0, y1], [x1, y1]]) / np.array([HSW, HSH]) - 1
            q = (s * (A @ pts.T)).T + np.array([tx, ty])
            q = (q + 1) * np.array([HSW, HSH])
            nx0, ny0 = np.clip(q.min(0), 0, [SW, SH])
            nx1, ny1 = np.clip(q.max(0), 0, [SW, SH])
            if nx1 - nx0 > 2 and ny1 - ny0 > 2:
                nt.append((k, float(nx0), float(ny0), float(nx1), float(ny1)))
        new_t.append(nt)
    grid = F.affine_grid(theta, (B, 3, H, W), align_corners=False)
    x = F.grid_sample(x, grid, mode='bilinear', padding_mode='border', align_corners=False)
    # 颜色:亮度/对比度/饱和度/白平衡/噪声(模拟自动曝光与灯光变化)
    br = torch.empty(B, 1, 1, 1).uniform_(0.7, 1.3)
    ct = torch.empty(B, 1, 1, 1).uniform_(0.7, 1.3)
    sa = torch.empty(B, 1, 1, 1).uniform_(0.6, 1.4)
    wb = torch.empty(B, 3, 1, 1).uniform_(0.9, 1.1)
    mean = x.mean(dim=(1, 2, 3), keepdim=True)
    x = (x - mean) * ct + mean
    gray = x.mean(dim=1, keepdim=True)
    x = (x - gray) * sa + gray
    x = x * br * wb + torch.randn_like(x) * random.uniform(0, 4)
    x = torch.clamp(torch.round(x), 0, 255)               # 回到 uint8 网格(与硬件输入同精度)
    return to_input(x), new_t


def to_input(x255):
    """(B,3,H,W) 0..255 -> (B,8,H,W) (u8-128)/128,后 5 通道 0"""
    B, _, H, W = x255.shape
    z = torch.zeros(B, 5, H, W, dtype=x255.dtype)
    return torch.cat([(x255 - 128.0) / 128.0, z], dim=1)


def plain_input(imgs):
    x = torch.from_numpy(np.stack(imgs)).float().permute(0, 3, 1, 2)
    return to_input(x)


# ---------------------------------------------------------------- 评估(浮点 / QAT / 整数共用)
def evaluate(dets_list, gts, ncls, iou_th=0.5, pairs_out=None):
    """dets_list[i] = [(score,cls,x0,y0,x1,y1)];gts[i] = [(cls,x0,y0,x1,y1)] 或 []

    pairs_out: 传入一个空 list 时,把每个候选框的 (分数, 是否命中真值) 追加进去,
               用来事后画"置信度—F1 / P / R"曲线(见 plot_f1.py)。默认 None,不产生任何开销。
    """
    n_obj = sum(1 for g in gts if g)
    n_bg = len(gts) - n_obj
    top_ok = cls_ok = miss = fp_bg = 0
    ious = []
    per = {c: [] for c in range(ncls)}
    npos = {c: 0 for c in range(ncls)}
    for d, g in zip(dets_list, gts):
        for gg in g:
            npos[gg[0]] += 1
        if not g:
            fp_bg += 1 if d else 0
            for x in d:
                per[x[1]].append((x[0], 0))
                if pairs_out is not None:
                    pairs_out.append((float(x[0]), 0))
            continue
        if not d:
            miss += 1
            continue
        best = d[0]
        gb = max(g, key=lambda gg: K.iou(best[2:], gg[1:]))       # 多个真值时和首选框最重合的那个比
        u = K.iou(best[2:], gb[1:])
        ious.append(u)
        cls_ok += best[1] == gb[0]
        top_ok += (best[1] == gb[0]) and u >= iou_th
        used = [False] * len(g)
        for x in d:
            hit = 0
            for j, gg in enumerate(g):
                if not used[j] and x[1] == gg[0] and K.iou(x[2:], gg[1:]) >= iou_th:
                    used[j] = True; hit = 1
                    break
            per[x[1]].append((x[0], hit))
            if pairs_out is not None:
                pairs_out.append((float(x[0]), hit))
    aps = []
    for c in range(ncls):
        if npos[c] == 0:
            continue
        v = sorted(per[c], key=lambda t: -t[0])
        tp = np.cumsum([t[1] for t in v]) if v else np.array([0])
        fp = np.cumsum([1 - t[1] for t in v]) if v else np.array([0])
        rec = tp / npos[c]
        prec = tp / np.maximum(tp + fp, 1e-9)
        ap = 0.0
        for r in np.linspace(0, 1, 11):            # VOC 11 点
            ap += (prec[rec >= r].max() if (rec >= r).any() else 0) / 11
        aps.append(ap)
    return dict(n_obj=n_obj, n_bg=n_bg,
                det_acc=round(top_ok / max(n_obj, 1), 4),       # 最高分框:类别对且 IoU>=0.5
                cls_acc=round(cls_ok / max(n_obj, 1), 4),       # 最高分框类别对
                miss=round(miss / max(n_obj, 1), 4),
                bg_fp=round(fp_bg / max(n_bg, 1), 4) if n_bg else None,
                mean_iou=round(float(np.mean(ious)) if ious else 0.0, 4),
                mAP50=round(float(np.mean(aps)) if aps else 0.0, 4))


@torch.no_grad()
def predict(net_fn, imgs, anchors, ncls, device, obj_thresh):
    res = [None] * len(imgs)
    groups = {}
    for i, im in enumerate(imgs):
        groups.setdefault(im.shape[:2], []).append(i)
    for idx in groups.values():
        for i in range(0, len(idx), 128):
            part = idx[i:i + 128]
            out = net_fn(plain_input([imgs[j] for j in part]).to(device)).cpu().numpy()
            for j, o in zip(part, out):
                res[j] = decode_float(o, anchors, ncls, obj_thresh)
    return res


def decode_float(o, anchors, ncls, obj_thresh):
    # 浮点输出复用整数解码器:把浮点当作 F=0 的"整数"
    return K.decode(o, 0, anchors, ncls, obj_thresh)


# ---------------------------------------------------------------- 主流程
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--data', default='D:/riscv/dataset')
    ap.add_argument('--out', default='D:/riscv/yolo_out')
    ap.add_argument('--test-sessions', default='', help='留作测试的场景,逗号分隔;默认最后一个场景')
    ap.add_argument('--classes', default='')
    ap.add_argument('--epochs', type=int, default=120)
    ap.add_argument('--qat-epochs', type=int, default=30)
    ap.add_argument('--batch', type=int, default=64)
    ap.add_argument('--lr', type=float, default=2e-3)
    ap.add_argument('--rot', action='store_true')
    ap.add_argument('--obj-thresh', type=float, default=0.5)
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--no-export', action='store_true')
    ap.add_argument('--flip-pairs', default='', help='水平翻转时互换的类别,如 turn_left:turn_right(逗号分隔多对)')
    ap.add_argument('--cls-ign', type=float, default=0.5, help='ignore 区域格子的类别损失权重(0 = 旧行为)')
    ap.add_argument('--no-flip', default='', help='含这些类别的图不做水平翻转(逗号分隔,如 limit_20,limit_40)')
    ap.add_argument('--arch', default='base', choices=sorted(K.ARCHES),
                    help='主干宽度:base = 后 4 层 64 通道;wide = 128 通道(需 v2 位流)')
    a = ap.parse_args()
    K.set_arch(a.arch)
    M.CLS_IGN_W = a.cls_ign
    random.seed(a.seed); np.random.seed(a.seed); torch.manual_seed(a.seed)
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    log = (out / 'train_log.txt').open('w', encoding='utf-8')

    def say(*s):
        t = ' '.join(str(x) for x in s)
        print(t); log.write(t + '\n'); log.flush()

    labels = load_labels(a.data)
    classes = [c for c in a.classes.split(',') if c] or sorted({v['label'] for _, _, v, _ in labels if v['label'] != 'background'})
    sessions = sorted({rel.split('/')[0] for _, rel, _, _ in labels})
    test_s = [s for s in a.test_sessions.split(',') if s] or [sessions[-1]]
    tr, te = load_split(a.data, classes, test_s)
    for pr in [x for x in a.flip_pairs.split(',') if x]:
        l, r = pr.split(':')
        if l in classes and r in classes:
            FLIP_MAP[classes.index(l)] = classes.index(r); FLIP_MAP[classes.index(r)] = classes.index(l)
    for c in [x for x in a.no_flip.split(',') if x]:
        if c in classes:
            NO_FLIP.add(classes.index(c))
    if NO_FLIP:
        say('不做水平翻转的类别', [classes[k] for k in sorted(NO_FLIP)])
    if FLIP_MAP:
        say('翻转互换类别', {classes[k]: classes[v] for k, v in FLIP_MAP.items()})
    if not te:
        raise SystemExit('测试集为空:检查 --test-sessions')
    say('类别', classes, '训练', len(tr), '测试', len(te), '测试场景', test_s, '结构', a.arch, K.ARCHES[a.arch])
    say('训练图尺寸', {'%dx%d' % (w, h): len(v) for (h, w), v in size_groups(tr).items()},
        '测试图尺寸', {'%dx%d' % (w, h): len(v) for (h, w), v in size_groups(te).items()})
    wh = np.array([[(q[3] - q[1]) / K.STRIDE, (q[4] - q[2]) / K.STRIDE] for _, t, _ in tr for q in t[:1]])
    anchors = M.kmeans_anchors(wh)
    say('anchors(网格单位)', [tuple(round(v, 2) for v in an) for an in anchors])
    ncls = len(classes)
    assert K.NA * (5 + ncls) <= 64, '类别太多(<=16)'
    dev = torch.device('cuda' if torch.cuda.is_available() else 'cpu')
    say('device', dev)

    net = M.TinyYolo(ncls).to(dev)
    opt = torch.optim.AdamW(net.parameters(), lr=a.lr, weight_decay=5e-4)
    tr_groups = size_groups(tr)
    nb_epoch = max(1, sum(len(v) // a.batch for v in tr_groups.values()))   # 每轮批数(各尺寸组分别成批)
    steps = nb_epoch * a.epochs
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, a.lr, total_steps=steps, pct_start=0.1)
    te_imgs = [x[0] for x in te]
    te_gts = [x[1] for x in te]

    def run_epochs(model_fwd, params, params_opt, sch, epochs, tag):
        for ep in range(epochs):
            t0 = time.time()
            batches = []
            for g in tr_groups.values():
                idx = list(g)
                random.shuffle(idx)
                batches += [idx[i:i + a.batch] for i in range(0, len(idx) - a.batch + 1, a.batch)]
            random.shuffle(batches)                      # 不同尺寸的批交替出现
            tot = 0.0
            nb = 0
            for bi in batches:
                b = [tr[j] for j in bi]
                x, t = augment([q[0] for q in b], [q[1] for q in b], a.rot)
                o = model_fwd(x.to(dev))
                loss, parts = M.yolo_loss(o, t, anchors, ncls)
                params_opt.zero_grad()
                loss.backward()
                torch.nn.utils.clip_grad_norm_(params, 10.0)
                params_opt.step()
                if sch:
                    sch.step()
                tot += float(loss); nb += 1
            if ep % 10 == 9 or ep == epochs - 1:
                if tag == 'float':
                    net.eval()
                r = evaluate(predict(model_fwd, te_imgs, anchors, ncls, dev, a.obj_thresh), te_gts, ncls)
                if tag == 'float':
                    net.train()
                say('[%s] ep %d loss %.3f  test %s  (%.1fs)' % (tag, ep + 1, tot / max(nb, 1), r, time.time() - t0))

    say('== 浮点训练 %d 轮' % a.epochs)
    net.train()
    run_epochs(net, list(net.parameters()), opt, sched, a.epochs, 'float')
    net.eval()
    torch.save(dict(state=net.state_dict(), classes=classes, anchors=anchors, arch=a.arch), out / 'model_float.pt')

    # ---- 融合 + 校准 ----
    fused = net.fused_layers()
    fused_dev = [[w.to(dev), b.to(dev), s, p, r] for (w, b, s, p, r) in fused]

    calib_rng = random.Random(1)
    calib_idx = {k: calib_rng.sample(v, min(len(v), 512)) for k, v in tr_groups.items()}

    def calib_batches():                                 # 各尺寸都取一些,按尺寸成批
        for idx in calib_idx.values():
            for i in range(0, len(idx), 64):
                yield plain_input([tr[j][0] for j in idx[i:i + 64]])
    fouts = M.calibrate_fouts(fused_dev, calib_batches, dev)
    say('校准 Fout', fouts)
    qnet = M.QNet(fused, fouts).to(dev)
    r = evaluate(predict(qnet, te_imgs, anchors, ncls, dev, a.obj_thresh), te_gts, ncls)
    say('QAT 前(直接量化)', r, 'Fw', qnet.fws())

    if a.qat_epochs > 0:
        say('== 量化感知微调 %d 轮' % a.qat_epochs)
        qopt = torch.optim.AdamW(qnet.parameters(), lr=a.lr * 0.1, weight_decay=0)
        qsched = torch.optim.lr_scheduler.CosineAnnealingLR(qopt, nb_epoch * a.qat_epochs)
        run_epochs(qnet, list(qnet.parameters()), qopt, qsched, a.qat_epochs, 'qat')
    torch.save(dict(w=[w.detach().cpu() for w in qnet.w], b=[b.detach().cpu() for b in qnet.b],
                    meta=qnet.meta, fouts=qnet.fouts, classes=classes, anchors=anchors,
                    obj_thresh=a.obj_thresh, arch=a.arch, img=K.IMG), out / 'model_qat.pt')
    say('保存', out / 'model_qat.pt')
    log.close()
    if not a.no_export:
        import export
        export.run(out / 'model_qat.pt', a.data, test_s, out / 'model_pack')


if __name__ == '__main__':
    main()
