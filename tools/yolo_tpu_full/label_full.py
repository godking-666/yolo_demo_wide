"""手持采集的全画面图(256x144)自动出框:用现有模型包(与板上 TPU 逐位一致的整数推理)找框,类别按文件夹强制改正.

文件夹名 = 图里有哪些类别(demo_host 的 cap <文件夹名> <张数> <间隔> 采出来就是这样):
    apple            只有苹果:每个框都定为苹果
    apple+banana     苹果和香蕉混放:每个框只在"苹果/香蕉"里选分数高的那个(不可能是橙子、火龙果)
    background / hand / other 等 = 负样本(整张图没有要识别的物体),模型在上面检出的框正好是要纠正的误检.

    py -3.13 label_full.py --captures D:/riscv/ooo_riscv_ddr3/yolo_demo_wide/captures/full1 ^
        --pack D:/riscv/ooo_riscv_ddr3/yolo_demo_wide/models/fruit4_wood_wide/model.bin --out D:/riscv/dataset_full1

输出 <out>/:
  labels.json                     train.py 用;每类每 5 张取 1 张放进测试场景 <场景>_t
  <场景>/<类别>/*.rgb、<场景>_t/<类别>/*.rgb
  _check/<类别>_NN.png + .txt     检查拼图:绿框 = 采用;黄框 = 模型原本报成别的类别、已按文件夹改正;
                                  蓝框 = 判定为背景上的错框,去掉(该区域当背景学);紫框 + 红边 = 像水果但可疑,整张丢弃;
                                  红边无框 = 模型一个都没找到,丢弃
  drop.txt(可选,手写)           每行一个文件名(不含路径也行),重跑时这些图不要
"""
import argparse
import json
import shutil
import struct
from pathlib import Path

import numpy as np

import common as K

NEG_LABELS = {'background', 'hand', 'empty', 'neg', 'negative', 'other', 'distractor'}


# ---------------------------------------------------------------- 读模型包(export.build_pack 的逆过程)
def load_pack(path):
    b = Path(path).read_bytes()
    magic, ver, nl, ncls, na, grid, img, head_F, obj_q, total, bias_off, lut_off = struct.unpack_from('<4s11I', b, 0)
    assert magic == b'YTPU', '%s 不是模型包' % path
    head_F = struct.unpack('<i', struct.pack('<I', head_F))[0]
    o = 48
    anchors = []
    for _ in range(na):
        aw, ah = struct.unpack_from('<ii', b, o); o += 8
        anchors.append((aw / 256.0, ah / 256.0))
    classes = []
    for _ in range(ncls):
        classes.append(b[o:o + 16].split(b'\0')[0].decode()); o += 16
    layers = []
    for _ in range(nl):
        h, w, cin, cout, k, s, p, r, shift, wt_off, wt_bytes, bidx, oh, ow, _, _ = struct.unpack_from('<16I', b, o); o += 64
        raw = np.frombuffer(b, dtype=np.int8, count=cout * cin * k * k, offset=wt_off).astype(np.int64)
        wgt = raw.reshape(cout, cin // K.C_LANE, k * k, K.C_LANE).transpose(0, 1, 3, 2).reshape(cout, cin, k, k)
        bias = np.frombuffer(b, dtype='<i4', count=cout, offset=bias_off + 4 * bidx).astype(np.int64)
        layers.append(dict(w=wgt, b=bias, s=s, p=p, relu=r, shift=shift))
    return dict(layers=layers, classes=classes, anchors=anchors, head_F=head_F, ncls=ncls)


class IntNet:
    """整数推理;有 torch 时用 float64 卷积加速(int8 累加和远小于 2^53,结果精确),否则用 common.run_int"""

    def __init__(self, pack):
        self.pack = pack
        try:
            import torch
            self.torch = torch
            self.tw = [(torch.from_numpy(L['w']).double(), torch.from_numpy(L['b']).double()) for L in pack['layers']]
        except ImportError:
            self.torch = None

    def __call__(self, rgb):
        if self.torch is None:
            return K.run_int(self.pack, rgb)
        torch = self.torch
        x = torch.from_numpy(K.input_tensor(rgb)).double()[None]
        for L, (w, b) in zip(self.pack['layers'], self.tw):
            acc = torch.nn.functional.conv2d(x, w, b, L['s'], L['p']).round().long()
            mag = acc.abs()
            if L['shift'] > 0:
                mag = (mag + (1 << (L['shift'] - 1))) >> L['shift']
            v = torch.where(acc < 0, -mag, mag)
            v = v.clamp(0, 127) if L['relu'] else v.clamp(-128, 127)
            x = v.double()
        return x[0].long().numpy()


def decode_allowed(head_q, head_F, anchors, ncls, allowed, thresh):
    """与 common.decode 相同,但类别只在 allowed 里取最大;返回 [(score, cls, x0,y0,x1,y1, 原本最高的类别)]"""
    v = head_q.astype(np.float64) / (1 << head_F)
    GH, GW = v.shape[1], v.shape[2]
    al = np.array(sorted(allowed))
    dets = []
    for a in range(K.NA):
        base = a * (5 + ncls)
        tx, ty, tw, th, to = (v[base + j] for j in range(5))
        cl = v[base + 5:base + 5 + ncls]
        obj = K.sigmoid(to)
        for gy, gx in zip(*np.nonzero(obj >= thresh)):
            raw = int(np.argmax(cl[:, gy, gx]))
            k = int(al[np.argmax(cl[al, gy, gx])])
            cx = (gx + K.sigmoid(tx[gy, gx])) * K.STRIDE
            cy = (gy + K.sigmoid(ty[gy, gx])) * K.STRIDE
            bw = anchors[a][0] * np.exp(np.clip(tw[gy, gx], -6, 4)) * K.STRIDE
            bh = anchors[a][1] * np.exp(np.clip(th[gy, gx], -6, 4)) * K.STRIDE
            dets.append((float(obj[gy, gx]), k, cx - bw / 2, cy - bh / 2, cx + bw / 2, cy + bh / 2, raw))
    return dets


def box_check(img, box, score, raw_ok, sign=False):
    """判断一个框:'ok' 采用;'bg' 确定是背景(去掉这个框,该区域当背景学);'unsure' 像水果但可疑(整张图不要).
    依据:框中心区域亮像素的饱和度(木纹/墙面/桌沿低,水果高)、暗像素占比(电脑、阴影)、是否贴边细长、模型原本的类别."""
    h, w = img.shape[:2]
    x0, y0, x1, y1 = box
    bw, bh = x1 - x0 + 1, y1 - y0 + 1
    if sign:                         # 标志:中间可能是白底黑字(限速牌),看整个框里最鲜艳的那部分(红圈、蓝底)
        c = img[y0:y1 + 1, x0:x1 + 1].reshape(-1, 3).astype(np.float64)
    else:                            # 水果:看框中心一半区域
        c = img[y0 + bh // 4:y1 - bh // 4 + 1, x0 + bw // 4:x1 - bw // 4 + 1].reshape(-1, 3).astype(np.float64)
    mx, mn = c.max(1), c.min(1)
    bright = mx >= 50
    bfrac = float(bright.mean()) if len(c) else 0.0
    sv = ((mx - mn) / np.maximum(mx, 1))[bright]
    sat = (float(np.percentile(sv, 80)) if sign else float(np.median(sv))) if bright.any() else 0.0
    edge = x0 <= 1 or y0 <= 1 or x1 >= w - 2 or y1 >= h - 2
    ar = max(bw, bh) / max(1, min(bw, bh))
    fruit_like = sat >= 0.38 and bfrac >= 0.3
    if bfrac < 0.3 or sat < 0.28 or (not raw_ok and sat < 0.38):
        return 'bg', sat
    if (edge and ar > 2) or score < 0.4 or bw * bh > 0.25 * w * h:
        return ('unsure' if fruit_like else 'bg'), sat
    if score < 0.85:                 # 真水果大多 > 0.95;0.4~0.85 里真假混杂,不冒险:整张图不要
        return 'unsure', sat
    if not raw_ok and not sign:      # 水果:模型报的类别不在这张图里,实测几乎都是杂物、手、两个水果合成一框,整张图不要
        return 'unsure', sat         # 标志:保留并改正(限速 60/80 这类真混淆正是要纠正的),拼图里是黄框,要人工看
    return 'ok', sat


# ---------------------------------------------------------------- 拼图
def sheet(tiles, cols=6):
    h, w = tiles[0].shape[:2]
    t = (h + 4, w + 4)
    rows = (len(tiles) + cols - 1) // cols
    out = np.full((rows * t[0], cols * t[1], 3), 40, np.uint8)
    for i, im in enumerate(tiles):
        r, c = divmod(i, cols)
        out[r * t[0] + 2:r * t[0] + 2 + h, c * t[1] + 2:c * t[1] + 2 + w] = im
    return out


def mark_nodet(img):
    """整图描红边,表示没找到框"""
    im = img.copy()
    im[:3] = im[-3:] = (255, 0, 0)
    im[:, :3] = im[:, -3:] = (255, 0, 0)
    return im


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--captures', required=True, help='demo_host 的采集场景目录,如 .../captures/full1(可逗号分隔多个)')
    ap.add_argument('--pack', required=True, help='用来出框的模型包 model.bin(建议用加宽版)')
    ap.add_argument('--out', required=True)
    ap.add_argument('--thresh', type=float, default=0.3, help='出框的置信度门限(比板上 0.5 低一点,少漏框)')
    ap.add_argument('--test-every', type=int, default=5, help='每类每 N 张取 1 张做测试集(0 = 不留)')
    a = ap.parse_args()

    pack = load_pack(a.pack)
    net = IntNet(pack)
    classes = pack['classes']
    sign = any(c.startswith('limit_') or c in ('stop', 'no_entry', 'crosswalk') for c in classes)
    out = Path(a.out)
    if out.exists():
        shutil.rmtree(out)
    (out / '_check').mkdir(parents=True)
    drop = set()
    dl = Path(a.out).with_name(Path(a.out).name + '_drop.txt')
    for p in (dl, ):
        if p.exists():
            drop |= {Path(x.strip()).stem for x in p.read_text(encoding='utf-8').splitlines() if x.strip()}
    print('模型包', a.pack, '类别', classes, '门限', a.thresh, '模式', '标志' if sign else '水果', '剔除名单', len(drop), '张' if drop else '')

    labels, stats = {}, {}
    for cap_dir in [Path(x) for x in a.captures.split(',') if x]:
        sess = cap_dir.name
        for folder in sorted(p for p in cap_dir.iterdir() if p.is_dir()):
            lab = folder.name
            files = sorted(folder.glob('*.rgb'))
            if not files or lab == 'preview':
                continue
            neg = lab in NEG_LABELS
            parts = lab.split('+')
            if not neg and not all(c in classes for c in parts):
                print('跳过文件夹 %s/%s:类别不在模型包里(模型类别 %s)' % (sess, lab, classes))
                continue
            allowed = set() if neg else {classes.index(c) for c in parts}
            if {'apple', 'pitaya'} <= set(parts) or len([c for c in parts if c.startswith('limit_')]) > 1:
                print('注意 %s/%s:容易混的类别同框(苹果+火龙果 / 两种限速),这个文件夹的拼图要逐张看' % (sess, lab))
            st = stats.setdefault('%s/%s' % (sess, lab), dict(images=0, kept=0, nodet=0, dropped=0, boxes=0, relabeled=0, neg_fp=0, bgbox=0, unsure=0))
            tiles, names = [], []
            n_kept = 0
            for f in files:
                st['images'] += 1
                if f.stem in drop:
                    st['dropped'] += 1
                    continue
                try:
                    img = K.read_rgb(f)
                except AssertionError as e:
                    print('跳过', e); continue
                head = net(img)
                dets = decode_allowed(head, pack['head_F'], pack['anchors'], pack['ncls'], allowed or set(range(pack['ncls'])), a.thresh)
                vis = img.copy()
                if neg:
                    st['neg_fp'] += 1 if dets else 0
                    for d in dets:
                        K.draw_box(vis, d[2:6], (255, 0, 0))
                    boxes = []
                else:
                    keep = []                                        # 类别统一改成文件夹类别后,跨类别做一次 NMS
                    for d in sorted(dets, key=lambda d: -d[0]):
                        if all(K.iou(d[2:6], k[2:6]) < 0.3 for k in keep):
                            keep.append(d)
                    if not keep:
                        st['nodet'] += 1
                        tiles.append(mark_nodet(img)); names.append('%s  NODET(丢弃)' % f.name)
                        continue
                    boxes, objs = [], []
                    unsure = False
                    for d in keep[:8]:
                        h, w = img.shape[:2]
                        x0, y0 = max(0, int(round(d[2]))), max(0, int(round(d[3])))
                        x1, y1 = min(w - 1, int(round(d[4])) - 1), min(h - 1, int(round(d[5])) - 1)
                        if x1 - x0 < 3 or y1 - y0 < 3:
                            continue
                        verdict, _ = box_check(img, (x0, y0, x1, y1), d[0], d[6] in allowed, sign)
                        if verdict == 'bg':                      # 背景上的错框:不要这个框,这块区域当背景
                            st['bgbox'] += 1
                            K.draw_box(vis, (x0, y0, x1, y1), (90, 90, 255))
                            continue
                        if verdict == 'unsure':
                            unsure = True
                            K.draw_box(vis, (x0, y0, x1, y1), (255, 0, 255))
                            continue
                        other = d[6] != d[1]                     # 模型原本报的类别不在这张图里,已改正
                        st['relabeled'] += 1 if other else 0
                        K.draw_box(vis, (x0, y0, x1, y1), (255, 220, 0) if other else (0, 255, 0))
                        boxes.append([x0, y0, x1, y1])
                        objs.append([classes[d[1]], x0, y0, x1, y1])
                    if unsure:
                        st['unsure'] += 1
                        tiles.append(mark_nodet(vis)); names.append('%s  可疑框(整张丢弃)' % f.name)
                        continue
                    if not boxes:
                        st['nodet'] += 1
                        tiles.append(mark_nodet(vis)); names.append('%s  NODET(丢弃)' % f.name)
                        continue
                    st['boxes'] += len(boxes)
                test = a.test_every > 0 and n_kept % a.test_every == a.test_every - 1
                n_kept += 1
                s2 = sess + '_t' if test else sess
                rel = '%s/%s/%s' % (s2, lab, f.name)
                dst = out / rel
                dst.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(f, dst)
                if neg:
                    labels[rel] = dict(label='background', box=None)
                elif len(parts) == 1:
                    labels[rel] = dict(label=lab, boxes=boxes)
                else:                                                # 多类别:train.py 认 objects 字段
                    labels[rel] = dict(label=objs[0][0], objects=objs)
                st['kept'] += 1
                tiles.append(vis); names.append('%s  %s%s' % (f.name, '测试集 ' if test else '', '%d 个框' % len(boxes) if not neg else ('误检 %d' % len(dets) if dets else '空')))
            for k in range(0, len(tiles), 36):
                stem = out / '_check' / ('%s_%s_%02d' % (sess, lab, k // 36))
                K.write_png(str(stem) + '.png', sheet(tiles[k:k + 36]))
                Path(str(stem) + '.txt').write_text('\n'.join('%2d  %s' % (i, n) for i, n in enumerate(names[k:k + 36])) + '\n', encoding='utf-8')

    (out / 'labels.json').write_text(json.dumps(labels, ensure_ascii=False, indent=0), encoding='utf-8')
    print('\n%-26s %5s %5s %6s %6s %5s %6s %8s %8s %8s' % ('场景/类别', '图', '采用', '没找到', '可疑丢', '剔除', '框数', '改正类别', '背景错框', '负样本误检'))
    for k, s in stats.items():
        print('%-26s %5d %5d %6d %6d %5d %6d %8d %8d %8d' % (k, s['images'], s['kept'], s['nodet'], s['unsure'], s['dropped'], s['boxes'], s['relabeled'], s['bgbox'], s['neg_fp']))
    print('\n共 %d 张 -> %s\\labels.json;检查拼图在 %s\\_check\\' % (len(labels), out, out))
    print('拼图里框错的图,把文件名写进 %s(一行一个),再跑一次本命令即可剔除' % dl)


if __name__ == '__main__':
    main()
