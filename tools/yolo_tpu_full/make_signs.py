"""合成交通标志检测数据集(128x128,格式与板上 cap / key 采集相同,直接写 labels.json).

    python make_signs.py --out D:/riscv/dataset_sign [--per-class 500 --sessions 4]
                         [--bg-glob "D:/riscv/dataset_fruit/*/*/*.rgb"]     # 可选:用板上拍的图当背景

做法:sign_templates 画标准标志 -> 随机大小(最长边 16~90 像素)/透视(左右上下转角)/小角度旋转
-> 一半贴在白纸上(打印效果),一部分带杆子 -> 光照/色偏/反光 -> 贴到背景上(程序生成的桌面纹理,
或 --bg-glob 给的板上实拍图;实拍图里的水果、杂物正好当干扰物)-> 模拟摄像头(白平衡/模糊/噪声/RGB565).
一张图 1~3 个标志,框按可见部分算.另有约 1/6 的纯背景图.
"""
import argparse
import glob
import json
import math
import random
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

import sign_templates as ST
from make_fruit360 import IMG, background, camera


def warp_sign(cls, L, rng, prng):
    """-> (RGBA ndarray 透视变换后的标志[+白纸/杆], 标志本身的 alpha)"""
    base = 2 * int(L)                                       # 先画大一倍,变换后缩小,边缘更干净
    tpl = ST.draw(cls, max(16, base), prng, font_rand=True)
    pad = int(base * 0.6)
    canvas = Image.new('RGBA', (base + 2 * pad, base + 2 * pad), (0, 0, 0, 0))
    sign_alpha = Image.new('L', canvas.size, 0)
    if rng.random() < 0.5:                                  # 打印在白纸上:纸比标志大一圈
        m = int(base * rng.uniform(0.08, 0.30))
        paper = _jit_rgb((240, 240, 235), rng, 15)
        ImageDraw.Draw(canvas).rectangle([pad - m, pad - m, pad + base + m, pad + base + m], fill=paper + (255,))
    if rng.random() < 0.25:                                 # 杆子
        w = max(2, int(base * 0.07))
        g = int(rng.uniform(90, 170))
        ImageDraw.Draw(canvas).rectangle([pad + base // 2 - w, pad + base // 2, pad + base // 2 + w, canvas.size[1]],
                                         fill=(g, g, g, 255))
    canvas.alpha_composite(tpl, (pad, pad))
    sign_alpha.paste(tpl.split()[3], (pad, pad))
    # 透视:绕竖轴(yaw)/横轴(pitch)转,四角映射
    W, H = canvas.size
    yaw, pitch = math.radians(rng.uniform(-50, 50)), math.radians(rng.uniform(-35, 35))
    rot = math.radians(rng.uniform(-12, 12))
    cx, cy = W / 2, H / 2
    pts = []
    for (x, y) in [(0, 0), (W, 0), (W, H), (0, H)]:
        u, v = x - cx, y - cy
        u, v = u * math.cos(yaw), v * math.cos(pitch)
        z = 1 + (x - cx) / W * math.sin(yaw) * 0.6 + (y - cy) / H * math.sin(pitch) * 0.6   # 近大远小
        u, v = u / z, v / z
        u, v = u * math.cos(rot) - v * math.sin(rot), u * math.sin(rot) + v * math.cos(rot)
        pts.append((u + cx, v + cy))
    coeffs = _perspective_coeffs(pts, [(0, 0), (W, 0), (W, H), (0, H)])
    canvas = canvas.transform((W, H), Image.PERSPECTIVE, coeffs, Image.BICUBIC)
    sign_alpha = sign_alpha.transform((W, H), Image.PERSPECTIVE, coeffs, Image.BILINEAR)
    s = L / base * 1.0
    nw, nh = max(4, int(W * s)), max(4, int(H * s))
    canvas = canvas.resize((nw, nh), Image.LANCZOS)
    sign_alpha = sign_alpha.resize((nw, nh), Image.BILINEAR)
    a = np.asarray(canvas).astype(np.float32)
    # 光照:整体明暗 + 色偏 + 偶尔一块反光
    a[..., :3] *= rng.uniform(0.55, 1.15) * np.array([rng.uniform(0.9, 1.1) for _ in range(3)])
    if rng.random() < 0.2:
        yy, xx = np.mgrid[0:nh, 0:nw]
        gx, gy, gr = rng.uniform(0, nw), rng.uniform(0, nh), rng.uniform(0.15, 0.4) * max(nw, nh)
        a[..., :3] += (np.exp(-((xx - gx) ** 2 + (yy - gy) ** 2) / (2 * gr * gr)) * rng.uniform(40, 110))[..., None]
    return np.clip(a, 0, 255), np.asarray(sign_alpha).astype(np.float32) / 255.0


def _jit_rgb(c, rng, a):
    return tuple(int(max(0, min(255, v + rng.uniform(-a, a)))) for v in c)


def _perspective_coeffs(dst, src):
    """PIL PERSPECTIVE 需要"输出坐标 -> 输入坐标"的 8 个系数:把 dst 四角映射回 src 四角"""
    A, B = [], []
    for (x, y), (u, v) in zip(dst, src):
        A.append([x, y, 1, 0, 0, 0, -u * x, -u * y]); B.append(u)
        A.append([0, 0, 0, x, y, 1, -v * x, -v * y]); B.append(v)
    return np.linalg.solve(np.array(A, float), np.array(B, float)).tolist()


def compose(bg, items, rng):
    """items: [(rgba, sign_alpha, cls)] -> 图, [(cls, box)]"""
    out = bg.copy()
    boxes = []
    for rgba, sa, cls in items:
        h, w = sa.shape
        ys, xs = np.nonzero(sa > 0.5)
        if len(ys) < 30:
            continue
        bw, bh = xs.max() - xs.min() + 1, ys.max() - ys.min() + 1
        for _ in range(20):                                 # 找个不和已有标志重叠太多的位置(允许少量出界)
            ox = int(rng.uniform(-xs.min() - bw * 0.15, IMG - xs.max() - 1 + bw * 0.15))
            oy = int(rng.uniform(-ys.min() - bh * 0.15, IMG - ys.max() - 1 + bh * 0.15))
            nb = [ox + xs.min(), oy + ys.min(), ox + xs.max(), oy + ys.max()]
            if all(_iou(nb, b) < 0.1 for _, b in boxes):
                break
        else:
            continue
        ya, yb, xa, xb = max(0, oy), min(IMG, oy + h), max(0, ox), min(IMG, ox + w)
        if ya >= yb or xa >= xb:
            continue
        al = rgba[ya - oy:yb - oy, xa - ox:xb - ox, 3:4] / 255.0
        out[ya:yb, xa:xb] = out[ya:yb, xa:xb] * (1 - al) + rgba[ya - oy:yb - oy, xa - ox:xb - ox, :3] * al
        vis = sa[ya - oy:yb - oy, xa - ox:xb - ox] > 0.5
        vy, vx = np.nonzero(vis)
        if len(vy) < 0.55 * len(ys) or len(vy) < 30:       # 大半出界的不算(图照贴,当干扰)
            continue
        boxes.append((cls, [int(xa + vx.min()), int(ya + vy.min()), int(xa + vx.max()), int(ya + vy.max())]))
    return out, boxes


def _iou(a, b):
    ix = max(0, min(a[2], b[2]) - max(a[0], b[0]) + 1)
    iy = max(0, min(a[3], b[3]) - max(a[1], b[1]) + 1)
    u = (a[2] - a[0] + 1) * (a[3] - a[1] + 1) + (b[2] - b[0] + 1) * (b[3] - b[1] + 1) - ix * iy
    return ix * iy / max(u, 1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='D:/riscv/dataset_sign')
    ap.add_argument('--per-class', type=int, default=500, help='每类训练张数(按主标志计)')
    ap.add_argument('--sessions', type=int, default=4)
    ap.add_argument('--bg-glob', default='', help='板上实拍 .rgb(128x128)当背景,例如 D:/riscv/dataset_fruit/*/*/*.rgb')
    ap.add_argument('--seed', type=int, default=0)
    a = ap.parse_args()
    rng = random.Random(a.seed)
    nrng = np.random.default_rng(a.seed)
    print('字体自检("停"白字, 限速黑字占比):', ST.self_check())
    print('限速数字字体', ST.num_fonts())
    root = Path(a.out)
    root.mkdir(parents=True, exist_ok=True)
    prev = Image.new('RGB', (len(ST.CLASSES) * 136, 136), (120, 120, 120))                 # 模板预览:先确认"停"和数字都在
    for i, c in enumerate(ST.CLASSES):
        t = ST.draw(c, 128, random.Random(i))
        prev.paste(t, (i * 136 + 4, 4), t)
    prev.save(root / '_templates.png')
    real_bgs = sorted(glob.glob(a.bg_glob)) if a.bg_glob else []
    print('板上背景图', len(real_bgs))
    labels = {}
    sessions = ['s%d' % (i + 1) for i in range(a.sessions)] + ['t1']
    for sess in sessions:
        per = a.per_class // a.sessions if sess != 't1' else max(40, a.per_class // 5)
        idx = []
        for lab in ['background'] + ST.CLASSES:
            d = root / sess / lab
            d.mkdir(parents=True, exist_ok=True)
            n = per // 2 if lab == 'background' else per
            j = 0
            while j < n:
                if real_bgs and rng.random() < 0.5:
                    bg = np.frombuffer(Path(rng.choice(real_bgs)).read_bytes(), np.uint8).reshape(IMG, IMG, 3).astype(np.float32)
                    if rng.random() < 0.5:
                        bg = bg[:, ::-1].copy()
                else:
                    bg = background(nrng)
                items = []
                if lab != 'background':
                    k = 1 if rng.random() < 0.65 else (2 if rng.random() < 0.85 else 3)
                    for q in range(k):
                        c = lab if q == 0 else rng.choice(ST.CLASSES)
                        L = rng.uniform(16, 90) if k == 1 else rng.uniform(16, 60)
                        rgba, sa = warp_sign(c, L, rng, random.Random(rng.random()))
                        items.append((rgba, sa, c))
                img, boxes = compose(bg, items, rng)
                if lab != 'background' and not any(c == lab for c, _ in boxes):
                    continue
                img = camera(img, nrng)
                stem = '%s_%s_%04d' % (lab, sess, j)
                (d / (stem + '.rgb')).write_bytes(img.tobytes())
                if j < 4:
                    Image.fromarray(img).save(d / (stem + '.png'))
                rel = '%s/%s/%s.rgb' % (sess, lab, stem)
                if lab == 'background':
                    labels[rel] = dict(label='background', box=None)
                else:
                    # 一张图里其他类别的标志也要标:objects = [[类别, x0, y0, x1, y1], ...]
                    labels[rel] = dict(label=lab, box=[b for c, b in boxes if c == lab][0],
                                       boxes=[b for c, b in boxes if c == lab],
                                       objects=[[c] + b for c, b in boxes])     # 全部物体(含其他类别)
                idx.append(json.dumps(dict(file='%s/%s.rgb' % (lab, stem), label=lab, session=sess)))
                j += 1
        (root / sess / 'index.jsonl').write_text('\n'.join(idx) + '\n', encoding='utf-8')
        print(sess, '完成', len(idx))
    (root / 'labels.json').write_text(json.dumps(labels, ensure_ascii=False, indent=0), encoding='utf-8')
    print('写到', root, '共', len(labels), '张;测试场景 t1')


if __name__ == '__main__':
    main()
