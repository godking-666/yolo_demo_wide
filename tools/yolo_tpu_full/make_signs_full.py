"""合成交通标志检测数据集:全画面 256x144(= 1280x720 按 5:1,与板上输入、cap 采集的图同尺寸).

    py -3.13 make_signs_full.py --out D:/riscv/dataset_sign_full ^
        --bg-glob "D:/riscv/ooo_riscv_ddr3/yolo_demo_wide/captures/*/*/*.rgb"

做法与 make_signs.py 相同(sign_templates 画标准标志 -> 随机大小/透视/旋转 -> 一半贴白纸、部分带杆
-> 光照/色偏/反光 -> 贴到背景 -> 模拟摄像头 + RGB565),区别:
  * 图是 256x144;标志像素大小与板上一致(5:1 缩放下最长边 14~90 像素,远处的小标志偏多;更小的数字已看不清)
  * 背景约 2/3 用板上拍的全画面实拍图(--bg-glob,只取 256x144 的 .rgb;图里的水果、手、电脑当干扰物),
    其余为程序生成的桌面/布面纹理;实拍背景会随机水平翻转、平移、调亮度
  * 一张图 1~4 个标志;约 1/6 为纯背景图
输出与 make_signs.py 相同格式:<out>/labels.json、<out>/<场景>/<类别>/*.rgb(+ 少量 .png 预览)、_templates.png
场景 f1..f4 训练,ft 测试(和 dataset_sign4 的 s1..s4 / t1 不重名,可以一起训练).
"""
import argparse
import glob
import json
import math
import random
from pathlib import Path

import numpy as np
from PIL import Image, ImageFilter

import sign_templates as ST
from make_signs import warp_sign, _iou

W, H = 256, 144


def smooth_noise(rng, scale, amp):
    n = rng.normal(0, 1, (max(2, H // scale), max(2, W // scale))).astype(np.float32)
    return np.asarray(Image.fromarray(n).resize((W, H), Image.BICUBIC)) * amp


def gen_background(rng):
    """程序生成背景(与 make_fruit360.background 同风格,改成 W x H)"""
    kind = rng.integers(0, 5)
    yy, xx = np.mgrid[0:H, 0:W]
    yy, xx = yy / H, xx / W
    if kind == 0:
        base = rng.integers(15, 110, 3)
    elif kind == 1:
        base = rng.integers(150, 235, 1).repeat(3) + rng.integers(-15, 15, 3)
    elif kind == 2:
        base = np.array([rng.integers(110, 190), rng.integers(70, 130), rng.integers(30, 80)])
    elif kind == 3:
        base = rng.integers(30, 220, 3)
    else:
        base = rng.integers(60, 180, 1).repeat(3)
    img = np.zeros((H, W, 3), np.float32) + base
    img += (rng.uniform(-35, 35) * (xx * rng.uniform(-1, 1) + yy * rng.uniform(-1, 1)))[..., None]
    if kind == 2:
        f, th = rng.uniform(6, 20), rng.uniform(0, np.pi)
        grain = np.sin((xx * np.cos(th) + yy * np.sin(th)) * f * np.pi * 2 + smooth_noise(rng, 16, 2.0))
        img += (grain * rng.uniform(6, 18))[..., None]
    if kind == 3 and rng.random() < 0.5:
        p = rng.integers(6, 20)
        img += ((((np.arange(H)[:, None] // p) + (np.arange(W)[None, :] // p)) % 2) * rng.uniform(5, 25))[..., None]
    img += smooth_noise(rng, 8, rng.uniform(2, 8))[..., None]
    img += rng.normal(0, 2, img.shape)
    return img


def real_background(path, rng, nrng):
    bg = np.frombuffer(Path(path).read_bytes(), np.uint8).reshape(H, W, 3).astype(np.float32)
    if rng.random() < 0.5:
        bg = bg[:, ::-1]
    dx, dy = rng.randint(-24, 24), rng.randint(-12, 12)            # 小幅平移(边缘复制)
    bg = np.roll(bg, (dy, dx), axis=(0, 1))
    if dx > 0: bg[:, :dx] = bg[:, dx:dx + 1]
    if dx < 0: bg[:, dx:] = bg[:, dx - 1:dx]
    if dy > 0: bg[:dy] = bg[dy:dy + 1]
    if dy < 0: bg[dy:] = bg[dy - 1:dy]
    bg = bg * rng.uniform(0.75, 1.2) * nrng.uniform(0.93, 1.07, 3)
    return np.ascontiguousarray(bg)


def compose(bg, items, rng):
    """items: [(rgba, sign_alpha, cls)] -> 图, [(cls, box)];与 make_signs.compose 相同,画布 W x H"""
    out = bg.copy()
    boxes = []
    for rgba, sa, cls in items:
        h, w = sa.shape
        ys, xs = np.nonzero(sa > 0.5)
        if len(ys) < 30:
            continue
        bw, bh = xs.max() - xs.min() + 1, ys.max() - ys.min() + 1
        for _ in range(30):
            ox = int(rng.uniform(-xs.min() - bw * 0.15, W - xs.max() - 1 + bw * 0.15))
            oy = int(rng.uniform(-ys.min() - bh * 0.15, H - ys.max() - 1 + bh * 0.15))
            nb = [ox + xs.min(), oy + ys.min(), ox + xs.max(), oy + ys.max()]
            if all(_iou(nb, b) < 0.05 for _, b in boxes):
                break
        else:
            continue
        ya, yb, xa, xb = max(0, oy), min(H, oy + h), max(0, ox), min(W, ox + w)
        if ya >= yb or xa >= xb:
            continue
        al = rgba[ya - oy:yb - oy, xa - ox:xb - ox, 3:4] / 255.0
        out[ya:yb, xa:xb] = out[ya:yb, xa:xb] * (1 - al) + rgba[ya - oy:yb - oy, xa - ox:xb - ox, :3] * al
        vis = sa[ya - oy:yb - oy, xa - ox:xb - ox] > 0.5
        vy, vx = np.nonzero(vis)
        if len(vy) < 0.55 * len(ys) or len(vy) < 30:                 # 大半出界的不算(图照贴,当干扰)
            continue
        boxes.append((cls, [int(xa + vx.min()), int(ya + vy.min()), int(xa + vx.max()), int(ya + vy.max())]))
    return out, boxes


def camera(img, rng):
    img = img * rng.uniform(0.95, 1.05, 3)
    img = (img - 128) * rng.uniform(0.8, 1.15) + 128 + rng.uniform(-20, 20)
    pil = Image.fromarray(np.clip(img, 0, 255).astype(np.uint8))
    if rng.random() < 0.8:
        pil = pil.filter(ImageFilter.GaussianBlur(rng.uniform(0.3, 1.0)))
    if rng.random() < 0.2:                                            # 手持晃动的运动模糊(横向)
        k = int(rng.integers(2, 5))
        a = np.asarray(pil).astype(np.float32)
        pil = Image.fromarray(np.clip(sum(np.roll(a, s, axis=1) for s in range(k)) / k, 0, 255).astype(np.uint8))
    a = np.asarray(pil).astype(np.float32) + rng.normal(0, rng.uniform(1, 4), (H, W, 3))
    a = np.clip(a, 0, 255).astype(np.uint8)
    r, g, b = a[..., 0] >> 3, a[..., 1] >> 2, a[..., 2] >> 3        # RGB565 量化 + 展开(= 预处理硬件看到的值)
    return np.stack([(r << 3) | (r >> 2), (g << 2) | (g >> 4), (b << 3) | (b >> 2)], -1).astype(np.uint8)


def sign_size(rng, many):
    """标志最长边(像素):对数均匀,远处小标志多一些"""
    lo, hi = (14, 60) if many else (14, 90)        # 小于 14 像素时限速数字已看不清,不再生成
    return math.exp(rng.uniform(math.log(lo), math.log(hi)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', default='D:/riscv/dataset_sign_full')
    ap.add_argument('--per-class', type=int, default=400, help='每类训练张数(按主标志计,分到 4 个训练场景)')
    ap.add_argument('--bg-glob', default='', help='板上拍的全画面 .rgb(256x144),如 D:/riscv/ooo_riscv_ddr3/yolo_demo_wide/captures/*/*/*.rgb')
    ap.add_argument('--real-bg', type=float, default=0.67, help='用实拍背景的比例')
    ap.add_argument('--seed', type=int, default=0)
    a = ap.parse_args()
    rng = random.Random(a.seed)
    nrng = np.random.default_rng(a.seed)
    print('字体自检("停"白字, 限速黑字占比):', ST.self_check())
    root = Path(a.out)
    root.mkdir(parents=True, exist_ok=True)
    prev = Image.new('RGB', (len(ST.CLASSES) * 136, 136), (120, 120, 120))
    for i, c in enumerate(ST.CLASSES):
        t = ST.draw(c, 128, random.Random(i))
        prev.paste(t, (i * 136 + 4, 4), t)
    prev.save(root / '_templates.png')
    real_bgs = [p for p in (sorted(glob.glob(a.bg_glob)) if a.bg_glob else []) if Path(p).stat().st_size == W * H * 3]
    print('实拍背景图(256x144)', len(real_bgs), '张;使用比例', a.real_bg if real_bgs else 0)
    labels = {}
    sessions = ['f1', 'f2', 'f3', 'f4', 'ft']
    for sess in sessions:
        per = a.per_class // 4 if sess != 'ft' else max(30, a.per_class // 8)
        idx = []
        for lab in ['background'] + ST.CLASSES:
            d = root / sess / lab
            d.mkdir(parents=True, exist_ok=True)
            n = per // 2 if lab == 'background' else per
            j = 0
            while j < n:
                if real_bgs and rng.random() < a.real_bg:
                    bg = real_background(rng.choice(real_bgs), rng, nrng)
                else:
                    bg = gen_background(nrng)
                items = []
                if lab != 'background':
                    r = rng.random()
                    k = 1 if r < 0.5 else (2 if r < 0.8 else rng.choice([3, 4]))
                    for q in range(k):
                        c = lab if q == 0 else rng.choice(ST.CLASSES)
                        rgba, sa = warp_sign(c, sign_size(rng, k > 1), rng, random.Random(rng.random()))
                        items.append((rgba, sa, c))
                img, boxes = compose(bg, items, rng)
                if lab != 'background' and not any(c == lab for c, _ in boxes):
                    continue
                img = camera(img, nrng)
                stem = '%s_%s_%04d' % (lab, sess, j)
                (d / (stem + '.rgb')).write_bytes(img.tobytes())
                if j < 3:
                    Image.fromarray(img).save(d / (stem + '.png'))
                rel = '%s/%s/%s.rgb' % (sess, lab, stem)
                if lab == 'background':
                    labels[rel] = dict(label='background', box=None)
                else:
                    labels[rel] = dict(label=lab, box=[b for c, b in boxes if c == lab][0],
                                       boxes=[b for c, b in boxes if c == lab],
                                       objects=[[c] + b for c, b in boxes])
                idx.append(json.dumps(dict(file='%s/%s.rgb' % (lab, stem), label=lab, session=sess)))
                j += 1
        (root / sess / 'index.jsonl').write_text('\n'.join(idx) + '\n', encoding='utf-8')
        print(sess, '完成', len(idx))
    (root / 'labels.json').write_text(json.dumps(labels, ensure_ascii=False, indent=0), encoding='utf-8')
    print('写到', root, '共', len(labels), '张;训练场景 f1..f4,测试场景 ft')


if __name__ == '__main__':
    main()
