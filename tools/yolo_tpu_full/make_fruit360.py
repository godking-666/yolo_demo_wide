"""把 Fruits-360(白底单个水果 100x100)合成为 128x128 检测数据集,格式与板上 cap 采集的相同.

    python make_fruit360.py --src <Fruit-Images-Dataset 目录> --out D:/riscv/dataset_f360

做法:按白底抠出水果 -> 随机缩放(最长边 26~96 像素)/旋转/翻转 -> 贴到程序生成的桌面背景上
(纯色、渐变、木纹、布纹、纸面,带阴影) -> 模拟摄像头(白平衡/亮度/模糊/噪声/RGB565 量化).
直接写出 labels.json(框已知,不需要 autolabel).

注意:这是"网上数据 + 合成背景",和板上 OV5640 实拍有差距,只作第一版模型 / 预训练;
最终识别率以板上采集的数据训练 + 测试为准.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image, ImageFilter

IMG = 128
CLASSES = {
    'apple': ['Apple Braeburn', 'Apple Red 1', 'Apple Red Delicious', 'Apple Golden 1', 'Apple Pink Lady',
              'Apple Granny Smith'],
    'banana': ['Banana', 'Banana Lady Finger'],
    'orange': ['Orange', 'Mandarine', 'Clementine', 'Tangelo'],
    'pitaya': ['Pitahaya Red'],
}


def load_cutouts(src, split, names, rng, per_dir):
    out = []
    for n in names:
        d = Path(src) / split / n
        files = sorted(d.glob('*.jpg'))
        if not files:
            continue
        pick = rng.choice(len(files), min(per_dir, len(files)), replace=False)
        for i in pick:
            a = np.asarray(Image.open(files[i]).convert('RGB')).astype(np.int16)
            # 白底抠图:离白色足够远的像素算水果,再取最大连通域并补洞
            far = (255 * 3 - a.sum(2)) > 60
            far |= (a.max(2) - a.min(2)) > 40
            m = Image.fromarray((far * 255).astype(np.uint8)).filter(ImageFilter.MaxFilter(3)).filter(ImageFilter.MinFilter(3))
            m = np.asarray(m) > 128
            from scipy import ndimage
            lab, k = ndimage.label(m)
            if k == 0:
                continue
            sizes = ndimage.sum(m, lab, range(1, k + 1))
            m = ndimage.binary_fill_holes(lab == (1 + int(np.argmax(sizes))))
            m = ndimage.binary_erosion(m, iterations=2)          # 去掉白底残留的亮边
            if m.sum() < 400:
                continue
            ys, xs = np.nonzero(m)
            a = a[ys.min():ys.max() + 1, xs.min():xs.max() + 1]
            m = m[ys.min():ys.max() + 1, xs.min():xs.max() + 1]
            out.append((a.astype(np.uint8), m))
    return out


def smooth_noise(rng, scale, amp):
    s = max(2, IMG // scale)
    n = rng.normal(0, 1, (s, s)).astype(np.float32)
    n = np.asarray(Image.fromarray(n).resize((IMG, IMG), Image.BICUBIC))
    return n * amp


def background(rng):
    kind = rng.integers(0, 5)
    yy, xx = np.mgrid[0:IMG, 0:IMG] / IMG
    if kind == 0:    # 纯色桌垫(深色居多)
        base = rng.integers(15, 110, 3)
    elif kind == 1:  # 浅色桌面 / 白纸
        base = rng.integers(150, 235, 1).repeat(3) + rng.integers(-15, 15, 3)
    elif kind == 2:  # 木纹
        base = np.array([rng.integers(110, 190), rng.integers(70, 130), rng.integers(30, 80)])
    elif kind == 3:  # 彩色布
        base = rng.integers(30, 220, 3)
    else:            # 灰色
        base = rng.integers(60, 180, 1).repeat(3)
    img = np.zeros((IMG, IMG, 3), np.float32) + base
    g = rng.uniform(-35, 35)
    img += (g * (xx * rng.uniform(-1, 1) + yy * rng.uniform(-1, 1)))[..., None]
    if kind == 2:
        f = rng.uniform(6, 20)
        th = rng.uniform(0, np.pi)
        grain = np.sin((xx * np.cos(th) + yy * np.sin(th)) * f * np.pi * 2 + smooth_noise(rng, 16, 2.0))
        img += (grain * rng.uniform(6, 18))[..., None]
    if kind == 3 and rng.random() < 0.5:   # 布纹格子
        p = rng.integers(6, 20)
        chk = (((np.arange(IMG)[:, None] // p) + (np.arange(IMG)[None, :] // p)) % 2) * rng.uniform(5, 25)
        img += chk[..., None]
    img += smooth_noise(rng, 8, rng.uniform(2, 8))[..., None]
    img += rng.normal(0, 2, img.shape)
    return img


def paste(bg, cut, mask, rng):
    a, m = cut
    h, w = m.shape
    L = rng.uniform(26, 96)
    s = L / max(h, w)
    nw, nh = max(4, int(w * s)), max(4, int(h * s))
    ang = rng.uniform(0, 360)
    ai = Image.fromarray(a).resize((nw, nh), Image.BILINEAR).rotate(ang, Image.BILINEAR, expand=True)
    mi = Image.fromarray((m * 255).astype(np.uint8)).resize((nw, nh), Image.BILINEAR).rotate(ang, Image.BILINEAR, expand=True)
    if rng.random() < 0.5:
        ai, mi = ai.transpose(Image.FLIP_LEFT_RIGHT), mi.transpose(Image.FLIP_LEFT_RIGHT)
    A = np.asarray(ai).astype(np.float32)
    M = np.asarray(mi).astype(np.float32) / 255.0
    ys, xs = np.nonzero(M > 0.5)
    A, M = A[ys.min():ys.max() + 1, xs.min():xs.max() + 1], M[ys.min():ys.max() + 1, xs.min():xs.max() + 1]
    hh, ww = M.shape
    if hh >= IMG - 2 or ww >= IMG - 2:
        return None
    # 允许少量出界(物体压在裁剪框边上),框按可见部分算
    x0 = int(rng.uniform(-ww * 0.15, IMG - ww * 0.85))
    y0 = int(rng.uniform(-hh * 0.15, IMG - hh * 0.85))
    # 阴影
    sh = Image.fromarray((M * 255).astype(np.uint8)).filter(ImageFilter.GaussianBlur(rng.uniform(1.5, 4)))
    S = np.asarray(sh).astype(np.float32) / 255.0 * rng.uniform(0.2, 0.5)
    dx, dy = rng.integers(-4, 5, 2)
    out = bg.copy()
    for (arr, xo, yo, op) in ((S, x0 + dx, y0 + dy, 'shadow'), (M, x0, y0, 'obj')):
        ya, yb = max(0, yo), min(IMG, yo + hh)
        xa, xb = max(0, xo), min(IMG, xo + ww)
        if ya >= yb or xa >= xb:
            return None
        sub = arr[ya - yo:yb - yo, xa - xo:xb - xo][..., None]
        if op == 'shadow':
            out[ya:yb, xa:xb] *= (1 - sub)
        else:
            out[ya:yb, xa:xb] = out[ya:yb, xa:xb] * (1 - sub) + A[ya - yo:yb - yo, xa - xo:xb - xo] * sub
            vis = sub[..., 0] > 0.5
            vy, vx = np.nonzero(vis)
            if len(vy) < 60:
                return None
            box = [int(xa + vx.min()), int(ya + vy.min()), int(xa + vx.max()), int(ya + vy.max())]
    return out, box


def camera(img, rng):
    img = img * rng.uniform(0.95, 1.05, 3)                          # 白平衡
    img = (img - 128) * rng.uniform(0.8, 1.15) + 128 + rng.uniform(-20, 20)
    pil = Image.fromarray(np.clip(img, 0, 255).astype(np.uint8))
    if rng.random() < 0.8:
        pil = pil.filter(ImageFilter.GaussianBlur(rng.uniform(0.3, 1.0)))
    a = np.asarray(pil).astype(np.float32) + rng.normal(0, rng.uniform(1, 4), (IMG, IMG, 3))
    a = np.clip(a, 0, 255).astype(np.uint8)
    # RGB565 量化 + 展开(= 预处理硬件看到的值)
    r, g, b = a[..., 0] >> 3, a[..., 1] >> 2, a[..., 2] >> 3
    return np.stack([(r << 3) | (r >> 2), (g << 2) | (g >> 4), (b << 3) | (b >> 2)], -1).astype(np.uint8)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--src', required=True)
    ap.add_argument('--out', default='D:/riscv/dataset_f360')
    ap.add_argument('--per-class', type=int, default=500, help='每个训练场景每类张数')
    ap.add_argument('--sessions', type=int, default=4, help='训练场景数(另有 1 个测试场景 t1)')
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--classes', default='', help='逗号分隔,默认全部:' + ','.join(CLASSES))
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)
    root = Path(a.out)
    labels = {}
    classes = [c for c in a.classes.split(',') if c] or list(CLASSES)
    # 每类抠图总数尽量一样多:文件夹少的类每个文件夹多取
    cuts = {c: load_cutouts(a.src, 'Training', CLASSES[c], rng, max(160, 960 // len(CLASSES[c]))) for c in classes}
    test_cuts = {c: load_cutouts(a.src, 'Test', CLASSES[c], rng, max(80, 320 // len(CLASSES[c]))) or cuts[c] for c in classes}
    for c in cuts:
        print(c, '训练抠图', len(cuts[c]), '测试抠图', len(test_cuts[c]))
    sessions = ['s%d' % (i + 1) for i in range(a.sessions)] + ['t1']
    for sess in sessions:
        per = a.per_class // a.sessions if sess != 't1' else max(60, a.per_class // 5)
        pool = test_cuts if sess == 't1' else cuts
        idx = []
        for lab in ['background'] + classes:
            d = root / sess / lab
            d.mkdir(parents=True, exist_ok=True)
            n = per // 3 if lab == 'background' else per
            j = 0
            while j < n:
                bg = background(rng)
                if lab == 'background':
                    img, box = camera(bg, rng), None
                else:
                    cut = pool[lab][rng.integers(len(pool[lab]))]
                    r = paste(bg, cut, None, rng)
                    if r is None:
                        continue
                    img, box = camera(r[0], rng), r[1]
                stem = '%s_%s_%04d' % (lab, sess, j)
                (d / (stem + '.rgb')).write_bytes(img.tobytes())
                if j < 4:
                    Image.fromarray(img).save(d / (stem + '.png'))
                rel = '%s/%s/%s.rgb' % (sess, lab, stem)
                labels[rel] = dict(label=lab, box=box)
                idx.append(json.dumps(dict(file='%s/%s.rgb' % (lab, stem), label=lab, session=sess)))
                j += 1
        (root / sess / 'index.jsonl').write_text('\n'.join(idx) + '\n', encoding='utf-8')
        print(sess, '完成', len(idx))
    (root / 'labels.json').write_text(json.dumps(labels, ensure_ascii=False, indent=0), encoding='utf-8')
    print('写到', root, '共', len(labels), '张;测试场景 t1')


if __name__ == '__main__':
    main()
