"""合成一个假数据集(彩色几何体 + 纹理背景),目录格式与 capture.py 完全相同.
只用来冒烟测试整条工具链(autolabel -> train -> export -> 整数评估 -> RTL 仿真),不用于正式模型.

    python tools/yolo_tpu/make_synth.py --out D:/riscv/dataset_synth
"""
import argparse
import json
from pathlib import Path

import numpy as np

import common as K

SHAPES = ['disk', 'box', 'ring', 'tri', 'cross']
COLORS = [(220, 40, 40), (40, 160, 60), (40, 70, 210), (230, 200, 40), (160, 60, 200)]


def background(rng):
    yy, xx = np.mgrid[0:K.IMG, 0:K.IMG] / K.IMG
    base = rng.integers(60, 200, 3)
    grad = rng.uniform(-40, 40, 3)
    img = base[None, None, :] + grad[None, None, :] * (xx[..., None] * rng.uniform(-1, 1) + yy[..., None] * rng.uniform(-1, 1))
    img += rng.normal(0, 4, img.shape)
    for _ in range(rng.integers(0, 4)):                    # 背景上的杂纹
        y, x = rng.integers(0, K.IMG, 2)
        img[max(0, y - 2):y + 2, :] += rng.uniform(-15, 15)
    return img


def draw(img, shape, color, cx, cy, r, rng):
    yy, xx = np.mgrid[0:K.IMG, 0:K.IMG]
    dx, dy = xx - cx, yy - cy
    if shape == 'disk':
        m = dx ** 2 + dy ** 2 <= r ** 2
    elif shape == 'box':
        m = (np.abs(dx) <= r) & (np.abs(dy) <= r * 0.6)
    elif shape == 'ring':
        d2 = dx ** 2 + dy ** 2
        m = (d2 <= r ** 2) & (d2 >= (0.55 * r) ** 2)
    elif shape == 'tri':
        m = (dy <= r * 0.8) & (dy >= -r) & (np.abs(dx) <= (dy + r) * 0.6)
    else:
        m = ((np.abs(dx) <= r * 0.3) & (np.abs(dy) <= r)) | ((np.abs(dy) <= r * 0.3) & (np.abs(dx) <= r))
    shade = 1.0 + 0.15 * (dx / max(r, 1)) * rng.uniform(-1, 1)
    for c in range(3):
        img[..., c] = np.where(m, color[c] * shade + rng.normal(0, 3, m.shape), img[..., c])
    ys, xs = np.nonzero(m)
    return [int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='D:/riscv/dataset_synth')
    ap.add_argument('--sessions', type=int, default=5)
    ap.add_argument('--per-class', type=int, default=40)
    ap.add_argument('--classes', type=int, default=5)
    ap.add_argument('--seed', type=int, default=1)
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)
    root = Path(a.out)
    for s in range(1, a.sessions + 1):
        sess = 's%d' % s
        bg = background(rng)
        idx = []
        for lab, n in [('background', 5)] + [(SHAPES[i], a.per_class) for i in range(a.classes)]:
            d = root / sess / lab
            d.mkdir(parents=True, exist_ok=True)
            for j in range(n):
                img = bg * rng.uniform(0.92, 1.08) + rng.normal(0, 3, bg.shape)
                if lab != 'background':
                    i = SHAPES.index(lab)
                    r = rng.uniform(13, 40)                       # 128 输入(v1 96 输入时为 10~30)
                    cx, cy = rng.uniform(r, K.IMG - r, 2)
                    col = np.clip(np.array(COLORS[i]) * rng.uniform(0.8, 1.15), 0, 255)
                    draw(img, lab, col, cx, cy, r, rng)
                u8 = np.clip(img, 0, 255).astype(np.uint8)
                stem = '%s_%s_%03d' % (lab, sess, j)
                (d / (stem + '.rgb')).write_bytes(u8.tobytes())
                idx.append(json.dumps(dict(file='%s/%s.rgb' % (lab, stem), label=lab, session=sess)))
        (root / sess / 'index.jsonl').write_text('\n'.join(idx) + '\n', encoding='utf-8')
    print('合成数据写到', root)


if __name__ == '__main__':
    main()
