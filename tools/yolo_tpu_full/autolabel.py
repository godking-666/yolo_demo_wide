"""自动出框:同一场景(session)里,物体图 vs 空背景图做差分(去阴影)-> 连通块 -> 外接框.
一张图可以有多个同类水果:每个连通块一个框;圆形水果挨在一起时按距离变换的"腰"拆开(香蕉一串不拆).
拼图颜色:红 = 单个物体,蓝 = 多个物体,绿 = 挨着的被拆开,黄 = 可疑(太小/太大),请重点看黄/绿.

    python tools/yolo_tpu/autolabel.py --data D:/riscv/dataset
输出:
  <data>/labels.json            {文件: {"label":..., "box":[x0,y0,x1,y1] 或 null}}
  <data>/_check/<session>_<label>.png   缩略图拼图(红框),请逐张扫一眼;框错的写进 labels_fix.json
  labels_fix.json(可选,手工):{文件名(不含路径也行): [x0,y0,x1,y1] / [[框1], [框2]] / null(丢弃)}

要求:每个 session 至少 1 张 label=background 的空背景图(capture.py 先拍 5 张).
"""
import argparse
import json
from collections import deque
from pathlib import Path

import numpy as np

import common as K

NO_SPLIT = {'banana'}          # 这些类别挨在一起的算一个框
SPLIT_NECK = {'orange': 0.72, 'apple': 0.72, 'pitaya': 0.6}   # 拆分门限:圆的水果宽松,椭圆的(火龙果)严格
SAT_CORE = 0.5                 # 物体核心像素的饱和度下限(白色/灰色物体要调低或设 0)


def largest_component(mask):
    h, w = mask.shape
    seen = np.zeros_like(mask, dtype=bool)
    best, best_n = None, 0
    ys, xs = np.nonzero(mask)
    for y0, x0 in zip(ys, xs):
        if seen[y0, x0]:
            continue
        q = deque([(y0, x0)])
        seen[y0, x0] = True
        pts = []
        while q:
            y, x = q.popleft()
            pts.append((y, x))
            for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                ny, nx = y + dy, x + dx
                if 0 <= ny < h and 0 <= nx < w and mask[ny, nx] and not seen[ny, nx]:
                    seen[ny, nx] = True
                    q.append((ny, nx))
        if len(pts) > best_n:
            best_n, best = len(pts), pts
    return best, best_n


def box_from_diff(img, bg, min_area=50, split=0.65):
    f = img.astype(np.float64)
    b = bg.astype(np.float64)
    # 自动曝光/白平衡会让整体亮度漂:用四周边框的中位数做逐通道增益校正
    border = np.concatenate([f[:4].reshape(-1, 3), f[-4:].reshape(-1, 3), f[:, :4].reshape(-1, 3), f[:, -4:].reshape(-1, 3)])
    bborder = np.concatenate([b[:4].reshape(-1, 3), b[-4:].reshape(-1, 3), b[:, :4].reshape(-1, 3), b[:, -4:].reshape(-1, 3)])
    gain = (np.median(border, 0) + 1) / (np.median(bborder, 0) + 1)
    bg_g = b * gain
    d = np.abs(f - bg_g).max(axis=2)
    # 阴影:三个通道按差不多同样的比例变暗(色度不变)-> 不算物体.水果相对白纸/桌面色度变化大,不受影响
    r = (f + 4) / (bg_g + 4)
    shadow = (r.max(axis=2) < 0.97) & (r.min(axis=2) > 0.25) & (r.max(axis=2) - r.min(axis=2) < 0.25)
    d[shadow] = 0.0
    # 3x3 均值平滑去噪
    p = np.pad(d, 1, mode='edge')
    d = sum(p[y:y + K.IMG, x:x + K.IMG] for y in range(3) for x in range(3)) / 9.0
    t = max(18.0, 0.35 * float(np.percentile(d, 99.5)))
    mask = d > t
    from scipy import ndimage
    mask = ndimage.binary_opening(mask, iterations=1)
    # 水果颜色饱和(苹果/橘子/香蕉/火龙果 S 多在 0.5 以上),白纸挪动露出的木桌面、纸边 S 低:
    # 只保留"离高饱和像素 3 像素以内"的差分像素,去掉背景变化造成的大块误检
    mx, mn = f.max(axis=2), f.min(axis=2)
    sat = (mx - mn) / np.maximum(mx, 1.0)
    core = ndimage.binary_opening(mask & (sat >= SAT_CORE) & (mx >= 40), iterations=1)
    if core.sum() >= min_area:
        mask &= ndimage.binary_dilation(core, iterations=3)
        mask = ndimage.binary_opening(mask, iterations=1)
    lab, n = ndimage.label(mask)
    if n == 0:
        return [], 'too_small'
    sizes = ndimage.sum(mask, lab, range(1, n + 1))
    big = float(sizes.max())
    if big < min_area:
        return [], 'too_small'
    boxes, why = [], 'ok'
    for i, sz in enumerate(sizes):
        if sz < max(min_area, 0.15 * big):
            continue
        m = lab == (i + 1)
        if core.sum() >= min_area and (core & m).sum() < 0.4 * sz:     # 大部分不是高饱和色:背景变化,不是水果
            continue
        ys, xs = np.nonzero(m)
        y0, y1, x0, x1 = ys.min(), ys.max(), xs.min(), xs.max()
        h, w = y1 - y0 + 1, x1 - x0 + 1
        edges = (y0 == 0) + (y1 == K.IMG - 1) + (x0 == 0) + (x1 == K.IMG - 1)
        # 白纸 / 桌面挪动露出的边条:贴上下(或左右)边、又扁又长;或贴两条边以上且很空
        if ((y0 == 0 or y1 == K.IMG - 1) and h <= 24 and w >= 3 * h) or \
           ((x0 == 0 or x1 == K.IMG - 1) and w <= 24 and h >= 3 * w) or \
           (edges >= 2 and sz < 0.35 * h * w):
            continue
        m = ndimage.binary_fill_holes(m)                    # 贴纸 / 高光造成的空洞先补上,免得被误拆
        parts = split_touching(m, split) if split else [m]
        for pm in parts:
            ys, xs = np.nonzero(pm)
            boxes.append([max(0, int(xs.min()) - 1), max(0, int(ys.min()) - 1),
                          min(K.IMG - 1, int(xs.max()) + 1), min(K.IMG - 1, int(ys.max()) + 1)])
        if len(parts) > 1:
            why = 'split'
    if not boxes:
        return [], 'too_small'
    boxes.sort(key=lambda b: -(b[2] - b[0]) * (b[3] - b[1]))
    if any((b[2] - b[0]) * (b[3] - b[1]) > 0.92 * K.IMG * K.IMG for b in boxes):
        why = 'too_big'
    if len(boxes) > 1 and why == 'ok':
        why = 'multi'
    return boxes, why


def split_touching(m, neck=0.65):
    """两个圆形水果挨在一起时,距离变换上有两个峰、中间有"腰":按峰拆开.椭圆(一条平的脊)不拆."""
    from scipy import ndimage
    dist = ndimage.distance_transform_edt(m)
    vmax = float(dist.max())
    if vmax < 6:
        return [m]
    loc = (dist == ndimage.maximum_filter(dist, size=5)) & (dist >= 0.45 * vmax)
    cand = sorted(zip(*np.nonzero(loc)), key=lambda p: -dist[p])
    keep = []
    for p in cand:
        ok = True
        for q in keep:
            nn = int(max(abs(p[0] - q[0]), abs(p[1] - q[1]))) + 1
            line = [dist[int(round(p[0] + (q[0] - p[0]) * k / nn)), int(round(p[1] + (q[1] - p[1]) * k / nn))] for k in range(nn + 1)]
            if min(line) >= neck * min(dist[p], dist[q]):     # 中间没有明显的腰 -> 同一个物体
                ok = False
                break
        if ok:
            keep.append(p)
    if len(keep) < 2:
        return [m]
    ys, xs = np.nonzero(m)
    cost = np.stack([np.hypot(ys - c[0], xs - c[1]) - dist[c] for c in keep])   # 按"到峰的距离 - 半径"分配
    own = cost.argmin(0)
    parts = []
    for k in range(len(keep)):
        pm = np.zeros_like(m)
        pm[ys[own == k], xs[own == k]] = True
        if pm.sum() >= 0.15 * m.sum():
            parts.append(pm)
    return parts if len(parts) > 1 else [m]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--data', default='D:/riscv/dataset')
    a = ap.parse_args()
    root = Path(a.data)
    items = K.scan_dataset(root)
    if not items:
        raise SystemExit('没找到数据:%s/<session>/index.jsonl' % root)
    fix = {}
    fpath = root / 'labels_fix.json'
    if fpath.exists():
        fix = json.loads(fpath.read_text(encoding='utf-8'))
    labels, warn = {}, []
    (root / '_check').mkdir(exist_ok=True)
    sessions = sorted({it['session'] for it in items})
    for s in sessions:
        bgs = [K.read_rgb(it['file']) for it in items if it['session'] == s and it['label'] == 'background']
        if not bgs:
            raise SystemExit('场景 %s 没有 background 图:先用 capture.py --label background 拍几张' % s)
        bg = np.median(np.stack(bgs), axis=0)
        by_label = {}
        for it in items:
            if it['session'] != s:
                continue
            rel = str(Path(it['file']).relative_to(root)).replace('\\', '/')
            if it['label'] == 'background':
                labels[rel] = dict(label='background', box=None)
                continue
            img = K.read_rgb(it['file'])
            # 香蕉一串算一个框(不拆);圆形水果挨着时按"腰"拆开
            boxes, why = box_from_diff(img, bg, split=0 if it['label'] in NO_SPLIT else SPLIT_NECK.get(it['label'], 0.65))
            name = Path(rel).name
            if rel in fix or name in fix:
                f = fix.get(rel, fix.get(name))
                boxes, why = ([] if f is None else ([f] if isinstance(f[0], (int, float)) else f)), 'manual'
            if why not in ('ok', 'manual', 'multi', 'split'):
                warn.append('%s: %s' % (rel, why))
            if not boxes:
                continue
            boxes = [[int(v) for v in b] for b in boxes]
            labels[rel] = dict(label=it['label'], box=boxes[0], boxes=boxes, auto=why)
            vis = img.copy()
            col = {'ok': (255, 0, 0), 'manual': (255, 0, 0), 'multi': (0, 160, 255), 'split': (0, 220, 0)}.get(why, (255, 255, 0))
            for b in boxes:
                K.draw_box(vis, b, col)
            by_label.setdefault(it['label'], []).append(vis)
        for lab, ims in by_label.items():
            K.write_png(root / '_check' / ('%s_%s.png' % (s, lab)), K.contact_sheet(ims))
    (root / 'labels.json').write_text(json.dumps(labels, ensure_ascii=False, indent=1), encoding='utf-8')
    cls = sorted({v['label'] for v in labels.values() if v['label'] != 'background'})
    print('场景 %d 个,图 %d 张,类别 %s' % (len(sessions), len(labels), cls))
    for c in cls:
        n = sum(1 for v in labels.values() if v['label'] == c)
        print('  %-12s %d' % (c, n))
    print('  %-12s %d' % ('background', sum(1 for v in labels.values() if v['label'] == 'background')))
    if warn:
        print('需要人工看一眼的 %d 张(黄框):' % len(warn))
        for w in warn[:30]:
            print('  ' + w)
    print('请打开 %s 下的拼图检查框;框错的写进 labels_fix.json 后重跑本脚本' % (root / '_check'))


if __name__ == '__main__':
    main()
