"""yolo_tpu 公共定义:网络结构、数据读取、PNG 输出、整数参考(与 TPU v10 逐位一致).

网络结构必须与硬件仿真 tpu-main/sim/tpu/net/gen_net.py 的 LAYERS 一致.
"""
import json
import struct
import zlib
from pathlib import Path

import numpy as np

IMG = 128                # 预处理输出 128x128 RGB888(v2:画面中央 640x640 按 5:1 采样)
GRID = 16                # 检测网格 16x16(stride 8)
NA = 3                   # anchor 数
C_LANE = 8               # TPU 输入通道并行度
P_LANE = 16              # TPU 输出通道并行度
MAX_CIN = 128            # TPU v2 位流:NCBMAX = 16 -> cin <= 128;MAX_W = 128

# 主干各层输出通道(stride 依次为 2,1,2,1,2,1,1,1;输入 8 通道 = RGB + 5 个 0)
#   base:与 v1 相同的宽度(后 4 层 64 通道)
#   wide:后 4 层加宽到 128 通道(TPU v2 位流才支持)
ARCHES = {
    'base': [16, 32, 32, 64, 64, 64, 64, 64],
    'wide': [16, 32, 32, 64, 128, 128, 128, 128],
}
STRIDES = [2, 1, 2, 1, 2, 1, 1, 1]
ARCH = 'base'
BACKBONE = []            # (H, W, cin, cout, k, stride, pad, relu);set_arch() 原地重建


def set_arch(name):
    """选择主干宽度;BACKBONE 原地修改,已 import common 的模块看到的是同一个列表."""
    global ARCH
    if name not in ARCHES:
        raise ValueError('未知结构 %s(可选 %s)' % (name, ','.join(ARCHES)))
    ARCH = name
    BACKBONE.clear()
    h, cin = IMG, C_LANE
    for cout, s in zip(ARCHES[name], STRIDES):
        assert cin <= MAX_CIN
        BACKBONE.append((h, h, cin, cout, 3, s, 1, 1))
        h //= s
        cin = cout
    assert h == GRID


set_arch('base')


def head_cout(ncls):
    n = NA * (5 + ncls)
    return (n + P_LANE - 1) // P_LANE * P_LANE


def layers(ncls):
    return BACKBONE + [(GRID, GRID, BACKBONE[-1][3], head_cout(ncls), 1, 1, 0, 0)]


# ---------------------------------------------------------------- 数据
def read_rgb_hw(path, h, w):
    b = Path(path).read_bytes()
    assert len(b) == h * w * 3, path
    return np.frombuffer(b, dtype=np.uint8).reshape(h, w, 3)


def read_rgb(path):
    b = Path(path).read_bytes()
    assert len(b) == IMG * IMG * 3, path
    return np.frombuffer(b, dtype=np.uint8).reshape(IMG, IMG, 3)


def scan_dataset(root):
    """返回 [{file, label, session}],来自 capture.py 写的 <root>/<session>/index.jsonl."""
    root = Path(root)
    items = []
    for idx in sorted(root.glob('*/index.jsonl')):
        session = idx.parent.name
        seen = set()
        for line in idx.read_text(encoding='utf-8').splitlines():
            if not line.strip():
                continue
            r = json.loads(line)
            f = idx.parent / r['file']
            if f.exists() and str(f) not in seen:
                seen.add(str(f))
                items.append(dict(file=str(f), label=r['label'], session=session))
    return items


def write_png(path, rgb):
    h, w, _ = rgb.shape
    raw = b''.join(b'\x00' + rgb[y].tobytes() for y in range(h))

    def chunk(tag, data):
        return struct.pack('>I', len(data)) + tag + data + struct.pack('>I', zlib.crc32(tag + data) & 0xFFFFFFFF)
    png = b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0))
    png += chunk(b'IDAT', zlib.compress(raw, 6)) + chunk(b'IEND', b'')
    Path(path).write_bytes(png)


def draw_box(img, box, color=(255, 0, 0)):
    x0, y0, x1, y1 = [int(round(v)) for v in box]
    h, w, _ = img.shape
    x0, x1 = max(0, min(w - 1, x0)), max(0, min(w - 1, x1))
    y0, y1 = max(0, min(h - 1, y0)), max(0, min(h - 1, y1))
    img[y0, x0:x1 + 1] = color
    img[y1, x0:x1 + 1] = color
    img[y0:y1 + 1, x0] = color
    img[y0:y1 + 1, x1] = color


def contact_sheet(images, cols=10, scale=2):
    n = len(images)
    rows = (n + cols - 1) // cols
    t = IMG * scale + 4
    sheet = np.full((rows * t, cols * t, 3), 40, dtype=np.uint8)
    for i, im in enumerate(images):
        r, c = divmod(i, cols)
        big = im.repeat(scale, 0).repeat(scale, 1)
        sheet[r * t + 2:r * t + 2 + IMG * scale, c * t + 2:c * t + 2 + IMG * scale] = big
    return sheet


# ---------------------------------------------------------------- 整数参考(= TPU v10)
def requant(acc, shift, relu):
    acc = acc.astype(np.int64)
    mag = np.abs(acc)
    if shift > 0:
        mag = (mag + (1 << (shift - 1))) >> shift
    v = np.where(acc < 0, -mag, mag)
    return np.clip(v, 0, 127) if relu else np.clip(v, -128, 127)


def conv_acc(act, wgt, bias, stride, pad):
    """act (CIN,H,W), wgt (COUT,CIN,K,K), bias (COUT,) -> int64 acc"""
    cin, h, w = act.shape
    cout, _, k, _ = wgt.shape
    a = np.pad(act.astype(np.int64), ((0, 0), (pad, pad), (pad, pad)))
    ho = (h + 2 * pad - k) // stride + 1
    wo = (w + 2 * pad - k) // stride + 1
    acc = np.zeros((cout, ho, wo), dtype=np.int64)
    wg = wgt.astype(np.int64)
    for ky in range(k):
        for kx in range(k):
            patch = a[:, ky:ky + stride * (ho - 1) + 1:stride, kx:kx + stride * (wo - 1) + 1:stride]
            acc += np.einsum('oc,chw->ohw', wg[:, :, ky, kx], patch)
    return acc + bias.astype(np.int64)[:, None, None]


def input_tensor(rgb):
    """HxWx3 uint8 -> (8,H,W) int8 语义:RGB-128,补 5 个 0 通道(= 预处理输出);全屏版 H,W = 144,256"""
    x = np.zeros((C_LANE, rgb.shape[0], rgb.shape[1]), dtype=np.int64)
    x[:3] = rgb.transpose(2, 0, 1).astype(np.int64) - 128
    return x


def run_int(pack, rgb, keep=False):
    """pack: export 生成的整数模型 dict;返回检测头输出 (cout,12,12) int,及可选各层输出"""
    x = input_tensor(rgb)
    outs = []
    for L in pack['layers']:
        acc = conv_acc(x, L['w'], L['b'], L['s'], L['p'])
        x = requant(acc, L['shift'], L['relu'])
        if keep:
            outs.append(x)
    return (x, outs) if keep else x


def to_ddr(t):
    """(CH,H,W) int -> TPU DDR 布局 [row][cb][col][8] 字节"""
    ch, h, w = t.shape
    x = (t.astype(np.int64) & 0xFF).astype(np.uint8)
    return x.reshape(ch // C_LANE, C_LANE, h, w).transpose(2, 0, 3, 1).tobytes()


def weights_bytes(wgt):
    """(COUT,CIN,K,K) int8 -> O_CB_K_I"""
    cout, cin, k, _ = wgt.shape
    x = (wgt.astype(np.int64) & 0xFF).astype(np.uint8)
    return x.reshape(cout, cin // C_LANE, C_LANE, k * k).transpose(0, 1, 3, 2).tobytes()


# ---------------------------------------------------------------- 检测头解码(与固件同算法)
def sigmoid(x):
    return 1.0 / (1.0 + np.exp(-x))


def decode(head_q, head_F, anchors, ncls, obj_thresh=0.5, max_boxes=5, nms_iou=0.45):
    """head_q (cout,12,12) int8 -> [(score, cls, x0,y0,x1,y1)] 像素坐标"""
    v = head_q.astype(np.float64) / (1 << head_F)
    dets = []
    for a in range(NA):
        base = a * (5 + ncls)
        tx, ty, tw, th, to = (v[base + j] for j in range(5))
        cl = v[base + 5:base + 5 + ncls]
        obj = sigmoid(to)
        for gy in range(GRID):
            for gx in range(GRID):
                if obj[gy, gx] < obj_thresh:
                    continue
                k = int(np.argmax(cl[:, gy, gx]))
                cx = (gx + sigmoid(tx[gy, gx])) / GRID * IMG
                cy = (gy + sigmoid(ty[gy, gx])) / GRID * IMG
                bw = anchors[a][0] * np.exp(np.clip(tw[gy, gx], -6, 4)) / GRID * IMG
                bh = anchors[a][1] * np.exp(np.clip(th[gy, gx], -6, 4)) / GRID * IMG
                dets.append((float(obj[gy, gx]), k, cx - bw / 2, cy - bh / 2, cx + bw / 2, cy + bh / 2))
    dets.sort(key=lambda d: -d[0])
    keep = []
    for d in dets:
        if all(d[1] != k[1] or iou(d[2:], k[2:]) < nms_iou for k in keep):
            keep.append(d)
        if len(keep) >= max_boxes:
            break
    return keep


def iou(a, b):
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    ua = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / ua if ua > 0 else 0.0
