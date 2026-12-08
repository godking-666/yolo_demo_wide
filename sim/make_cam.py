"""仿真相机帧(全屏版):把 256x144 测试图每像素放大成 5x5,正好铺满 1280x720 画面,
写成 cam_frame.hex(RGB565).预处理按 (5u+2, 5v+2) 采样,正好取回原图(经 RGB565 量化).
    python make_cam.py --rgb some.rgb --out run_cam/cam_frame.hex [--expect-rgb q.rgb]
"""
import argparse
import numpy as np


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--rgb', required=True)
    ap.add_argument('--out', default='cam_frame.hex')
    ap.add_argument('--expect-rgb', default=None, help='输出 RGB565 量化后再展开的 256x144 图(= 预处理应得到的像素)')
    a = ap.parse_args()
    img = np.fromfile(a.rgb, dtype=np.uint8).reshape(144, 256, 3)
    frame = np.repeat(np.repeat(img, 5, axis=0), 5, axis=1)          # 720 x 1280
    r = frame[..., 0].astype(np.uint16) >> 3
    g = frame[..., 1].astype(np.uint16) >> 2
    b = frame[..., 2].astype(np.uint16) >> 3
    p = (r << 11) | (g << 5) | b
    with open(a.out, 'w') as f:
        f.write('\n'.join('%04x' % v for v in p.reshape(-1)) + '\n')
    if a.expect_rgb:
        q = img.astype(np.uint16)
        r5, g6, b5 = q[..., 0] >> 3, q[..., 1] >> 2, q[..., 2] >> 3
        e = np.stack([(r5 << 3) | (r5 >> 2), (g6 << 2) | (g6 >> 4), (b5 << 3) | (b5 >> 2)], -1).astype(np.uint8)
        e.tofile(a.expect_rgb)
    print('cam frame -> %s' % a.out)


if __name__ == '__main__':
    main()
