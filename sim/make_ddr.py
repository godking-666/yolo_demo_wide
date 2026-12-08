"""生成仿真 DDR 预置(32 位一行,@字地址):模型包 + 自检输入 + 'TEST' 标记(含期望检测头 CRC).
    python make_ddr.py --pack model.bin --image image.rgb --out preload.hex
    python make_ddr.py --random --out preload.hex      (随机权重模型包,只测软硬件通路)
"""
import argparse, struct, sys, zlib
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent / 'ref'))     # 整数参考模型(common.py / export.py,与 TPU 逐位一致)
import common as K
import export as E

PACK_A, IMG, TAG = 0x0300_0000, 0x0394_0000, 0x039C_0000      # 与 sw/hw.h 一致(全屏版:自检输入 294912 B,TAG 后移)
IN_H, IN_W = 144, 256                                           # 全屏版网络输入(1280x720 按 5:1)


def parse_pack(b):
    magic, ver, nl, ncls, na, grid, img, hf, objq, total, boff, loff = struct.unpack_from('<4s11I', b, 0)
    o = 48 + 8 * na + 16 * ncls
    layers = []
    biases = np.frombuffer(b, dtype='<i4', offset=boff, count=sum(struct.unpack_from('<16I', b, o + 64 * i)[3] for i in range(nl)))
    for i in range(nl):
        d = struct.unpack_from('<16I', b, o + 64 * i)
        h, w, cin, cout, k, s, p, r, sh, wo, wb, bi = d[:12]
        wq = np.frombuffer(b, dtype=np.int8, offset=wo, count=wb).astype(np.int64)
        wq = wq.reshape(cout, cin // 8, k * k, 8).transpose(0, 1, 3, 2).reshape(cout, cin, k, k)
        layers.append(dict(w=wq, b=biases[bi:bi + cout].astype(np.int64), s=s, p=p, relu=r, shift=sh))
    return layers, ncls


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pack'); ap.add_argument('--image'); ap.add_argument('--random', action='store_true')
    ap.add_argument('--out', default='preload.hex'); ap.add_argument('--halt', type=int, default=1)
    ap.add_argument('--arch', default='base'); ap.add_argument('--save-pack', default=None)
    ap.add_argument('--tpu-p', type=int, default=32, help='位流 TPU 的 P(输出通道并行度),检测头补零到它的倍数')
    a = ap.parse_args()
    rng = np.random.default_rng(7)
    K.set_arch(a.arch)
    if a.random:
        ncls = 5
        layers = []
        x = K.input_tensor(rng.integers(0, 256, (K.IMG, K.IMG, 3)).astype(np.uint8))
        for (h, w, cin, cout, k, s, p, r) in K.layers(ncls):
            wq = rng.integers(-60, 61, (cout, cin, k, k))
            acc = K.conv_acc(x, wq, np.zeros(cout, dtype=np.int64), s, p)
            sh = int(np.clip(np.ceil(np.log2(np.percentile(np.abs(acc), 99.5) / 96.0 + 1e-9)), 0, 31))
            b = rng.integers(-(1 << max(sh, 1)), 1 << max(sh, 1), cout)
            layers.append(dict(w=wq, b=b, s=s, p=p, relu=r, shift=sh))
            x = K.requant(K.conv_acc(x, wq, b, s, p), sh, r)
        pack, _ = E.build_pack(layers, ['disk', 'box', 'ring', 'tri', 'cross'],
                               [(2.0, 2.0), (4.0, 4.0), (7.0, 7.0)], 4, -16)
        rgb = rng.integers(0, 256, (K.IMG, K.IMG, 3)).astype(np.uint8)
    else:
        pack = Path(a.pack).read_bytes()
        layers, ncls = parse_pack(pack)
        rgb = K.read_rgb_hw(a.image, IN_H, IN_W)
    if a.save_pack:
        Path(a.save_pack).write_bytes(pack)
    head = K.run_int(dict(layers=layers), rgb)
    if a.tpu_p > 1 and head.shape[0] % a.tpu_p:              # 固件把检测头 cout 补零到 P 的倍数,CRC 按补零后的布局算
        cp = (head.shape[0] + a.tpu_p - 1) // a.tpu_p * a.tpu_p
        head = np.concatenate([head, np.zeros((cp - head.shape[0],) + head.shape[1:], head.dtype)])
    head_crc = zlib.crc32(K.to_ddr(head)) & 0xffffffff
    inp = K.to_ddr(K.input_tensor(rgb))
    words = {}
    def put(addr, data):
        data = bytes(data) + b'\0' * ((-len(data)) % 4)
        for i in range(0, len(data), 4):
            words[(addr + i) // 4] = struct.unpack_from('<I', data, i)[0]
    put(PACK_A, pack); put(IMG, inp)
    put(TAG, struct.pack('<4sII', b'TEST', head_crc, a.halt))
    with open(a.out, 'w') as f:
        prev = None
        for k in sorted(words):
            if prev is None or k != prev + 1:
                f.write('@%x\n' % k)
            f.write('%08x\n' % words[k]); prev = k
    print('pack %d B, head crc %08x -> %s' % (len(pack), head_crc, a.out))


if __name__ == '__main__':
    main()
