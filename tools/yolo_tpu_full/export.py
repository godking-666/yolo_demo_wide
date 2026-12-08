"""把 QAT 模型导出成 TPU 整数模型包,并用与硬件逐位一致的整数参考评估识别率.

    python tools/yolo_tpu/export.py --ckpt D:/riscv/yolo_out/model_qat.pt --data D:/riscv/dataset --test-sessions s5
输出 <out>/model_pack/:
  model.bin        固件运行时加载的模型包(格式见下),可经串口下发 / 换权重
  yolo_model.h     同一模型包的 C 数组(直接编进固件)
  model.json       逐层 shift/Fw/Fout、anchor、类别、阈值,以及整数模型的测试集指标
  eval_int.json    整数模型(= 板上 TPU 结果)在测试集上的识别率
  net_stim/        给 tpu-main/sim/tpu/net/run_net.py 的激励:真实权重 + 一张测试图,RTL 逐层比对
  golden/          板上自检用:一张测试图 rgb + 期望检测头输出 + 期望检测结果

model.bin 格式(小端,所有偏移相对包首,权重 32 字节对齐):
  0   char[4] "YTPU"   4 u32 version=1   8 u32 n_layers   12 u32 ncls   16 u32 na   20 u32 grid
  24  u32 img          28 i32 head_F     32 i32 obj_thresh_q(检测头 int8 置信度 logit 阈值)
  36  u32 total_bytes  40 u32 bias_off   44 u32 lut_off
  48  i32 anchors_q8[na*2](网格单位 x256)
  48+8*na  char names[ncls][16]
  然后 n_layers 个层描述,每个 16 个 u32:
        h w cin cout k stride pad relu shift wt_off wt_bytes bias_idx out_h out_w 0 0
  然后 int32 bias[](所有层串接);lut_off 处 int32 sig16[256]、exp16[256](检测头 int8 值 q 的
  sigmoid(q/2^F) 与 exp(clip(q/2^F,-6,4)),Q16 定点,下标 q+128 —— 固件解码不用浮点);
  再按 32 对齐放各层权重(O_CB_K_I).
"""
import argparse
import json
import math
import struct
from pathlib import Path

import numpy as np

import common as K


def build_pack(layers, classes, anchors, head_F, obj_q):
    ncls = len(classes)
    hdr_len = 48 + 8 * K.NA + 16 * ncls + 64 * len(layers)
    biases = np.concatenate([L['b'] for L in layers]).astype(np.int64)
    bias_off = (hdr_len + 31) // 32 * 32
    lut_off = (bias_off + 4 * len(biases) + 31) // 32 * 32
    wt_ptr = lut_off + 2 * 256 * 4
    descs, wblobs, bidx = [], [], 0
    shapes = K.layers(ncls)
    for L, (h, w, cin, cout, k, s, p, r) in zip(layers, shapes):
        wb = K.weights_bytes(L['w'])
        ho, wo = (h + 2 * p - k) // s + 1, (w + 2 * p - k) // s + 1
        descs.append([h, w, cin, cout, k, s, p, r, L['shift'], wt_ptr, len(wb), bidx, ho, wo, 0, 0])
        wblobs.append((wt_ptr, wb))
        wt_ptr += (len(wb) + 31) // 32 * 32
        bidx += cout
    total = wt_ptr
    buf = bytearray(total)
    struct.pack_into('<4s11I', buf, 0, b'YTPU', 1, len(layers), ncls, K.NA, K.GRID, K.IMG,
                     head_F & 0xFFFFFFFF, obj_q & 0xFFFFFFFF, total, bias_off, lut_off)
    qs = np.arange(-128, 128) / float(1 << head_F)
    sig16 = np.round(65536.0 / (1.0 + np.exp(-qs))).astype(np.int64)
    exp16 = np.round(65536.0 * np.exp(np.clip(qs, -6, 4))).astype(np.int64)
    struct.pack_into('<512i', buf, lut_off, *[int(v) for v in np.concatenate([sig16, exp16])])
    o = 48
    for (aw, ah) in anchors:
        struct.pack_into('<ii', buf, o, int(round(aw * 256)), int(round(ah * 256)))
        o += 8
    for c in classes:
        nb = c.encode('ascii', 'replace')[:15]
        buf[o:o + len(nb)] = nb
        o += 16
    for d in descs:
        struct.pack_into('<16I', buf, o, *d)
        o += 64
    assert o <= bias_off
    struct.pack_into('<%di' % len(biases), buf, bias_off, *[int(v) for v in biases])
    for off, wb in wblobs:
        buf[off:off + len(wb)] = wb
    return bytes(buf), descs


def write_header(path, pack, classes):
    lines = ['/* 自动生成:tools/yolo_tpu/export.py —— 裁剪版 Tiny-YOLO 整数模型包(TPU v10) */',
             '#ifndef YOLO_MODEL_H', '#define YOLO_MODEL_H', '#include <stdint.h>',
             '#define YOLO_PACK_BYTES %du' % len(pack),
             '/* 类别:%s */' % ', '.join(classes),
             'static const uint8_t yolo_pack[%d] __attribute__((aligned(32))) = {' % len(pack)]
    for i in range(0, len(pack), 24):
        lines.append('    ' + ','.join('0x%02x' % b for b in pack[i:i + 24]) + ',')
    lines += ['};', '#endif', '']
    Path(path).write_text('\n'.join(lines), encoding='utf-8')


def net_stim(out, layers, rgb, ncls):
    """生成 run_net.py 能直接用的激励(与 gen_net.py 同格式,地址布局相同)"""
    ACT_BASE, ACT_STEP, WT_BASE, DDR_BYTES = 0x0010_0000, 0x0004_0000, 0x0040_0000, 0x0050_0000
    out.mkdir(parents=True, exist_ok=True)
    ddr = bytearray(DDR_BYTES)
    x = K.input_tensor(rgb)
    inp = K.to_ddr(x)
    ddr[ACT_BASE:ACT_BASE + len(inp)] = inp
    desc, biases, expect = [], [], {}
    wt = WT_BASE
    shapes = K.layers(ncls)
    for i, (L, (h, w, cin, cout, k, s, p, r)) in enumerate(zip(layers, shapes)):
        y = K.requant(K.conv_acc(x, L['w'], L['b'], s, p), L['shift'], r)
        ho, wo = y.shape[1:]
        wb = K.weights_bytes(L['w'])
        ddr[wt:wt + len(wb)] = wb
        md = s | (p << 2) | ((1 if k == 1 else 0) << 3) | (r << 4) | (L['shift'] << 8)
        oa = ACT_BASE + (i + 1) * ACT_STEP
        desc += [h, w, cin, cout, md, ACT_BASE + i * ACT_STEP, h * w * cin, oa, ho * wo * cout,
                 wo * 8, wo * cout, ho, wt, len(biases), 3, 0]
        biases += [int(v) & 0xFFFFFFFF for v in L['b']]
        expect['L%d' % i] = np.frombuffer(K.to_ddr(y), dtype=np.uint8)
        expect['A%d' % i] = np.array([oa])
        wt += (len(wb) + 31) // 32 * 32
        x = y
    with (out / 'ddr_init.hex').open('w') as f:
        for beat in range(DDR_BYTES // 32):
            c = ddr[beat * 32:(beat + 1) * 32]
            if any(c):
                f.write('@%x\n%s\n' % (beat, c[::-1].hex()))
    (out / 'bias.hex').write_text(''.join('%08x\n' % b for b in biases))
    (out / 'desc.hex').write_text(''.join('%08x\n' % v for v in desc))
    (out / 'params.vh').write_text('localparam NL = %d;\nlocalparam NBIAS = %d;\nlocalparam DDR_BEATS = %d;\n'
                                   % (len(layers), len(biases), DDR_BYTES // 32))
    np.savez(out / 'expect.npz', **expect)


def run(ckpt, data, test_sessions, out_dir, obj_thresh=None, dump_scores=None):
    import torch
    import model as M
    import train as T
    ck = torch.load(ckpt, map_location='cpu', weights_only=False)
    classes, anchors = ck['classes'], ck['anchors']
    if ck.get('img', 96) != K.IMG:
        raise SystemExit('checkpoint 是 %d 输入训练的,当前工具链是 %d(请重新训练)' % (ck.get('img', 96), K.IMG))
    K.set_arch(ck.get('arch', 'base'))
    thr = obj_thresh if obj_thresh is not None else ck.get('obj_thresh', 0.5)
    layers_f = [[w, b, s, p, r] for w, b, (s, p, r) in zip(ck['w'], ck['b'], ck['meta'])]
    q = M.QNet(layers_f, ck['fouts'])
    layers = q.export_int()
    head_F = layers[-1]['fout']
    obj_q = int(math.floor(math.log(thr / (1 - thr)) * (1 << head_F)))
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)

    # ---- 整数模型评估(就是板上 TPU 会算出的结果)----
    _, te = T.load_split(data, classes, test_sessions)
    dets, gts = [], []
    for img, tgt, rel in te:
        head = K.run_int(dict(layers=layers), img)
        dets.append(K.decode(head, head_F, anchors, len(classes), thr))
        gts.append(tgt)
    pairs = []                                       # 逐候选框 (分数, 是否命中), 只用于画 F1 曲线
    r_int = T.evaluate(dets, gts, len(classes), pairs_out=pairs)
    if dump_scores:
        dp = Path(dump_scores)
        dp.parent.mkdir(parents=True, exist_ok=True)
        with dp.open('w', encoding='utf-8') as f:
            f.write('# npos,%d\n' % sum(len(g) for g in gts))
            f.write('score,hit\n')
            for sc, ht in pairs:
                f.write('%.6f,%d\n' % (sc, ht))
        print('逐检测分数已写入 %s（%d 个候选框）' % (dp, len(pairs)))
    with torch.no_grad():
        r_qat = T.evaluate(T.predict(q, [x[0] for x in te], anchors, len(classes), torch.device('cpu'), thr),
                           gts, len(classes))
    print('整数模型(=TPU)测试集:', r_int)
    print('QAT 浮点模拟       :', r_qat)

    pack, descs = build_pack(layers, classes, anchors, head_F, obj_q)
    (out / 'model.bin').write_bytes(pack)
    write_header(out / 'yolo_model.h', pack, classes)
    cyc = sum(d[3] // K.P_LANE * d[12] * d[13] * (d[2] // K.C_LANE) * d[4] * d[4] for d in descs)
    meta = dict(arch=K.ARCH, img=K.IMG, grid=K.GRID, classes=classes, anchors=anchors, head_F=head_F, obj_thresh=thr, obj_thresh_q=obj_q,
                pack_bytes=len(pack), ideal_tpu_cycles=cyc, ideal_ms_93p75MHz=round(cyc / 93750.0, 3),
                layers=[dict(shift=L['shift'], fw=L['fw'], fin=L['fin'], fout=L['fout'], relu=L['relu'],
                             stride=L['s'], cout=int(L['w'].shape[0]), cin=int(L['w'].shape[1]),
                             k=int(L['w'].shape[2])) for L in layers],
                test_sessions=test_sessions, eval_int=r_int, eval_qat=r_qat)
    (out / 'model.json').write_text(json.dumps(meta, ensure_ascii=False, indent=1), encoding='utf-8')
    (out / 'eval_int.json').write_text(json.dumps(r_int, indent=1), encoding='utf-8')

    # ---- RTL 激励 + 板上自检数据:取第一张有物体的测试图 ----
    pick = next((x for x in te if x[1] and x[0].shape[:2] == (K.IMG, K.IMG)), None)
    if pick is None:                                     # 测试集全是 256x144:取一张有物体的图的中央 128x128
        src = next((x for x in te if x[1]), te[0])
        h, w = src[0].shape[:2]
        y0, x0 = (h - K.IMG) // 2, (w - K.IMG) // 2
        pick = (np.ascontiguousarray(src[0][y0:y0 + K.IMG, x0:x0 + K.IMG]), [], src[2] + ' (中央 128x128)')
    net_stim(out / 'net_stim', layers, pick[0], len(classes))
    g = out / 'golden'
    g.mkdir(exist_ok=True)
    head = K.run_int(dict(layers=layers), pick[0])
    (g / 'image.rgb').write_bytes(pick[0].tobytes())
    (g / 'head.bin').write_bytes(K.to_ddr(head))
    det = K.decode(head, head_F, anchors, len(classes), thr)
    (g / 'expect.json').write_text(json.dumps(dict(source=pick[2], gt=pick[1], dets=det), indent=1))
    K.write_png(g / 'image.png', pick[0])
    print('模型包 %d 字节 -> %s;理想 TPU 周期 %d(%.2f ms @93.75MHz)' % (len(pack), out, cyc, cyc / 93750.0))
    return r_int


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ckpt', default='D:/riscv/yolo_out/model_qat.pt')
    ap.add_argument('--data', default='D:/riscv/dataset')
    ap.add_argument('--test-sessions', required=True)
    ap.add_argument('--out', default=None)
    ap.add_argument('--obj-thresh', type=float, default=None)
    ap.add_argument('--dump-scores', default='', help='把每个候选框的分数与命中情况写成 csv, 供 plot_f1.py 画置信度-F1 曲线')
    a = ap.parse_args()
    out = Path(a.out) if a.out else Path(a.ckpt).parent / 'model_pack'
    run(a.ckpt, a.data, a.test_sessions.split(','), out, a.obj_thresh, a.dump_scores or None)


if __name__ == '__main__':
    main()
