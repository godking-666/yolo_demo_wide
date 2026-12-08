#!/usr/bin/env python3
"""lz_pack.py in out : 简单 LZ77 压缩(解压在 boot.c 的 unpack)。格式:u32 原长;t<128 → t+1 个字面字节;t>=128 → 长度 (t&127)+3,u16 回溯偏移"""
import struct, sys
def pack(b):
    n = len(b); out = bytearray(struct.pack('<I', n)); lit = bytearray(); heads = {}
    def flush():
        while lit:
            k = lit[:128]; out.append(len(k) - 1); out.extend(k); del lit[:128]
    i = 0
    while i < n:
        best_l = 0; best_o = 0
        if i + 3 <= n:
            for j in reversed(heads.get(b[i:i + 3], [])[-48:]):
                o = i - j
                if o > 65535: break
                l = 3
                while l < 130 and i + l < n and b[j + l] == b[i + l]: l += 1
                if l > best_l: best_l, best_o = l, o
                if l == 130: break
        if best_l >= 3:
            flush(); out.append(128 + best_l - 3); out.extend(struct.pack('<H', best_o)); step = best_l
        else:
            lit.append(b[i]); step = 1
        for k in range(i, min(i + step, n - 2)): heads.setdefault(b[k:k + 3], []).append(k)
        i += step
    flush(); return bytes(out)
def unpack(s):
    n = struct.unpack_from('<I', s)[0]; d = bytearray(); p = 4
    while len(d) < n:
        t = s[p]; p += 1
        if t < 128: d += s[p:p + t + 1]; p += t + 1
        else:
            l = (t & 127) + 3; o = s[p] | (s[p + 1] << 8); p += 2
            for _ in range(l): d.append(d[-o])
    return bytes(d)
if __name__ == '__main__':
    b = open(sys.argv[1], 'rb').read(); c = pack(b)
    assert unpack(c) == b, 'LZ 自检失败'
    open(sys.argv[2], 'wb').write(c); print('payload %d -> %d B (LZ)' % (len(b), len(c)))
