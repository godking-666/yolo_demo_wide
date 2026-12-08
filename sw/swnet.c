/* 纯 CPU 软件实现同一个整数网络(对比基准):与 TPU / Python 整数参考逐位一致.
 * 数据布局与 TPU 相同:激活 [row][cin/8][col][8] int8,权重 [cout][cin/8][k*k][8] int8,bias int32,
 * 每层 acc -> 按 2 的幂右移(四舍五入,远离 0)-> 饱和到 int8(ReLU 层饱和到 [0,127]).
 * 不依赖任何硬件寄存器,可在电脑上用 gcc 编译做单元测试(见 sim/test_swnet.c). */
#include <stdint.h>
#include "swnet.h"

static inline int8_t rq(int32_t acc, uint32_t shift, uint32_t relu)
{
    int32_t mag = acc < 0 ? -acc : acc;
    if (shift) mag = (mag + (1 << (shift - 1u))) >> shift;
    int32_t v = acc < 0 ? -mag : mag;
    if (v > 127) v = 127;
    if (v < (relu ? 0 : -128)) v = relu ? 0 : -128;
    return (int8_t)v;
}

void sw_conv_layer(const sw_layer_t *L, const int8_t *in, int8_t *out, const int8_t *wt, const int32_t *bias)
{
    const int32_t H = (int32_t)L->h, W = (int32_t)L->w, K = (int32_t)L->k, S = (int32_t)L->s, P = (int32_t)L->p;
    const uint32_t CB = L->cin >> 3, OH = L->oh, OW = L->ow, COUT = L->cout, KK = L->k * L->k;
    const uint32_t in_row = CB * (uint32_t)W * 8u;            /* 一行输入字节数 */
    /* r0 != 0:只存前 r0 个输出通道(其余通道权重 / 偏置为 0,输出恒 0),与 TPU 写回的紧凑布局一致 */
    const uint32_t CST = (L->r0 && L->r0 < COUT) ? L->r0 : COUT;
    const uint32_t out_row = (CST >> 3) * OW * 8u;
    for (uint32_t oy = 0; oy < OH; oy++) {
        for (uint32_t ox = 0; ox < OW; ox++) {
            const int32_t iy0 = (int32_t)oy * S - P, ix0 = (int32_t)ox * S - P;
            for (uint32_t co = 0; co < CST; co++) {
                int32_t acc = bias[co];
                const int8_t *wc = wt + co * CB * KK * 8u;
                for (uint32_t cb = 0; cb < CB; cb++) {
                    for (int32_t ky = 0; ky < K; ky++) {
                        const int32_t iy = iy0 + ky;
                        if (iy < 0 || iy >= H) continue;
                        const int8_t *row = in + (uint32_t)iy * in_row + cb * (uint32_t)W * 8u;
                        for (int32_t kx = 0; kx < K; kx++) {
                            const int32_t ix = ix0 + kx;
                            if (ix < 0 || ix >= W) continue;
                            const int8_t *a = row + (uint32_t)ix * 8u;
                            const int8_t *w = wc + (cb * KK + (uint32_t)(ky * K + kx)) * 8u;
                            acc += a[0] * w[0] + a[1] * w[1] + a[2] * w[2] + a[3] * w[3]
                                 + a[4] * w[4] + a[5] * w[5] + a[6] * w[6] + a[7] * w[7];
                        }
                    }
                }
                out[oy * out_row + (co >> 3) * OW * 8u + ox * 8u + (co & 7u)] = rq(acc, L->shift, L->relu);
            }
        }
    }
}

const int8_t *sw_run_net(const sw_layer_t *layers, uint32_t nl, const uint8_t *pack_base, const int32_t *bias_all,
                         const int8_t *input, int8_t *buf0, int8_t *buf1, int8_t *head)
{
    const int8_t *x = input;
    for (uint32_t i = 0; i < nl; i++) {
        const sw_layer_t *L = &layers[i];
        int8_t *y = (i == nl - 1u) ? head : ((i & 1u) ? buf1 : buf0);
        sw_conv_layer(L, x, y, (const int8_t *)(pack_base + L->wt_off), bias_all + L->bias_idx);
        x = y;
    }
    return x;
}
