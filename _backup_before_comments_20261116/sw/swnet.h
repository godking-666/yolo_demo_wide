#ifndef SWNET_H
#define SWNET_H
#include <stdint.h>
/* 与模型包里的层描述(16 个 u32)同布局 */
typedef struct {
    uint32_t h, w, cin, cout, k, s, p, relu, shift, wt_off, wt_bytes, bias_idx, oh, ow, r0, r1;
} sw_layer_t;
void sw_conv_layer(const sw_layer_t *L, const int8_t *in, int8_t *out, const int8_t *wt, const int32_t *bias);
const int8_t *sw_run_net(const sw_layer_t *layers, uint32_t nl, const uint8_t *pack_base, const int32_t *bias_all,
                         const int8_t *input, int8_t *buf0, int8_t *buf1, int8_t *head);
#endif
