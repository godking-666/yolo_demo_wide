/* 电脑上单元测试 sw/swnet.c:gcc -O2 -I../sw test_swnet.c ../sw/swnet.c -o test_swnet && ./test_swnet model.bin input.bin head.bin */
/* 电脑上测试 swnet.c:读模型包 + TPU 格式输入,输出检测头字节 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "swnet.h"
int main(int argc, char **argv)
{
    if (argc < 4) { fprintf(stderr, "usage: %s model.bin input.bin head_out.bin\n", argv[0]); return 1; }
    FILE *f = fopen(argv[1], "rb"); fseek(f, 0, SEEK_END); long n = ftell(f); fseek(f, 0, SEEK_SET);
    uint8_t *pk = aligned_alloc(64, (n + 63) & ~63L); fread(pk, 1, n, f); fclose(f);
    uint32_t *h = (uint32_t *)pk;
    uint32_t nl = h[2], ncls = h[3], na = h[4], boff = h[10];
    const sw_layer_t *L = (const sw_layer_t *)(pk + 48 + 8 * na + 16 * ncls);
    static int8_t in[96 * 96 * 8], b0[1 << 18], b1[1 << 18], hd[1 << 16];
    f = fopen(argv[2], "rb"); fread(in, 1, sizeof in, f); fclose(f);
    sw_run_net(L, nl, pk, (const int32_t *)(pk + boff), in, b0, b1, hd);
    uint32_t hb = 144 * L[nl - 1].cout;
    f = fopen(argv[3], "wb"); fwrite(hd, 1, hb, f); fclose(f);
    printf("layers %u head %u bytes\n", nl, hb);
    return 0;
}
