/* 启动程序的串口装载部分(运行在 TCM,不依赖 DDR 里的任何东西) */
#include <stdint.h>
#define R32(a) (*(volatile uint32_t *)(a))
#define W32(a, v) (*(volatile uint32_t *)(a) = (v))
#define UART 0x10001000u
#define CYC  0x10000008u
#define CPU_HZ 137500000u
#ifdef SIM
#define BOOT_WAIT (CPU_HZ / 10000u)
#else
#define BOOT_WAIT CPU_HZ
#endif
static void pc(char c) { while (!(R32(UART + 8) & 1u)) { } W32(UART, (uint8_t)c); }
static void ps(const char *s) { while (*s) pc(*s++); }
static int gc(uint32_t cycles)
{
    uint32_t t0 = R32(CYC);
    for (;;) {
        uint32_t st = R32(UART + 8);
        if (st & 0x30u) W32(UART + 12, 3u);
        if (st & 4u) return (int)(R32(UART + 4) & 0xffu);
        if (R32(CYC) - t0 > cycles) return -1;
    }
}
int boot_main(void)
{
    static const char mg[4] = {'Y', 'F', 'W', '1'};
    ps("BOOT\n");
    int m = 0;
    uint32_t t0 = R32(CYC);
    while (m < 4) {
        int c = gc(BOOT_WAIT / 20u);
        if (c < 0) { if (R32(CYC) - t0 > BOOT_WAIT) { ps("BOOT_BUILTIN\n"); return 0; } continue; }
        m = (c == mg[m]) ? m + 1 : (c == 'Y' ? 1 : 0);
    }
    uint32_t len = 0;
    for (int i = 0; i < 4; i++) { int c = gc(CPU_HZ); if (c < 0) goto bad; len |= (uint32_t)c << (8 * i); }
    if (len == 0 || len > 0x800000u) goto bad;
    volatile uint8_t *d = (volatile uint8_t *)0x40000000u;
    uint32_t crc = 0xffffffffu;
    for (uint32_t i = 0; i < len; i++) {
        int c = gc(CPU_HZ);
        if (c < 0) goto bad;
        d[i] = (uint8_t)c;
        crc ^= (uint8_t)c;
        for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ ((crc & 1u) ? 0xedb88320u : 0u);
    }
    uint32_t want = 0;
    for (int i = 0; i < 4; i++) { int c = gc(CPU_HZ); if (c < 0) goto bad; want |= (uint32_t)c << (8 * i); }
    if (~crc != want) goto bad;
    ps("BOOT_UART_OK\n");
    return 1;
bad:
    ps("BOOT_UART_BAD -> builtin\n");
    return 0;
}

/* 解压随位流固化的程序(格式见 build.sh 里的 lz_pack):
 *   u32 原长度;之后是若干段:标记 t<128 → 后面 t+1 个原样字节;t>=128 → 复制 (t&127)+3 个字节,来源为已输出位置往回 u16 偏移 */
void unpack(const uint8_t *s, uint8_t *d)
{
    uint32_t n = (uint32_t)s[0] | ((uint32_t)s[1] << 8) | ((uint32_t)s[2] << 16) | ((uint32_t)s[3] << 24);
    uint8_t *e = d + n;
    s += 4;
    while (d < e) {
        uint32_t t = *s++;
        if (t < 128u) {
            for (t++; t; t--) *d++ = *s++;
        } else {
            uint32_t len = (t & 127u) + 3u, off = (uint32_t)s[0] | ((uint32_t)s[1] << 8);
            const uint8_t *p = d - off;
            s += 2;
            for (; len; len--) *d++ = *p++;
        }
    }
}
