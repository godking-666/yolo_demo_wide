/* ============================================================================
 * AI 演示固件:OV5640 -> 预处理(整个 1280x720 画面 -> 256x144, TPU 格式) -> TPU 跑裁剪版 Tiny-YOLO -> CPU 解码
 * 全屏版:识别覆盖整个画面;模型包仍是 128x128 导出的(全卷积),加载时把各层尺寸换算到 256x144,检测网格 32x18
 *             -> HDMI 叠加框/文字 + LED + 串口 / 网口日志
 * 运行在乱序双发核上(CPU 137.5 MHz / 外设 93.75 MHz,DDR 0x4000_0000 起,I$/D$ 缓存)。
 *
 * 启动:打印 MODEL? 等待电脑经串口下发模型包(tools/demo_host.py);若 DDR 里已有有效包
 *       (仿真预置 / 软复位后)且超时未收到,就直接用。可选第二个包(按 KEY1 切换)。
 * 按键采图:按 KEY3 把当前帧的 256x144 输入图经串口发给电脑(KEY_CAP + YIMG),HDMI 显示 SENT #n;
 * 框标签(v4 位流):每个框上方显示 类别名 + 置信度(框色底黑字),随 KEY2 文字开关一起隐藏;
 * CoreMark:串口 'C'(demo_host 输入 c)在同一位流、同一固件里跑 CoreMark(PERFORMANCE_RUN,CPU 137.5 MHz),
 *   期间停相机流、HDMI 显示提示,跑完自动重启相机回到识别;
 * 原图回传:串口 'R' 把当前帧完整的 1280x720 RGB565 相机原图发给电脑(BLOB raw_rgb565_1280x720,921600 下约 20 s);
 *       全屏版不再画中央裁剪框(crop_now 恒为 0)。
 * 自检:若 SELFTEST_TAG 处有 'TEST' 标记,先用 SELFTEST_IMG 跑一遍并核对检测头输出 CRC。
 * 缓存一致性:CPU 写完模型包后 FENCE.I(写回脏行);读 TPU 输出前把对应 cache 组挤掉。
 * 通信:固件只读写 UART 寄存器;网口会话建立后,uart_mmio 自动把这些字节转到千兆网口(YNET 协议),
 *       固件不用改。下文所说的「串口」对两种链路都适用。
 * ========================================================================== */
#include <stdint.h>
#include "hw.h"
#include "swnet.h"

/* ------------------------------------------------------------------ 基础 */
#ifdef SIM
#ifndef SIM_FRAMES
#define SIM_FRAMES 1u
#endif
#define TICK_MS (CPU_HZ / 1000000u)       /* 仿真:把"毫秒"缩成微秒,超时不拖慢仿真 */
#else
#define TICK_MS (CPU_HZ / 1000u)
#endif
static inline uint32_t cyc32(void) { return R32(SYS_CYCLE); }
static uint64_t ticks(void)
{
    uint32_t hi, lo;
    do { hi = R32(SYS_CYCLE_HI); lo = R32(SYS_CYCLE); } while (hi != R32(SYS_CYCLE_HI));
    return ((uint64_t)hi << 32) | lo;
}
/* 串口发送:4 KiB 软件环形缓冲 + 非阻塞 tx_pump().所有忙等循环里都调 tx_pump(),
 * 每帧约 100 字节的日志在等预处理 / TPU 时后台发完,不再占用 8~9 ms 的帧时间(v2)。 */
#define TXQ 4096u
static uint8_t txq[TXQ];
static volatile uint32_t txh, txt;
static void tx_pump(void)
{
    while (txt != txh && (R32(UART_ST) & 1u)) { W32(UART_TX, txq[txt]); txt = (txt + 1u) & (TXQ - 1u); }
}
static void tx_flush(void) { while (txt != txh) tx_pump(); while (!(R32(UART_ST) & 1u)) { } }
static void putc_(char c)
{
    uint32_t n = (txh + 1u) & (TXQ - 1u);
    while (n == txt) tx_pump();
    txq[txh] = (uint8_t)c; txh = n;
    tx_pump();
}
static void puts_(const char *s) { while (*s) putc_(*s++); }
static void putu(uint32_t v)
{
    char b[11]; int i = 10; b[i] = 0;
    do { b[--i] = (char)('0' + v % 10u); v /= 10u; } while (v);
    puts_(b + i);
}
static void puti(int32_t v) { if (v < 0) { putc_('-'); putu((uint32_t)(-v)); } else putu((uint32_t)v); }
static void puth(uint32_t v)
{
    for (int i = 28; i >= 0; i -= 4) putc_("0123456789abcdef"[(v >> i) & 15u]);
}
static void kv(const char *k, uint32_t v) { puts_(k); putu(v); }
static int getc_to(uint32_t ms)
{
    uint64_t end = ticks() + (uint64_t)ms * TICK_MS;
    for (;;) {
        tx_pump();
        uint32_t st = R32(UART_ST);
        if (st & 0x30u) W32(UART_CTL, 3u);           /* 清帧错/溢出标志 */
        if (st & 4u) return (int)(R32(UART_RX) & 0xffu);
        if (ticks() > end) return -1;
    }
}
static void halt(uint32_t code)
{
    tx_flush();
    W32(SYS_TEST, code);
    for (;;) { }
}
static void fail(const char *why)
{
    puts_("\nFAIL "); puts_(why); puts_("\n");
    halt(3u);
}

/* CRC32(与 zlib 相同) */
static uint32_t crc_tab[256];
static void crc_init(void)
{
    for (uint32_t i = 0; i < 256u; i++) {
        uint32_t c = i;
        for (int k = 0; k < 8; k++) c = (c >> 1) ^ ((c & 1u) ? 0xedb88320u : 0u);
        crc_tab[i] = c;
    }
}
static uint32_t crc_upd(uint32_t c, uint8_t b) { return (c >> 8) ^ crc_tab[(c ^ b) & 255u]; }
static uint32_t crc_buf(const volatile uint8_t *p, uint32_t n)
{
    uint32_t c = 0xffffffffu;
    while (n--) c = crc_upd(c, *p++);
    return ~c;
}

static void flush_dcache(void) { __asm__ volatile ("fence.i" ::: "memory"); }

/* 让 [a, a+n) 所在的 D$ 组全部换成别的行:2 路组相联,16 KiB;
 * 访问 a+16K 和 a+32K(同组不同 tag),原来缓存的旧数据就被挤出(TPU 写的新数据下次读才可见)。 */
static void evict(uint32_t a, uint32_t n)
{
    volatile uint32_t sink = 0;
    for (uint32_t p = a & ~63u; p < a + n; p += 64u) {
        sink += R32(p + 0x4000u);
        sink += R32(p + 0x8000u);
    }
    (void)sink;
}

/* ------------------------------------------------------------------ 模型包 */
typedef struct {
    uint32_t h, w, cin, cout, k, s, p, relu, shift, wt_off, wt_bytes, bias_idx, oh, ow, r0, r1;
} layer_t;
typedef struct {
    uint32_t base, nl, ncls, na, grid, img, total, bias_off, lut_off;
    uint32_t gw, gh;             /* 全屏检测网格 32x18 */
    uint32_t wbase;              /* 补零后的权重区(TPU DMA / 软件基准都从这里读) */
    layer_t Lf[16];              /* 换算到 256x144 输入、通道补零到 TPU 的 P 之后的各层描述 */
    int32_t head_f, obj_q;
    const int32_t *anchors;      /* na*2,网格单位 Q8 */
    const char *names;           /* ncls*16 */
    const layer_t *L;
    const int32_t *bias;
    const int32_t *sig16, *exp16;
} pack_t;
static pack_t packs[2];
static int npacks, cur_pack;

/* 通道补零:TPU 要求每层 cout 是 P(输出通道并行度)的整数倍.P=32 位流上,第 0 层的 16 个输出通道、
 * 交通标志检测头的 48 个通道都要补到 32 的倍数;下一层的输入通道随之补齐.补进去的权重和偏置全为 0,
 * 这些通道输出恒为 0,对后续层没有任何贡献 -> 检测结果与不补零逐位相同,模型不用重训.
 * 补零后的权重 / 偏置写在模型包所在 4 MiB 槽的后半(base + PAD_OFF),原包不动. */
#define PAD_OFF 0x200000u
static int pack_pad(pack_t *pk)
{
    uint32_t P = R32(TPU + T_PARAM) >> 16;
    if (P == 0u || P > 64u || pk->total > PAD_OFF) return 0;
    const int32_t *bsrc = (const int32_t *)(pk->base + pk->bias_off);
    uint32_t dst = pk->base + PAD_OFF, nb = 0, prev_cs = 0;
    pk->wbase = dst;
    /* 偏置(int32)放在补零区最前面,按补零后的通道数计,后面接各层权重(32 字节对齐) */
    uint32_t nbias = 0;
    for (uint32_t i = 0; i < pk->nl; i++) nbias += (pk->Lf[i].cout + P - 1u) / P * P;
    int32_t *bdst = (int32_t *)dst;
    dst += (nbias * 4u + 31u) & ~31u;
    for (uint32_t i = 0; i < pk->nl; i++) {
        layer_t *L = &pk->Lf[i];
        uint32_t ci = L->cin, co = L->cout, nk = L->k * L->k;
        /* cp:TPU 引擎算的通道数(P 的倍数,多出的 lane 权重 / 偏置为 0,输出恒 0)
         * cs:DDR 里实际存的通道数(8 的倍数).写回时行跨度按 cs 设:每像素第 h 个 8 通道块写在
         *     行起点 + h*W*8,h >= cs/8 的全 0 块正好落到下一行块 0.. 的位置,随后被下一行真实数据覆盖,
         *     DDR 里留下紧凑的 cs 通道布局,下一层按 cin = cs 读,不用再算那一半 0 通道.
         *     最后一行的全 0 块会多写 (cp-cs)*W 字节,须在 512 KiB 激活缓冲之内;检测头仍按 cp 存(解码 / CRC 布局不变). */
        uint32_t cp = (co + P - 1u) / P * P, cs = (co + 7u) & ~7u, cip = (i == 0u) ? ci : prev_cs;
        if (i == pk->nl - 1u || L->oh * L->ow * cs + (cp - cs) * L->ow > 0x80000u) cs = cp;
        if (cip < ci || (ci & 7u) || cip > 128u) return 0;
        uint32_t cbo = ci / 8u, cbp = cip / 8u;
        const volatile uint32_t *ws = (const volatile uint32_t *)(pk->base + L->wt_off);
        volatile uint32_t *wd = (volatile uint32_t *)dst;
        for (uint32_t o = 0; o < cp; o++)
            for (uint32_t cb = 0; cb < cbp; cb++)
                for (uint32_t kk = 0; kk < nk; kk++) {
                    uint32_t j = ((o * cbp + cb) * nk + kk) * 2u;
                    if (o < co && cb < cbo) {
                        uint32_t s = ((o * cbo + cb) * nk + kk) * 2u;
                        wd[j] = ws[s]; wd[j + 1u] = ws[s + 1u];
                    } else { wd[j] = 0u; wd[j + 1u] = 0u; }
                }
        for (uint32_t o = 0; o < cp; o++) bdst[nb + o] = (o < co) ? bsrc[L->bias_idx + o] : 0;
        L->wt_off = dst - pk->wbase;
        L->wt_bytes = cp * cbp * nk * 8u;
        L->bias_idx = nb;
        L->cin = cip; L->cout = cp; L->r0 = cs;
        nb += cp; prev_cs = cs;
        dst += (L->wt_bytes + 31u) & ~31u;
        if (dst > pk->base + 0x400000u) return 0;
    }
    pk->bias = bdst;
    flush_dcache();                                  /* CPU 写的补零权重写回 DDR,TPU DMA 才看得到 */
    return 1;
}

static int pack_parse(uint32_t base, pack_t *pk)
{
    const volatile uint32_t *h = (const volatile uint32_t *)base;
    if (h[0] != 0x55505459u || h[1] != 1u) return 0;              /* "YTPU" v1 */
    pk->base = base; pk->nl = h[2]; pk->ncls = h[3]; pk->na = h[4]; pk->grid = h[5]; pk->img = h[6];
    pk->head_f = (int32_t)h[7]; pk->obj_q = (int32_t)h[8]; pk->total = h[9];
    pk->bias_off = h[10]; pk->lut_off = h[11];
    if (pk->nl == 0 || pk->nl > 16 || pk->ncls == 0 || pk->ncls > 16 || pk->na != 3 ||
        pk->img != PACK_IMG || pk->grid * 8u != pk->img || pk->total > 0x400000u) return 0;
    pk->anchors = (const int32_t *)(base + 48u);
    pk->names = (const char *)(base + 48u + 8u * pk->na);
    {   /* 全卷积:按 256x144 输入逐层重算 h/w/oh/ow,其余字段照抄 */
        const volatile uint32_t *src = (const volatile uint32_t *)(base + 48u + 8u * pk->na + 16u * pk->ncls);
        uint32_t h = IMG_H, w = IMG_W;
        for (uint32_t i = 0; i < pk->nl; i++) {
            uint32_t *d = (uint32_t *)&pk->Lf[i];
            for (int k = 0; k < 16; k++) d[k] = src[16u * i + (uint32_t)k];
            layer_t *L = &pk->Lf[i];
            if (L->cin > 128u || L->s == 0u) return 0;                /* TPU 加宽配置 NCBMAX = 16:cin <= 128 */
            L->h = h; L->w = w;
            L->oh = (h + 2u * L->p - L->k) / L->s + 1u;
            L->ow = (w + 2u * L->p - L->k) / L->s + 1u;
            h = L->oh; w = L->ow;
        }
        pk->gw = w; pk->gh = h;
        if (pk->gw * 8u != IMG_W || pk->gh * 8u != IMG_H) return 0;
        pk->L = pk->Lf;
    }
    pk->sig16 = (const int32_t *)(base + pk->lut_off);
    pk->exp16 = pk->sig16 + 256;
    return pack_pad(pk);
}

/* 串口收一个包:"YPK1" + 长度(LE) + 数据 + CRC32(LE) */
static int recv_pack(uint32_t base, uint32_t first_ms)
{
    static const char magic[4] = {'Y', 'P', 'K', '1'};
    int m = 0;
    uint64_t end = ticks() + (uint64_t)first_ms * TICK_MS;
    while (m < 4) {
        int c = getc_to(50);
        if (c < 0) { if (ticks() > end) return 0; continue; }
        m = (c == magic[m]) ? m + 1 : (c == 'Y' ? 1 : 0);
    }
    uint32_t len = 0;
    for (int i = 0; i < 4; i++) { int c = getc_to(2000); if (c < 0) return -1; len |= (uint32_t)c << (8 * i); }
    if (len == 0 || len > 0x3f0000u) return -1;
    volatile uint8_t *dst = (volatile uint8_t *)base;
    uint32_t crc = 0xffffffffu;
    for (uint32_t i = 0; i < len; i++) {
        int c = getc_to(2000);
        if (c < 0) return -1;
        dst[i] = (uint8_t)c;
        crc = crc_upd(crc, (uint8_t)c);
        if ((i & 4095u) == 4095u) putc_('.');
    }
    uint32_t want = 0;
    for (int i = 0; i < 4; i++) { int c = getc_to(2000); if (c < 0) return -1; want |= (uint32_t)c << (8 * i); }
    if (~crc != want) return -2;
    return (int)len;
}

static void txt_clear(void);
static int txt_put(int l, int x, const char *s);
static void txt_flush(void);
static void load_packs(void)
{
    static const uint32_t slot[2] = {PACK_A, PACK_B};
    for (int s = 0; s < 2; s++) {
        for (;;) {
            puts_("MODEL? slot="); putc_((char)('A' + s)); puts_("\n");
            int r = recv_pack(slot[s], s == 0 ? 3000u : 2000u);
            if (r > 0) {
                puts_("\nMODEL_OK slot="); putc_((char)('A' + s)); kv(" bytes=", (uint32_t)r); puts_("\n");
            } else if (r < 0) {
                puts_("\nMODEL_BAD slot="); putc_((char)('A' + s)); puts_(r == -2 ? " crc\n" : " timeout\n");
            }
            flush_dcache();
            if (pack_parse(slot[s], &packs[npacks])) { npacks++; break; }
            if (s != 0) break;
            /* 包 A 必须有:一直等电脑下发(DDR 里没有可用的旧包) */
            txt_clear(); txt_put(0, 0, "RISC-V OoO + TPU  Tiny-YOLO 256x144 (full frame)");
            txt_put(1, 0, "waiting for model over UART ...  (run tools/yolo_demo/demo_host.py)"); txt_flush();
        }
        if (npacks <= s) break;
    }
    for (int i = 0; i < npacks; i++) {
        pack_t *pk = &packs[i];
        puts_("PACK "); putu((uint32_t)i); kv(" layers=", pk->nl); kv(" classes=", pk->ncls);
        puts_(" ["); for (uint32_t c = 0; c < pk->ncls; c++) { if (c) putc_(','); puts_(pk->names + 16u * c); }
        puts_("]"); kv(" headF=", (uint32_t)pk->head_f); puts_(" objq="); puti(pk->obj_q); puts_("\n");
    }
}

/* ------------------------------------------------------------------ TPU 调度 */
static uint32_t tpu_cyc[16];                 /* T_CYC:各层引擎周期数,按外设时钟 PERIPH_HZ 计 */
static uint32_t tpu_total_cpu_ticks;          /* run_net 实际耗时:按 CPU 时钟 CPU_HZ 计 */
static void tpu_w(uint32_t off, uint32_t v) { W32(TPU + off, v); }
static uint32_t tpu_r(uint32_t off) { return R32(TPU + off); }

static void run_net(const pack_t *pk, uint32_t in_cpu)
{
    uint64_t t0 = ticks();
    for (uint32_t i = 0; i < pk->nl; i++) {
        const layer_t *L = &pk->L[i];
        uint32_t in = (i == 0) ? in_cpu : ((i & 1u) ? ACT_0 : ACT_1);
        uint32_t out = (i == pk->nl - 1u) ? HEAD_OUT : ((i & 1u) ? ACT_1 : ACT_0);
        tpu_w(T_CTRL, 4u);
        tpu_w(T_CFG_HW, (L->h << 16) | L->w);
        tpu_w(T_CFG_CC, (L->cin << 16) | L->cout);
        tpu_w(T_CFG_MD, L->s | (L->p << 2) | ((L->k == 1u) << 3) | (L->relu << 4) | (L->shift << 8));
        for (uint32_t co = 0; co < L->cout; co++) {
            tpu_w(T_BADDR, co);
            tpu_w(T_BDATA, (uint32_t)pk->bias[L->bias_idx + co]);
        }
        tpu_w(T_DMA_AB, TO_DMA(in));
        tpu_w(T_DMA_AL, L->h * L->w * L->cin);
        tpu_w(T_DMA_OB, TO_DMA(out));
        tpu_w(T_DMA_OL, L->oh * L->ow * L->cout);
        tpu_w(T_OUT_SEG, L->ow * 8u);
        tpu_w(T_OUT_ROWJ, L->ow * L->r0);                /* 按实际存储通道数(见 pack_pad) */
        tpu_w(T_OUT_ROWS, L->oh);
        tpu_w(T_DMA_CFG, 3u);                          /* 开 DMA + 按通道块拆分写回 */
        tpu_w(T_WT_AB, TO_DMA(pk->wbase + L->wt_off));
        tpu_w(T_WT_CFG, 1u);
        tpu_w(T_CTRL, 1u);
        uint32_t st, n = 0;
        do { st = tpu_r(T_STATUS); n++; tx_pump(); } while (!(st & 6u) && n < 20000000u);
        if (!(st & 2u) || (st & 4u)) {
            puts_("TPU_ERR layer="); putu(i); puts_(" st="); puth(st); puts_(" err="); putu(tpu_r(T_ERR)); puts_("\n");
            fail("TPU");
        }
        tpu_cyc[i] = tpu_r(T_CYC);
    }
    tpu_total_cpu_ticks = (uint32_t)(ticks() - t0);
    evict(HEAD_OUT, pk->gh * pk->gw * pk->L[pk->nl - 1u].cout);
}

#define NBOX 8          /* 全屏版:最多同时检测 / 跟踪 / 显示 8 个目标(HDMI 位流 8 个框寄存器) */
/* ------------------------------------------------------------------ 解码(定点,无浮点) */
typedef struct { int32_t score; int32_t cls; int32_t x0, y0, x1, y1; } det_t;   /* 坐标:输入(256x144)像素空间 Q4 */
static det_t dets[NBOX];
static int ndet;

static inline int32_t hq(const pack_t *pk, uint32_t c, uint32_t y, uint32_t x)
{
    uint32_t cout = pk->L[pk->nl - 1u].cout;
    const volatile int8_t *h = (const volatile int8_t *)HEAD_OUT;
    uint32_t g = pk->gw;                         /* 布局 [行][通道块][列][8] */
    return h[y * (g * cout) + (c >> 3) * (g * 8u) + x * 8u + (c & 7u)];
}
static int32_t iou_q8(const det_t *a, const det_t *b)
{
    int32_t ix = (a->x1 < b->x1 ? a->x1 : b->x1) - (a->x0 > b->x0 ? a->x0 : b->x0);
    int32_t iy = (a->y1 < b->y1 ? a->y1 : b->y1) - (a->y0 > b->y0 ? a->y0 : b->y0);
    if (ix <= 0 || iy <= 0) return 0;
    int32_t inter = ix * iy;
    int32_t ua = (a->x1 - a->x0) * (a->y1 - a->y0) + (b->x1 - b->x0) * (b->y1 - b->y0) - inter;
    return ua > 0 ? (int32_t)(((int64_t)inter << 8) / ua) : 0;
}
static void decode(const pack_t *pk)
{
    det_t cand[64];                     /* 全屏版:同一目标在 3 个 anchor、相邻格上会出多个候选,16/24 个会把低分目标挤掉 */
    int nc = 0;
    uint32_t nf = 5u + pk->ncls;
    for (uint32_t a = 0; a < pk->na; a++) {
        uint32_t b = a * nf;
        for (uint32_t gy = 0; gy < pk->gh; gy++)
            for (uint32_t gx = 0; gx < pk->gw; gx++) {
                int32_t o = hq(pk, b + 4u, gy, gx);
                if (o <= pk->obj_q) continue;
                det_t d;
                d.score = pk->sig16[o + 128];
                int32_t best = -1000; d.cls = 0;
                for (uint32_t k = 0; k < pk->ncls; k++) {
                    int32_t v = hq(pk, b + 5u + k, gy, gx);
                    if (v > best) { best = v; d.cls = (int32_t)k; }
                }
                /* 中心(Q16 像素)= (g + sigmoid(t)) * img/grid(= 8) */
                int32_t cx = (int32_t)(((gx << 16) + (uint32_t)pk->sig16[hq(pk, b + 0u, gy, gx) + 128]) * 8u);
                int32_t cy = (int32_t)(((gy << 16) + (uint32_t)pk->sig16[hq(pk, b + 1u, gy, gx) + 128]) * 8u);
                int64_t bw = ((int64_t)pk->anchors[2u * a] * pk->exp16[hq(pk, b + 2u, gy, gx) + 128]) >> 8;   /* 网格 Q16 */
                int64_t bh = ((int64_t)pk->anchors[2u * a + 1u] * pk->exp16[hq(pk, b + 3u, gy, gx) + 128]) >> 8;
                int32_t hw = (int32_t)((bw * 8) >> 1), hh = (int32_t)((bh * 8) >> 1);                   /* Q16 像素半宽 */
                d.x0 = (cx - hw) >> 12; d.x1 = (cx + hw) >> 12;                                          /* Q4 像素 */
                d.y0 = (cy - hh) >> 12; d.y1 = (cy + hh) >> 12;
                if (nc < 64) cand[nc++] = d;
                else {                                   /* 替换最低分 */
                    int mi = 0;
                    for (int i = 1; i < 64; i++) if (cand[i].score < cand[mi].score) mi = i;
                    if (d.score > cand[mi].score) cand[mi] = d;
                }
            }
    }
    /* 按分数排序 + 同类 NMS(IoU>0.45) */
    for (int i = 1; i < nc; i++)
        for (int j = i; j > 0 && cand[j].score > cand[j - 1].score; j--) { det_t t = cand[j]; cand[j] = cand[j - 1]; cand[j - 1] = t; }
    ndet = 0;
    for (int i = 0; i < nc && ndet < NBOX; i++) {
        int keep = 1;
        for (int j = 0; j < ndet; j++)
            if (dets[j].cls == cand[i].cls && iou_q8(&dets[j], &cand[i]) > 115) { keep = 0; break; }
        if (keep) dets[ndet++] = cand[i];
    }
}

/* ------------------------------------------------------------------ HDMI 叠加 */
static const uint32_t colors[8] = {0xff3030, 0x30ff30, 0x3080ff, 0xffff30, 0xff30ff, 0x30ffff, 0xff9020, 0xffffff};
static char line[2][80];
static void txt_clear(void) { for (int l = 0; l < 2; l++) for (int i = 0; i < 80; i++) line[l][i] = ' '; }
static int txt_put(int l, int x, const char *s) { while (*s && x < 79) line[l][x++] = *s++; return x; }
static int txt_num(int l, int x, uint32_t v, int frac)       /* frac 位小数(v 已按 10^frac 放大) */
{
    char b[12]; int i = 11; b[i] = 0; int d = 0;
    do { b[--i] = (char)('0' + v % 10u); v /= 10u; d++; if (d == frac) b[--i] = '.'; } while (v || d <= frac);
    return txt_put(l, x, b + i);
}
static void txt_flush(void)
{
    for (int l = 0; l < 2; l++)
        for (int i = 0; i < 80; i += 4)
            W32(HDM_TXT + (uint32_t)(l * 80 + i),
                (uint32_t)(uint8_t)line[l][i] | ((uint32_t)(uint8_t)line[l][i + 1] << 8) |
                ((uint32_t)(uint8_t)line[l][i + 2] << 16) | ((uint32_t)(uint8_t)line[l][i + 3] << 24));
}
/* ---------------- 帧间平滑:最多 NBOX(8)条轨迹,同类且 IoU >= 0.3 的检测接到同一条轨迹上;
 * 最近 3 帧里出现 >= 2 帧才显示(偶尔闪一下的误检被滤掉,出现 / 消失各晚约 1 帧 = 30 ms) */
typedef struct { int32_t valid, cls, score, hist, x0, y0, x1, y1; } track_t;
static track_t trk[NBOX];
static int smooth_on = 1;
static int popc3(int32_t h) { return (h & 1) + ((h >> 1) & 1) + ((h >> 2) & 1); }
static int trk_shown(const track_t *t) { return t->valid && (!smooth_on ? (t->hist & 1) : popc3(t->hist) >= 2); }
static void track_update(void)
{
    int used[NBOX] = {0}, matched[NBOX] = {0};
    for (int i = 0; i < NBOX; i++) if (trk[i].valid) trk[i].hist = (trk[i].hist << 1) & 7;
    for (int d = 0; d < ndet; d++) {                     /* dets 已按分数从高到低 */
        int best = -1; int32_t bu = 77;                  /* IoU 门限 0.3(Q8) */
        for (int i = 0; i < NBOX; i++) {
            if (!trk[i].valid || used[i] || trk[i].cls != dets[d].cls) continue;
            det_t tb; tb.x0 = trk[i].x0; tb.y0 = trk[i].y0; tb.x1 = trk[i].x1; tb.y1 = trk[i].y1;
            int32_t u = iou_q8(&tb, &dets[d]);
            if (u >= bu) { bu = u; best = i; }
        }
        if (best < 0) {                                  /* 新轨迹:空位,或替换历史最短的 */
            for (int i = 0; i < NBOX && best < 0; i++) if (!trk[i].valid) best = i;
            if (best < 0) {
                int w = -1;
                for (int i = 0; i < NBOX; i++) if (!used[i] && (w < 0 || popc3(trk[i].hist) < popc3(trk[w].hist))) w = i;
                if (w < 0 || popc3(trk[w].hist) >= 2) continue;
                best = w;
            }
            trk[best].valid = 1; trk[best].cls = dets[d].cls; trk[best].hist = 0;
            trk[best].x0 = dets[d].x0; trk[best].y0 = dets[d].y0; trk[best].x1 = dets[d].x1; trk[best].y1 = dets[d].y1;
        } else {                                         /* 框做一点平滑,减少抖动:新 3/4 + 旧 1/4 */
            trk[best].x0 = (3 * dets[d].x0 + trk[best].x0) >> 2; trk[best].y0 = (3 * dets[d].y0 + trk[best].y0) >> 2;
            trk[best].x1 = (3 * dets[d].x1 + trk[best].x1) >> 2; trk[best].y1 = (3 * dets[d].y1 + trk[best].y1) >> 2;
        }
        trk[best].hist |= 1; trk[best].score = dets[d].score; used[best] = 1; matched[best] = 1;
    }
    for (int i = 0; i < NBOX; i++) if (trk[i].valid && trk[i].hist == 0) trk[i].valid = 0;
    (void)matched;
}
static void tracks_reset(void) { for (int i = 0; i < NBOX; i++) trk[i].valid = 0; }

/* ---------------- 类别名 -> 框颜色 / 是否告警 */
static int name_is(const char *n, const char *s) { while (*s && *n == *s) { n++; s++; } return *s == 0 && *n == 0; }
static const char *cname(const pack_t *pk, int32_t c) { return pk->names + 16u * (uint32_t)c; }
static uint32_t class_color(const pack_t *pk, int32_t c)
{
    static const struct { const char *n; uint32_t rgb; } tab[] = {
        {"apple", 0xff3030}, {"banana", 0xffe030}, {"orange", 0xff9020}, {"pitaya", 0xff40c0},
        {"stop", 0xff2020}, {"no_entry", 0xff6040}, {"speed_limit", 0xffffff},
        {"turn_left", 0x40a0ff}, {"turn_right", 0x40e0ff}, {"crosswalk", 0x60ff60}};
    for (unsigned i = 0; i < sizeof tab / sizeof tab[0]; i++) if (name_is(cname(pk, c), tab[i].n)) return tab[i].rgb;
    return colors[c & 7];
}
static int class_alert(const pack_t *pk, int32_t c) { return name_is(cname(pk, c), "stop") || name_is(cname(pk, c), "no_entry"); }
static const char *model_label(const pack_t *pk)
{
    for (uint32_t c = 0; c < pk->ncls; c++) {
        if (name_is(cname(pk, c), "apple") || name_is(cname(pk, c), "banana")) return "fruit";
        if (name_is(cname(pk, c), "stop") || name_is(cname(pk, c), "speed_limit")) return "traffic sign";
    }
    return "custom";
}
static void show_boxes(const pack_t *pk)
{
    int k = 0;
    for (int i = 0; i < NBOX; i++) {
        if (trk_shown(&trk[i])) {
            /* 256x144 像素(Q4)-> 屏幕:x = x*5,y = y*5(全屏) */
            int32_t x0 = (trk[i].x0 * 5) >> 4, x1 = (trk[i].x1 * 5) >> 4;
            int32_t y0 = (trk[i].y0 * 5) >> 4, y1 = (trk[i].y1 * 5) >> 4;
            if (x0 < 0) x0 = 0;
            if (x1 > 1279) x1 = 1279;
            if (y0 < 0) y0 = 0;
            if (y1 > 719) y1 = 719;
            W32(HDM_BOX(k) + 0, ((uint32_t)y0 << 16) | (uint32_t)x0);
            W32(HDM_BOX(k) + 4, ((uint32_t)y1 << 16) | (uint32_t)x1);
            W32(HDM_BOX(k) + 8, 0x80000000u | class_color(pk, trk[i].cls));
            /* 框标签(v4 位流):类别名 + 置信度,最多 12 字;旧位流忽略这些写 */
            {
                char lb[12]; int n = 0;
                const char *nm = cname(pk, trk[i].cls);
                while (nm[n] && n < 12) { lb[n] = nm[n]; n++; }
                uint32_t pc = (uint32_t)((trk[i].score * 100) >> 16); if (pc > 99u) pc = 99u;
                int nd = pc >= 10u ? 2 : 1;                       /* " 92%",放不下 % 就只写 " 92",再放不下只写类别名 */
                if (n + 1 + nd <= 12) {
                    lb[n++] = ' ';
                    if (nd == 2) lb[n++] = (char)('0' + pc / 10u);
                    lb[n++] = (char)('0' + pc % 10u);
                    if (n < 12) lb[n++] = '%';
                }
                for (int j = n; j < 12; j++) lb[j] = 0;
                int32_t lw = 16 * n, lx = x0, ly = y0 - 34;
                if (ly < 72) { ly = y0 + 3; if (ly < 72) ly = 72; }  /* 太靠上(会压到顶部两行字):放进框内、文字行下面 */
                if (lx + lw > 1279) lx = 1279 - lw;
                for (int w = 0; w < 3; w++)
                    W32(HDM + 0x1A0u + 12u * (uint32_t)k + 4u * (uint32_t)w,
                        (uint32_t)(uint8_t)lb[4 * w] | ((uint32_t)(uint8_t)lb[4 * w + 1] << 8) |
                        ((uint32_t)(uint8_t)lb[4 * w + 2] << 16) | ((uint32_t)(uint8_t)lb[4 * w + 3] << 24));
                W32(HDM_BOX(k) + 12, ((uint32_t)n << 28) | ((uint32_t)ly << 16) | (uint32_t)lx);
            }
            k++;
        }
    }
    for (; k < NBOX; k++) W32(HDM_BOX(k) + 8, 0u);
}

/* ------------------------------------------------------------------ 相机 / 预处理(沿用已上板验证的握手) */
static uint32_t cur_seq, cur_buf, cur_pp_crc;
static void cam_write(uint32_t off, uint32_t v) { W32(CAM + off, v); }
static uint32_t cam_state(uint32_t buf) { return (R32(CAM + CAM_BUFSTATE) >> (2u * buf)) & 3u; }
static void cam_diag(void)      /* 相机出错时打印状态 / 错误码(2=溢出 3=格式 4=超时 5=中止 8=几何) / 计数 */
{
    puts_("CAM_DIAG st="); puth(R32(CAM + CAM_STATUS));
    puts_(" err="); puth(R32(CAM + CAM_ERROR));
    puts_(" seq="); putu(cur_seq);
    puts_(" bufst="); puth(R32(CAM + CAM_BUFSTATE)); puts_("\n");
}
static void cam_healthy(void)
{
    uint32_t s = R32(CAM + CAM_STATUS);
    if ((s & 1u) == 0u) { cam_diag(); fail("CAMERA_CONFIG_LOST"); }
    if (s & 8u) { cam_diag(); fail("CAMERA_OVERFLOW"); }
    if (s & 16u) { cam_diag(); fail("CAMERA_ERROR"); }
    if (R32(CAM + CAM_ERROR) != 0u) { cam_diag(); fail("CAMERA_ERROR_CODE"); }
}
static void cam_claim(uint32_t buf, uint32_t seq)
{
    cam_write(CAM_SELECT, buf); cam_write(CAM_TOKEN, seq);
    if (cam_state(buf) != 2u) fail("CLAIM_STATE");
    if (R32(CAM + CAM_FRAME_SEQ) != seq) fail("CLAIM_SEQ");
    cam_write(CAM_CTRL, CAM_CMD_CLAIM);
    if (cam_state(buf) != 3u) fail("CLAIM_NOT_ACCEPTED");
}
static void cam_release(uint32_t buf, uint32_t seq)
{
    cam_write(CAM_SELECT, buf); cam_write(CAM_TOKEN, seq);
    if (cam_state(buf) != 3u) fail("RELEASE_STATE");
    cam_write(CAM_CTRL, CAM_CMD_RELEASE);
    if (cam_state(buf) == 3u) fail("RELEASE_NOT_ACCEPTED");
}
#ifndef CAM_HTS_BOOT
#define CAM_HTS_BOOT 1500u                 /* 板上实测(2026-11-09):1500 稳定,1400 出错;原 ROM 值 1892 */
#endif
static void cam_set_hts(uint32_t hts);
static void cam_report(void);
static void stream_open(void)
{
    uint64_t t;
    t = ticks();
    while (!(R32(CAM + CAM_STATUS) & 1u)) {
        if (R32(CAM + CAM_STATUS) & 24u) fail("CAMERA_CONFIG");
        if (ticks() - t > 5ull * CPU_HZ) fail("CAMERA_CONFIG_TIMEOUT");
    }
    if (R32(CAM + CAM_SENSOR) != 0x5640u) fail("SENSOR_ID");
    if (CAM_HTS_BOOT) cam_set_hts(CAM_HTS_BOOT);
    if (R32(CAM + CAM_STATUS) & 0x40u) {            /* 软复位后流可能还开着 */
        cam_write(CAM_CTRL, CAM_CMD_STREAM_STOP);
        t = ticks();
        while ((R32(CAM + CAM_STATUS) & 2u) && ticks() - t < 5ull * CPU_HZ) { }
    }
    for (uint32_t b = 0; b < 2u; b++)
        if (cam_state(b) == 2u) { cam_write(CAM_SELECT, b); uint32_t s = R32(CAM + CAM_FRAME_SEQ); cam_claim(b, s); cam_release(b, s); }
    cam_write(CAM_CTRL, CAM_CMD_STREAM_START);
    t = ticks();
    for (;;) {
        cam_healthy();
        if ((R32(CAM + CAM_STATUS) & 0x60u) == 0x60u) break;
        if (ticks() - t >= 5ull * CPU_HZ) fail("STREAM_START_TIMEOUT");
    }
}
/* 相机出错(格式/溢出/超时)后自动重启流:硬件已停流,先把 READY/CPU 缓冲全部还掉(需在 dual 模式下),
 * 再 CLEAR(清错误、退出 dual)+ STREAM_START。只有配置丢失(传感器掉线)才停机。 */
static uint32_t cam_recov_total, cam_recov_run;
static int cam_bad(void)
{
    uint32_t s = R32(CAM + CAM_STATUS);
    if ((s & 1u) == 0u) { cam_diag(); fail("CAMERA_CONFIG_LOST"); }
    return (s & 24u) || R32(CAM + CAM_ERROR) != 0u;
}
static void cam_recover(void)
{
    cam_diag();
    cam_recov_total++; cam_recov_run++;
    puts_("CAM_RECOVER "); putu(cam_recov_total); puts_("\n");
    if (cam_recov_run > 20u) fail("CAMERA_RECOVER_LOOP");
    uint64_t t = ticks();
    cam_write(CAM_CTRL, CAM_CMD_STREAM_STOP);                 /* 已停则无效果 */
    while ((R32(CAM + CAM_BUFSTATE) & 0x40u) && ticks() - t < CPU_HZ / 4u) { }   /* 等 busy 清零 */
    t = ticks();
    while (R32(CAM + CAM_BUFSTATE) & 0xfu) {                   /* 两个缓冲都回到 FREE(显示占用时多试几次) */
        for (uint32_t b = 0; b < 2u; b++) {
            uint32_t st = cam_state(b);
            if (st == 2u || st == 3u) {
                cam_write(CAM_SELECT, b);
                uint32_t q = R32(CAM + CAM_FRAME_SEQ);
                cam_write(CAM_TOKEN, q);
                if (st == 2u) cam_write(CAM_CTRL, CAM_CMD_CLAIM);
                cam_write(CAM_CTRL, CAM_CMD_RELEASE);
            }
        }
        if (ticks() - t >= CPU_HZ / 4u) { cam_diag(); fail("CAMERA_DRAIN"); }
    }
    cam_write(CAM_CTRL, 4u);                                   /* CLEAR:清错误、退出 dual 模式 */
    cam_write(CAM_CTRL, CAM_CMD_STREAM_START);
    t = ticks();
    while ((R32(CAM + CAM_STATUS) & 0x60u) != 0x60u) {
        if (ticks() - t >= CPU_HZ / 2u) { cam_diag(); fail("CAMERA_RESTART"); }
    }
}
/* ---- 相机帧率调节(2026-11-09):运行期经 SCCB 改 OV5640 的 HTS(行总长),帧率 = 传感器时钟 / (HTS*VTS).
 * 串口 'K' 打印相机时序;'H' + 2 字节(小端)设 HTS.CAM_HTS_BOOT 非 0 时开机即写入. */
static int sccb(uint32_t cmd)
{
    cam_write(CAM_SCCB, 0x80000000u);                     /* CAM_DIAG 切到 SCCB 状态 */
    cam_write(CAM_SCCB, cmd);
    uint64_t t = ticks();
    uint32_t st;
    while ((st = R32(CAM + CAM_DIAG)) & 0x80000000u) {
        tx_pump();
        if (ticks() - t >= CPU_HZ / 20u) return -1;
    }
    return (st & 0x40000000u) ? -1 : (int)(st & 0xffu);
}
static int sccb_wr(uint32_t a, uint32_t v) { return sccb((a << 8) | (v & 0xffu)); }
static int sccb_rd(uint32_t a) { return sccb(0x40000000u | (a << 8)); }
static uint32_t cam_diag_view(uint32_t v)
{
    cam_write(CAM_SCCB, 0x80000000u | v);
    uint64_t t = ticks();
    while (ticks() - t < CPU_HZ / 200u) tx_pump();       /* PCLK 计数 1 ms 窗口:等 5 ms 保证是新值 */
    uint32_t r = R32(CAM + CAM_DIAG);
    cam_write(CAM_SCCB, 0x80000000u);
    return r;
}
static void cam_report(void)
{
    int h1 = sccb_rd(0x380Cu), h0 = sccb_rd(0x380Du), v1 = sccb_rd(0x380Eu), v0 = sccb_rd(0x380Fu);
    uint32_t khz = cam_diag_view(1u), ln = cam_diag_view(2u);
    uint32_t hts = (uint32_t)(h1 << 8 | h0), vts = (uint32_t)(v1 << 8 | v0), lp = ln >> 16;
    puts_("CAM hts="); putu(hts); kv(" vts=", vts); kv(" pclk_khz=", khz);
    kv(" line_pclk=", lp); kv(" href_pclk=", ln & 0xffffu);
    kv(" fps10_est=", (lp && vts) ? (uint32_t)((uint64_t)khz * 10000u / ((uint64_t)lp * vts)) : 0u);
    kv(" recov=", cam_recov_total);
    if (h1 < 0 || h0 < 0 || v1 < 0 || v0 < 0) puts_(" SCCB_ERR");
    puts_("\n");
}
static void cam_set_hts(uint32_t hts)
{
    if (hts < 1280u) hts = 1280u;
    if (hts > 4095u) hts = 4095u;
    int e = sccb_wr(0x380Cu, hts >> 8) | sccb_wr(0x380Du, hts & 0xffu);
    puts_("CAM_HTS set="); putu(hts); puts_(e < 0 ? " SCCB_ERR\n" : "\n");
}

static uint32_t wait_frame(void)
{
    /* 取任意一个 READY 的缓冲(优先较新的帧号),claim 下来;相机出错时自动重启流并返回 2 */
    uint64_t t = ticks();
    for (;;) {
        tx_pump();
        if (cam_bad()) { cam_recover(); return 2u; }
        uint32_t best = 2u, bseq = 0;
        for (uint32_t b = 0; b < 2u; b++)
            if (cam_state(b) == 2u) {
                cam_write(CAM_SELECT, b);
                uint32_t s = R32(CAM + CAM_FRAME_SEQ);
                if (best == 2u || s > bseq) { best = b; bseq = s; }
            }
        if (best != 2u) {
            /* 另一个也 READY 且更旧:丢弃,让相机尽快有空闲缓冲 */
            uint32_t other = best ^ 1u;
            if (cam_state(other) == 2u) {
                cam_write(CAM_SELECT, other);
                uint32_t s = R32(CAM + CAM_FRAME_SEQ);
                cam_claim(other, s); cam_release(other, s);
            }
            cam_write(CAM_SELECT, best);
            if (R32(CAM + CAM_FRAME_BYTES) != SRC_BYTES || R32(CAM + CAM_BEATS) != SRC_BEATS) fail("SOURCE_LAYOUT");
            cam_claim(best, bseq);
            cur_buf = best; cur_seq = bseq;
            cam_recov_run = 0;
            return best;
        }
        if (ticks() - t >= 5ull * CPU_HZ) { puts_("FRAME_TIMEOUT\n"); cam_recover(); return 2u; }
    }
}
static uint32_t pp_run(void)
{
    if (R32(PP + PP_STATUS) & 1u) fail("PP_BUSY");
    W32(PP + PP_SOURCE_BUF, cur_buf);
    W32(PP + PP_EXPECTED, cur_seq);
    W32(PP + PP_CTRL, 1u);
    if ((R32(PP + PP_STATUS) & 1u) == 0u) fail("PP_NOT_BUSY");
    uint64_t t = ticks();
    for (;;) {
        tx_pump();
        uint32_t s = R32(PP + PP_STATUS);
        if (s & 4u) { puts_("PP_ERR code="); putu(R32(PP + PP_ERROR)); puts_("\n"); fail("PP_ERROR"); }
        if (s & 2u) break;
        if (ticks() - t >= 5ull * CPU_HZ) fail("PP_TIMEOUT");
    }
    if (R32(PP + PP_RESULT_SEQ) != cur_seq || R32(PP + PP_OUT_BYTES) != PP_OUT_TPU_BYTES ||
        R32(PP + PP_WRITES) != PP_OUT_TPU_BYTES / 32u) fail("PP_RESULT");     /* v2:读次数随 beat 缓存命中变化,不再检查 */
    cur_pp_crc = R32(PP + PP_OUT_CRC);
    return R32(PP + PP_CYCLES);
}

/* ------------------------------------------------------------------ 报告 */
static void report_dets(const pack_t *pk)
{
    kv(" n=", (uint32_t)ndet);
    for (int i = 0; i < ndet; i++) {
        puts_(" ["); puts_(pk->names + 16u * (uint32_t)dets[i].cls);
        kv(" p=", (uint32_t)((dets[i].score * 100) >> 16));
        puts_(" box="); puti(dets[i].x0 >> 4); putc_(','); puti(dets[i].y0 >> 4); putc_(',');
        puti(dets[i].x1 >> 4); putc_(','); puti(dets[i].y1 >> 4); puts_("]");
    }
}

/* 采集:把这一帧预处理输出(TPU 格式)还原成 256x144 RGB888 发给电脑,供继续采数据/重训练 */
static void dump_pp(void)
{
    evict(DDR_CPU_BASE + PP_OUT_DDR, PP_OUT_TPU_BYTES);
    const volatile uint8_t *p = (const volatile uint8_t *)(DDR_CPU_BASE + PP_OUT_DDR);
    puts_("IMG_BEGIN seq="); putu(cur_seq); puts_("\n");
    puts_("YIMG");
    uint32_t n = IMG_W * IMG_H * 3u, crc = 0xffffffffu;
    for (int i = 0; i < 4; i++) putc_((char)(n >> (8 * i)));
    for (uint32_t i = 0; i < IMG_W * IMG_H; i++)
        for (uint32_t c = 0; c < 3u; c++) {
            uint8_t b = (uint8_t)(p[8u * i + c] ^ 0x80u);
            putc_((char)b); crc = crc_upd(crc, b);
        }
    crc = ~crc;
    for (int i = 0; i < 4; i++) putc_((char)(crc >> (8 * i)));
    puts_("\nIMG_DONE\n");
}

/* 诊断:把一块内存原样发给电脑(BLOB_BEGIN <名字> 一行 + "YBLB" + 长度 + 数据 + CRC32 + BLOB_DONE) */
static void send_blob(const char *name, const volatile uint8_t *p, uint32_t n)
{
    puts_("BLOB_BEGIN "); puts_(name); puts_("\n");
    puts_("YBLB");
    for (int i = 0; i < 4; i++) putc_((char)(n >> (8 * i)));
    uint32_t crc = 0xffffffffu;
    for (uint32_t i = 0; i < n; i++) { uint8_t b = p[i]; putc_((char)b); crc = crc_upd(crc, b); }
    crc = ~crc;
    for (int i = 0; i < 4; i++) putc_((char)(crc >> (8 * i)));
    puts_("\nBLOB_DONE\n");
}

/* 软件基准:同一网络纯 CPU 跑一遍(与 TPU 逐位一致),给出加速比.仿真里只算最后一层(全网约 2 亿周期) */
#define SW_ACT0 0x43A00000u
#define SW_ACT1 0x43A80000u
#define SW_HEAD 0x43B00000u
static void sw_bench(const pack_t *pk)
{
    const sw_layer_t *L = (const sw_layer_t *)pk->L;
    uint32_t nl = pk->nl, hb = pk->gh * pk->gw * pk->L[nl - 1u].cout;
    uint64_t t0, t1;
#ifdef SIM
    uint32_t i = nl - 1u, in = (i & 1u) ? ACT_0 : ACT_1;
    evict(in, L[i].h * L[i].w * L[i].cin);
    t0 = ticks();
    sw_conv_layer(&L[i], (const int8_t *)in, (int8_t *)SW_HEAD, (const int8_t *)(pk->wbase + L[i].wt_off), pk->bias + L[i].bias_idx);
    t1 = ticks();
#else
    evict(DDR_CPU_BASE + PP_OUT_DDR, PP_OUT_TPU_BYTES);
    t0 = ticks();
    sw_run_net(L, nl, (const uint8_t *)pk->wbase, pk->bias, (const int8_t *)(DDR_CPU_BASE + PP_OUT_DDR),
               (int8_t *)SW_ACT0, (int8_t *)SW_ACT1, (int8_t *)SW_HEAD);
    t1 = ticks();
#endif
    const int8_t *a = (const int8_t *)SW_HEAD, *b = (const int8_t *)HEAD_OUT;
    uint32_t bad = 0;
    for (uint32_t k = 0; k < hb; k++) bad += (a[k] != b[k]);
    uint32_t cyc = (uint32_t)(t1 - t0);
    puts_("SWBENCH layers="); putu(
#ifdef SIM
        1u
#else
        nl
#endif
    );
    kv(" cpu_cycles=", cyc); kv(" cpu_us=", (uint32_t)((uint64_t)cyc * 1000u / (CPU_HZ / 1000u)));
    /* 软件计算和 run_net 的实际耗时都用 SYS_CYCLE(CPU 时钟)计。 */
    kv(" tpu_cycles=", tpu_total_cpu_ticks);
    kv(" tpu_us=", (uint32_t)((uint64_t)tpu_total_cpu_ticks * 1000u / (CPU_HZ / 1000u)));
    kv(" cpu_hz=", CPU_HZ); kv(" tpu_hz=", CPU_HZ); kv(" engine_hz=", PERIPH_HZ);
    kv(" speedup_x10=", tpu_total_cpu_ticks ? (uint32_t)((uint64_t)cyc * 10u / tpu_total_cpu_ticks) : 0u);
    kv(" mismatch=", bad); puts_(bad ? " FAIL\n" : " MATCH\n");
#ifndef SIM
    if (bad) {
        /* 不一致:把输入、TPU 与 CPU 的倒数第二层和检测头都发回电脑,用 Python 参考判断谁错 */
        uint32_t i7 = nl - 2u;
        uint32_t tpu_l7 = (i7 & 1u) ? ACT_1 : ACT_0, sw_l7 = (i7 & 1u) ? SW_ACT1 : SW_ACT0;
        uint32_t n7 = L[i7].oh * L[i7].ow * L[i7].r0;
        evict(DDR_CPU_BASE + PP_OUT_DDR, PP_OUT_TPU_BYTES);
        evict(tpu_l7, n7);
        evict(HEAD_OUT, hb);
        send_blob("input", (const volatile uint8_t *)(DDR_CPU_BASE + PP_OUT_DDR), PP_OUT_TPU_BYTES);
        send_blob("tpu_l7", (const volatile uint8_t *)tpu_l7, n7);
        send_blob("cpu_l7", (const volatile uint8_t *)sw_l7, n7);
        send_blob("tpu_head", (const volatile uint8_t *)HEAD_OUT, hb);
        send_blob("cpu_head", (const volatile uint8_t *)SW_HEAD, hb);
    }
#endif
}

static int selftest(void)
{
    const volatile uint32_t *tag = (const volatile uint32_t *)SELFTEST_TAG;
    if (tag[0] != 0x54534554u) return 0;                     /* "TEST" 标记 */
    const pack_t *pk = &packs[0];
    run_net(pk, SELFTEST_IMG);
    uint32_t n = pk->gh * pk->gw * pk->L[pk->nl - 1u].cout;
    uint32_t c = crc_buf((const volatile uint8_t *)HEAD_OUT, n);
    decode(pk);
    puts_("SELFTEST head_crc="); puth(c); puts_(" want="); puth(tag[1]);
    kv(" tpu_cycles=", tpu_total_cpu_ticks);
    uint32_t sum = 0;
    for (uint32_t i = 0; i < pk->nl; i++) sum += tpu_cyc[i];
    kv(" engine_cycles=", sum); kv(" tpu_hz=", CPU_HZ); kv(" engine_hz=", PERIPH_HZ);
    report_dets(pk);
    puts_(c == tag[1] ? " PASS\n" : " FAIL\n");
    for (uint32_t i = 0; i < pk->nl; i++) { puts_("  L"); putu(i); kv(" cyc=", tpu_cyc[i]); kv(" hz=", PERIPH_HZ); puts_("\n"); }
    if (tag[2] & 1u) halt(c == tag[1] ? 2u : 3u);
    return 1;
}

/* ------------------------------------------------------------------ CoreMark(同一位流跑分) */
int coremark_main(void);                             /* coremark/core_main.c 的 main,编译时改名 */
extern uint32_t start_time_val, stop_time_val;     /* coremark/core_portme.c */
static void putu3(uint32_t v) { char c[4] = {(char)('0' + v / 100u), (char)('0' + v / 10u % 10u), (char)('0' + v % 10u), 0}; puts_(c); }
#ifndef CM_ITER
#define CM_ITER 0
#endif
static void run_coremark(void)
{
    puts_("COREMARK_BEGIN iterations="); putu((uint32_t)CM_ITER); puts_(" core_clk_hz="); putu(CPU_HZ);
    puts_(" (camera stream paused)\n");
    for (int k = 0; k < NBOX; k++) W32(HDM_BOX(k) + 8, 0u);
    txt_clear();
    txt_put(0, 0, "RISC-V OoO + TPU  |  CoreMark running on this bitstream @137.5 MHz ...");
    txt_put(1, 0, "about 15 s, result on serial; recognition resumes automatically");
    txt_flush();
    W32(HDM_TXTCOL, 0xffffffu);
    cam_write(CAM_CTRL, CAM_CMD_STREAM_STOP);         /* 停相机流:跑分期间 DDR 只有 HDMI 读 */
    tx_flush();                                       /* ee_printf 直接写 UART,先把环形缓冲发完 */
    coremark_main();
    {   /* 计时区间就是 CoreMark 自己的 start_time/stop_time(core_portme.c,读 SYS_CYCLE) */
        uint32_t tk = stop_time_val - start_time_val;
        uint64_t s1k = tk ? (uint64_t)CM_ITER * CPU_HZ * 1000u / tk : 0u;          /* 每秒迭代次数 x1000 */
        uint64_t m1k = tk ? (uint64_t)CM_ITER * 1000000000ull / tk : 0u;       /* CoreMark/MHz x1000 */
        puts_("COREMARK_RESULT iterations="); putu((uint32_t)CM_ITER);
        puts_(" ticks="); putu(tk);
        puts_(" secs="); putu(tk / CPU_HZ); puts_("."); putu3((uint32_t)((uint64_t)(tk % CPU_HZ) * 1000u / CPU_HZ));
        puts_(" coremark="); putu((uint32_t)(s1k / 1000u)); puts_("."); putu3((uint32_t)(s1k % 1000u));
        puts_(" coremark_per_mhz="); putu((uint32_t)(m1k / 1000u)); puts_("."); putu3((uint32_t)(m1k % 1000u));
        puts_(" core_clk_hz="); putu(CPU_HZ); puts_("\n");
    }
    puts_("COREMARK_END\n");
    cam_recover();                                    /* 清掉相机状态、归还缓冲、重新开流 */
}

int main(void)
{
    W32(SYS_TEST, 1u);
    crc_init();
    puts_("\nYOLO_DEMO v2 OoO-RV32 + TPU(P"); putu(R32(TPU + T_PARAM) >> 16);
    puts_("xC8) CPU=137.5MHz PERIPH=93.75MHz in=256x144 full-frame\n");
    if (R32(TPU + T_ID) != T_ID_VAL) fail("TPU_ID");
    if (R32(HDM_ID) != 0x48444d31u) puts_("WARN no HDMI overlay\n");
    W32(HDM_CTRL, 0x5u);                         /* 视频 + 文字,不画裁剪框(KEY4 打开) */
    W32(HDM_TXTCOL, 0xffffffu);
    txt_clear(); txt_put(0, 0, "RISC-V OoO dual-issue + TPU  |  Tiny-YOLO 256x144 full frame  |  loading model ..."); txt_flush();
    load_packs();
    selftest();
    if (R32(CAM) != CAM_OK_ID || R32(PP + PP_ID) != PP_OK_ID) fail("DEVICE_IDS");
    stream_open();
    cam_report();
    puts_("STREAM_START\n");
    W32(GPIO_DIR, 0xff00u);
    uint32_t frame = 0, keys_prev = 0, show_text = 1, dump_req = 0, sw_req = 0, raw_req = 0, cm_req = 0;
    int alert_on = 0; uint32_t cnt_sig = 0xffffffffu;      /* 告警状态 / 计数签名(变化才打印) */
    uint32_t keycap_n = 0, keycap_show = 0;         /* 按键采图计数 / HDMI 提示剩余帧数 */
    uint32_t hold_disp = 0, held_valid = 0, held_buf = 0, held_seq = 0;
    uint64_t t_prev = ticks();
    uint32_t fps10 = 0;
    for (;;) {
        /* ---- 按键:KEY1 切换模型包,KEY2 文字开关,KEY3 采图(本帧处理完发给电脑),KEY4 防撕裂开关(全屏版没有裁剪框) ---- */
        uint32_t keys = R32(GPIO_IN) & 0xfu, press = keys & ~keys_prev;
        keys_prev = keys;
        if ((press & 1u) && npacks > 1) { cur_pack ^= 1; tracks_reset(); puts_("SWITCH_PACK "); putu((uint32_t)cur_pack); puts_("\n"); }
        if (press & 2u) show_text ^= 1u;
        if ((press & 4u) && !dump_req) {
            dump_req = 1; keycap_n++; keycap_show = 40u;   /* 约 1.2 s */
            puts_("KEY_CAP "); putu(keycap_n); puts_("\n");
        }
        if (press & 8u) { hold_disp ^= 1u; puts_(hold_disp ? "TEARFREE on\n" : "TEARFREE off\n"); }
        /* ---- 串口命令(demo_host.py):'1'/'2' 选模型,'M'/'N' 在线下发新模型到槽 A/B ---- */
        {
            uint32_t st = R32(UART_ST);
            if (st & 0x30u) W32(UART_CTL, 3u);
            if (st & 4u) {
                int c = (int)(R32(UART_RX) & 0xffu);
                if (c == 'D') dump_req = 1;
                else if (c == 'S') sw_req = 1;
                else if (c == 'R') raw_req = 1;
                else if (c == 'C') cm_req = 1;
                else if (c == 'K') {                     /* 相机时序 + 上一帧每层 TPU 引擎周期(PERIPH_HZ) */
                    cam_report();
                    for (uint32_t i = 0; i < packs[cur_pack].nl; i++) { puts_("  L"); putu(i); kv(" cyc=", tpu_cyc[i]); puts_("\n"); }
                }
                else if (c == 'H') {
                    int lo = getc_to(200), hi = getc_to(200);
                    if (lo >= 0 && hi >= 0) { cam_set_hts((uint32_t)(hi << 8 | lo)); cam_report(); }
                }
                else if (c == 'T') { hold_disp ^= 1u; puts_(hold_disp ? "TEARFREE on\n" : "TEARFREE off\n"); }
                else if (c == '1') cur_pack = 0;
                else if (c == '2' && npacks > 1) cur_pack = 1;
                else if (c == 'M' || c == 'N') {
                    int sl = (c == 'N');
                    puts_("MODEL? slot="); putc_(sl ? 'B' : 'A'); puts_("\n");
                    int r = recv_pack(sl ? PACK_B : PACK_A, 3000u);
                    flush_dcache();
                    pack_t np;
                    if (r > 0 && pack_parse(sl ? PACK_B : PACK_A, &np)) {
                        if (sl && npacks < 2) npacks = 2;
                        packs[sl] = np; cur_pack = sl;
                        puts_("\nMODEL_OK slot="); putc_(sl ? 'B' : 'A'); kv(" bytes=", (uint32_t)r);
                        kv(" classes=", np.ncls); puts_("\n");
                    } else {
                        puts_("\nMODEL_BAD slot="); putc_(sl ? 'B' : 'A'); puts_("\n");
                        /* 槽里的旧包可能已被部分覆盖:能解析就继续用,否则退回另一个槽 */
                        if (!pack_parse(sl ? PACK_B : PACK_A, &packs[sl])) {
                            if (sl) { npacks = 1; cur_pack = 0; } else if (npacks > 1) cur_pack = 1;
                            else fail("MODEL_LOST");
                        }
                    }
                }
                if (c == 'F') { smooth_on ^= 1; puts_(smooth_on ? "SMOOTH on\n" : "SMOOTH off\n"); }
                if (c == '1' || c == '2' || c == 'M' || c == 'N') tracks_reset();
                if (c == '1' || c == '2') { puts_("SWITCH_PACK "); putu((uint32_t)cur_pack); puts_("\n"); }
            }
        }
        const pack_t *pk = &packs[cur_pack];

        if (cm_req) {                                    /* CoreMark:同一位流 / 同一固件上跑分,跑完回到识别 */
            cm_req = 0;
            run_coremark();
            held_valid = 0u; tracks_reset(); alert_on = 0; cnt_sig = 0xffffffffu;
            continue;
        }
        if (wait_frame() > 1u) {                         /* 相机刚重启:持有的缓冲已全部还掉 */
            held_valid = 0u;
            continue;
        }
        uint64_t t0 = ticks();                           /* 处理延迟从拿到相机帧开始算(不含等相机) */
        uint32_t pp_cyc = pp_run();
        if (raw_req) {                                   /* 原图回传:这一帧的缓冲还占着(未还给相机),相机只写另一个缓冲 */
            raw_req = 0;
            uint32_t src = cur_buf ? SRC_B : SRC_A;
            evict(src, SRC_BYTES);
            puts_("RAW seq="); putu(cur_seq); puts_(" w=1280 h=720 fmt=rgb565le\n");
#ifdef SIM
            send_blob("raw_rgb565_1280x720", (const volatile uint8_t *)(src + 2560u * 360u), 2560u * 2u);   /* 仿真只发第 360、361 行 */
#else
            send_blob("raw_rgb565_1280x720", (const volatile uint8_t *)src, SRC_BYTES);
#endif
            tx_flush();
        }
        /* 默认(约 43 fps):预处理完立刻把缓冲还给相机;显示仍指向它,相机下一帧写到它时画面运动处可能有一帧撕裂.
         * 防撕裂模式(串口 T):显示用的缓冲一直占着,等 HDMI 切到新帧后才还旧的 —— 无撕裂,但相机只能隔帧写(约 21 fps). */
        if (!hold_disp) cam_release(cur_buf, cur_seq);
        uint32_t crop_now = 0u;                                  /* 全屏识别:不画中央裁剪框 */
        W32(HDM_CTRL, 0x9u | (crop_now << 1) | (show_text << 2) | (cur_buf << 4));
        uint64_t t_sw = ticks();
        run_net(pk, DDR_CPU_BASE + PP_OUT_DDR);
        decode(pk);
        uint64_t t1 = ticks();
        track_update();
        show_boxes(pk);
        if (hold_disp) {
            while (ticks() - t_sw < CPU_HZ / 55u) tx_pump();   /* HDMI 在下一个场同步才切缓冲:等满一帧(60 Hz) */
            if (held_valid) cam_release(held_buf, held_seq);
            held_buf = cur_buf; held_seq = cur_seq; held_valid = 1u;
        } else if (held_valid) {
            cam_release(held_buf, held_seq); held_valid = 0u;
        }

        /* 帧率(整帧周期,含等相机) */
        uint32_t period = (uint32_t)(t1 - t_prev);
        t_prev = t1;
        if (period) fps10 = (uint32_t)((uint64_t)CPU_HZ * 10u / period);
        uint32_t tpu_us = (uint32_t)((uint64_t)tpu_total_cpu_ticks * 1000u / (CPU_HZ / 1000u));     /* run_net 实际耗时,CPU 时钟周期 */
        uint32_t pp_us = (uint32_t)((uint64_t)pp_cyc * 1000u / (PERIPH_HZ / 1000u));

        /* ---- 按类计数(用平滑后显示的框)+ 告警判定 */
        uint32_t cnt[16], total = 0; int alert_cls = -1, top = -1;
        for (uint32_t c = 0; c < 16u; c++) cnt[c] = 0;
        for (int i = 0; i < NBOX; i++) if (trk_shown(&trk[i]) && (uint32_t)trk[i].cls < 16u) {
            cnt[trk[i].cls]++; total++;
            if (top < 0 || trk[i].score > trk[top].score) top = i;
            if (class_alert(pk, trk[i].cls) && (alert_cls < 0 || trk[i].score > trk[alert_cls].score)) alert_cls = i;
        }
        int alert_new = alert_cls >= 0;
        if (alert_new && !alert_on) { puts_("ALERT "); puts_(cname(pk, trk[alert_cls].cls)); puts_("\n"); }
        if (!alert_new && alert_on) puts_("ALERT_CLEAR\n");
        alert_on = alert_new;
        uint32_t sig = total;                                 /* 计数有变化才打印一行 COUNT */
        for (uint32_t c = 0; c < pk->ncls && c < 16u; c++) sig = sig * 5u + cnt[c];
        if (sig != cnt_sig) {
            cnt_sig = sig;
            puts_("COUNT");
            for (uint32_t c = 0; c < pk->ncls && c < 16u; c++) if (cnt[c]) { putc_(' '); puts_(cname(pk, (int32_t)c)); putc_('='); putu(cnt[c]); }
            kv(" total=", total); puts_("\n");
        }

        /* ---- HDMI 文字:第 1 行 模型 + 各段耗时;第 2 行 告警 + 按类计数 + 最高置信度 */
        txt_clear();
        int x = txt_put(0, 0, "RISC-V OoO+TPU  model ");
        x = txt_put(0, x, cur_pack ? "B: " : "A: ");
        x = txt_put(0, x, model_label(pk));
        x = txt_put(0, x, "   TPU ");
        x = txt_num(0, x, tpu_us / 10u, 2); x = txt_put(0, x, "ms  PP ");
        x = txt_num(0, x, pp_us / 10u, 2); x = txt_put(0, x, "ms  ");
        x = txt_num(0, x, fps10, 1); x = txt_put(0, x, " fps");
        if (!smooth_on) txt_put(0, x, "  raw");
        x = 0;
        if (alert_on) {
            x = txt_put(1, x, "!! ");
            const char *an = cname(pk, trk[alert_cls].cls);
            for (int i = 0; an[i] && x < 40; i++) line[1][x++] = (an[i] >= 'a' && an[i] <= 'z') ? (char)(an[i] - 32) : (an[i] == '_' ? ' ' : an[i]);
            x = txt_put(1, x, " !!   ");
        }
        if (total) {
            for (uint32_t c = 0; c < pk->ncls && c < 16u; c++) if (cnt[c]) {
                x = txt_put(1, x, cname(pk, (int32_t)c)); x = txt_put(1, x, " x"); x = txt_num(1, x, cnt[c], 0); x = txt_put(1, x, "  ");
            }
            x = txt_put(1, x, " top ");
            x = txt_put(1, x, cname(pk, trk[top].cls)); x = txt_put(1, x, " ");
            x = txt_num(1, x, (uint32_t)((trk[top].score * 100) >> 16), 0); txt_put(1, x, "%");
        } else {
            txt_put(1, x, "(no object)");
        }
        if (keycap_show) { int xc = txt_put(1, 64, "SENT #"); txt_num(1, xc, keycap_n, 0); keycap_show--; }
        txt_flush();
        W32(HDM_TXTCOL, alert_on ? 0xff4040u : 0xffffffu);
        /* LED:A20 每帧翻转;C18/E18/A17 = 最高置信度类别 + 1;告警时这 3 个灯一起约 4 Hz 闪烁 */
        uint32_t led3 = alert_on ? (((frame >> 2) & 1u) ? 7u : 0u) : (top >= 0 ? (uint32_t)(trk[top].cls + 1) & 7u : 0u);
        W32(SYS_LED, (frame & 1u) | (led3 << 1));

        puts_("F"); putu(frame); kv(" seq=", cur_seq); kv(" tpu_us=", tpu_us); kv(" pp_us=", pp_us);
        kv(" work_us=", (uint32_t)((t1 - t0) * 1000u / (CPU_HZ / 1000u))); kv(" fps10=", fps10);
        report_dets(pk);
#ifdef SIM
        /* 仿真核对:预处理输出 CRC(硬件算)+ 检测头输出 CRC,跑够 SIM_FRAMES 帧就结束 */
        puts_(" ppcrc="); puth(cur_pp_crc);
        puts_(" hcrc="); puth(crc_buf((const volatile uint8_t *)HEAD_OUT, pk->gh * pk->gw * pk->L[pk->nl - 1u].cout));
        if (frame + 1u >= SIM_FRAMES && !dump_req && !sw_req) { puts_("\n"); halt(2u); }
#endif
        puts_("\n");
        if (dump_req) { dump_pp(); dump_req = 0; }
        if (sw_req) { sw_bench(pk); sw_req = 0; }
        frame++;
    }
}
