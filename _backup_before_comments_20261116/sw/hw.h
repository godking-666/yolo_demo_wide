/* 演示 SoC 硬件寄存器定义(soc_demo.v / demo_iobus.v) */
#ifndef HW_H
#define HW_H
#include <stdint.h>

#define R32(a)    (*(volatile uint32_t *)(uintptr_t)(a))
#define W32(a, v) (*(volatile uint32_t *)(uintptr_t)(a) = (uint32_t)(v))

#define CPU_HZ 137500000u
#define PERIPH_HZ 93750000u
/* SYS_CYCLE is in the CPU clock domain; T_CYC/PP_CYCLES are peripheral ticks. */

/* ---- 系统寄存器 0x1000_0000(ooo_mmio)---- */
#define SYS          0x10000000u
#define SYS_CYCLE    (SYS + 0x08)
#define SYS_TEST     (SYS + 0x10)
#define SYS_LED      (SYS + 0x14)
#define SYS_CYCLE_HI (SYS + 0x1C)

/* ---- UART 0x1000_1000 ---- */
#define UART        0x10001000u
#define UART_TX     (UART + 0x0)
#define UART_RX     (UART + 0x4)
#define UART_ST     (UART + 0x8)     /* bit0 tx_ready, bit2 rx 非空, bit4 帧错, bit5 溢出 */
#define UART_CTL    (UART + 0xC)

/* ---- 相机 0x1000_2000(camera_mmio ABI2)---- */
#define CAM          0x10002000u
#define CAM_CTRL     0x04u
#define CAM_STATUS   0x08u
#define CAM_FRAME_BASE 0x0cu
#define CAM_FRAME_BYTES 0x10u
#define CAM_FRAME_SEQ 0x14u
#define CAM_PIXELS   0x18u
#define CAM_ERROR    0x1cu
#define CAM_SENSOR   0x20u
#define CAM_BEATS    0x24u
#define CAM_CRC      0x28u
#define CAM_SELECT   0x2cu
#define CAM_BUFSTATE 0x30u
#define CAM_GLOBAL_SEQ 0x34u
#define CAM_TOKEN    0x38u
#define CAM_DIAG     0x04u     /* 读:运行期 SCCB 状态 / PCLK kHz / 行时序(由 CAM_SCCB 写 [31]=1 选择) */
#define CAM_SCCB     0x30u     /* 写:[31:30]=0 写传感器寄存器 / 1 读 / 2 选 CAM_DIAG 内容;[23:8] 地址 [7:0] 数据 */
#define CAM_OK_ID    0x43414d02u
#define CAM_CMD_STREAM_START 0x08u
#define CAM_CMD_STREAM_STOP  0x10u
#define CAM_CMD_CLAIM        0x20u
#define CAM_CMD_RELEASE      0x40u
#define SRC_A 0x41000000u
#define SRC_B 0x41200000u
#define SRC_BYTES 1843200u
#define SRC_PIXELS 921600u
#define SRC_BEATS 57600u

/* ---- 预处理 0x1000_3000(preprocess_mmio,TPU_FORMAT=1)---- */
#define PP            0x10003000u
#define PP_ID         0x00u
#define PP_CTRL       0x04u
#define PP_STATUS     0x08u
#define PP_SOURCE_BUF 0x0cu
#define PP_EXPECTED   0x10u
#define PP_RESULT_SEQ 0x14u
#define PP_OUT_BASE   0x18u
#define PP_OUT_BYTES  0x1cu
#define PP_OUT_CRC    0x20u
#define PP_ERROR      0x24u
#define PP_READS      0x28u
#define PP_WRITES     0x2cu
#define PP_PRODUCED   0x30u
#define PP_CYCLES     0x34u
#define PP_OK_ID      0x50525002u
#define PP_OUT_TPU_BYTES 294912u     /* 全屏版:256x144x8 */
#define IMG_W         256u           /* 网络输入(预处理输出):整个 1280x720 画面按 5:1 -> 256x144 */
#define IMG_H         144u
#define PACK_IMG      128u           /* 模型包按 128x128 训练/导出;全卷积,加载时把各层尺寸换算到 256x144 */
#define PP_OUT_DDR    0x02000000u      /* DDR 字节地址(TPU DMA 用) */

/* ---- HDMI 叠加 0x1000_4000(hdmi_display)---- */
#define HDM          0x10004000u
#define HDM_ID       (HDM + 0x000)
#define HDM_CTRL     (HDM + 0x004)     /* bit0 视频 bit1 裁剪框 bit2 文字 bit3 压暗 bit4 显示缓冲 */
#define HDM_STAT     (HDM + 0x008)
#define HDM_BOX(i)   (HDM + 0x010 + 16u * (i))
#define HDM_TXTCOL   (HDM + 0x0F0)
#define HDM_TXT      (HDM + 0x100)

/* ---- GPIO 0x1000_5000(gpio_mmio)---- */
#define GPIO         0x10005000u
#define GPIO_OUT     (GPIO + 0x00)
#define GPIO_IN      (GPIO + 0x04)     /* 按键 [3:0],按下=1 */
#define GPIO_DIR     (GPIO + 0x08)
#define GPIO_ID      (GPIO + 0x1C)

/* ---- TPU 0x1000_6000(tpu_mmio v10)---- */
#define TPU          0x10006000u
#define T_ID         0x00u
#define T_PARAM      0x3Cu          /* {P[15:0], C[15:0]}:TPU 输出 / 输入通道并行度 */
#define T_CTRL       0x04u     /* bit0 start bit1 abort bit2 clear */
#define T_STATUS     0x08u     /* bit0 busy bit1 done bit2 error */
#define T_CFG_HW     0x0Cu
#define T_CFG_CC     0x10u
#define T_CFG_MD     0x14u
#define T_BDATA      0x20u
#define T_BADDR      0x24u
#define T_CYC        0x34u
#define T_ERR        0x38u
#define T_DMA_AB     0x40u
#define T_DMA_AL     0x44u
#define T_DMA_OB     0x48u
#define T_DMA_OL     0x4Cu
#define T_DMA_CFG    0x50u     /* bit0 dma_en bit1 out_split */
#define T_WT_AB      0x58u
#define T_WT_CFG     0x5Cu
#define T_OUT_SEG    0x60u
#define T_OUT_ROWJ   0x64u
#define T_OUT_ROWS   0x68u
#define T_PF_TOT     0x6Cu
#define T_PF_CMP     0x70u
#define T_PF_ACT     0x74u
#define T_PF_STV     0x78u
#define T_PF_OUT     0x7Cu
#define T_PF_WLD     0x80u
#define T_ID_VAL     0x54505531u

/* ---- DDR 布局(CPU 地址;DMA 用 CPU 地址 - 0x4000_0000)---- */
#define DDR_CPU_BASE  0x40000000u
#define PACK_A        0x43000000u     /* 模型包 A(串口下发) */
#define PACK_B        0x43400000u     /* 模型包 B(可选,按键切换) */
#define ACT_0         0x43800000u     /* 特征图乒乓(v2:各 512 KiB) */
#define ACT_1         0x43880000u
#define HEAD_OUT      0x43900000u     /* 检测头输出(CPU 读) */
#define SELFTEST_IMG  0x43940000u     /* 自检输入(TPU 格式 294912 B) */
#define SELFTEST_TAG  0x439C0000u     /* 仿真/自检:'TEST' 标记 + 期望头输出 CRC */
#define TO_DMA(a)     ((uint32_t)(a) - DDR_CPU_BASE)

#endif
