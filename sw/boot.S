# 演示 SoC 启动程序(片内 TCM 0x0000_0000,随位流固化)
#   1. 串口打印 "BOOT\n",等 1 秒:若电脑发来 "YFW1"+长度+程序+CRC32,就把新程序装进 DDR 0x4000_0000;
#   2. 否则把随位流固化的程序(本文件末尾 payload,LZ 压缩)解压到 DDR;
#   3. FENCE.I(写回 D$ + 失效 I$)后跳到 0x4000_0000.
# 这样改固件不用重跑 PDS:tools/demo_host.py --fw new.bin.
    .section .text
    .globl _start
_start:
    li   sp, 0xFFF0
    call boot_main            # 返回 a0 = 1 表示已从串口装入
    bnez a0, 3f
    la   a0, payload_start    # 固化的程序是 LZ 压缩的(v6 起加了 CoreMark,原样放不进 64 KiB TCM)
    li   a1, 0x40000000
    call unpack
3:  fence.i
    li   t0, 0x40000000
    jr   t0
    .section .rodata
    .align 3
payload_start:
    .incbin "payload.bin"
    .align 3
payload_end:
