# 自研乱序 RISC-V + TPU 加速器的全画面 YOLO 识别系统

2026 全国大学生嵌入式芯片与系统设计竞赛 · 紫光同创赛道 · 盘古 MINI(PG2L200H-6 FBB676)

摄像头拍 1280×720 画面 → 硬件 5:1 缩小到 256×144 → 自研 TPU 跑裁剪版 Tiny-YOLO → CPU 解码出框 → HDMI 显示带框画面,同时经千兆网口把结果送到电脑,网页上做"无人货架盘点"和"驾驶辅助"两个应用。两套模型(水果 4 类、交通标志 10 类)可在线切换。

```
OV5640 ──DVP──► camera_mmio ──► DDR3 帧缓存 ──► preprocess_mmio(256×144)
                                                      │
   ┌──────────────── DDR3(权重、特征图、帧缓存)◄───────┘
   ▼
 tpu_mmio / tpu_dma / tpu_conv_engine(32 输出 × 8 输入通道,93.75 MHz)
   ▲
   │ MMIO 寄存器(跨时钟邮箱)
 ooo_core:双发射乱序 RV32I+Zmmul,137.5 MHz,TAGE 分支预测,I/D cache
   │  固件 demo.c:逐层调度 TPU → 解码检测头 → 去重 → 帧间跟踪 → 画框
   ├──► hdmi_display(720p60)──► 显示器
   └──► uart_mmio ──► 串口(921600)/ 千兆网口(FPGA 内 ARP/IPv4/UDP)──► demo_host.py ──► 网页
```

## 关键数字(板上实测)

| 项目 | 数值 |
|---|---|
| CPU | 双发射乱序 RV32I+Zmmul,137.5 MHz |
| CoreMark | 734.7(5.34 CoreMark/MHz),与识别演示同一份位流 |
| TPU | 32 路输出 × 8 路输入通道乘加阵列,93.75 MHz |
| 一帧 TPU 推理 | 基础版 9.42 ms;加宽版 18.78 ms |
| 一帧完整处理 | 基础版 11.5 ms;加宽版 21.0 ms(相机一帧 23.1 ms,不掉帧) |
| 帧率 | 43.2 fps(受 1280×720 摄像头限制) |
| CPU 软件跑同一网络 | 加宽版 14.86 s,加速 791 倍,结果逐字节一致 |
| 模型 | 9 层卷积,基础版约 18 万参数,加宽版约 56 万参数,权重/激活均 8 位整数 |
| 资源(加宽版位流) | LUT 33.2%,寄存器 14.3%,块存储 43.7%,乘法器 35.4% |
| 时序(加宽版位流) | 全部通过;最紧 CPU hold +0.043 ns,网口发送 +0.051 ns |

## 目录

| 路径 | 内容 |
|---|---|
| `yolo_demo_wide.pds` | PDS 2025.2 工程(紫光同创 Pango Design Suite) |
| `source_demo/` | 全部 RTL:乱序 RV32I 核、TPU、摄像头/HDMI、DDR 仲裁、`ethernet/` 网口协议栈 |
| `sw/` | 固件源码 `demo.c` / `swnet.c`(CPU 对拍基准)/ `boot.c` / `coremark/` |
| `fdc/` | 引脚与时钟约束、网口 IO、跨时钟约束 |
| `ipcore/` | 紫光 IP:clk_cpu(PLL)、ddr3、mul |
| `sim/` | Verilator 整机仿真(CPU + DDR 模型 + 相机 + 预处理 + TPU + HDMI) |
| `test_ethernet/` | 网口各模块 RTL 测试与电脑端传输测试 |
| `models/` | 模型包与量化检查点(水果 4 类 / 交通标志 10 类,基础版与加宽版) |
| `tools/` | 上位机 `demo_host.py`(串口/网口/`--web` 网页)、`ethernet_transport.py`、`web_demo.py`、`yolo_tpu_full/` 训练与量化流水线 |
| `bitstream/` | 位流 `board_top_yolo_demo.sbit` 与时序/资源/布局布线报告 |
| `captures/` | 手持采集的全画面实拍图 |
| `docs/` | 网口说明、PDS 2025 迁移问题分析、板测记录与历史交接 |

数据集约 950 MB,不在本仓库内。

## 快速开始

**生成位流**:PDS 2025.2 打开 `yolo_demo_wide.pds`,从 Synthesize 跑到 Generate Bitstream;或双击 `Run_full_build.cmd` 用命令行跑到时序报告。
注意 `source_demo/board_top_yolo_demo.v` 第 16、17 行是固件初始化文件的**绝对路径**,换目录后要先改。

**编译固件**:需要 `riscv64-unknown-elf-gcc`(Linux / WSL),运行 `sw/build.sh`,输出到 `source_demo/fw/`。内置固件几乎占满 64 KB TCM,新功能走上电时 `--fw` 下发的上传固件。

**上板运行**:电脑网卡设静态 IP `192.168.1.100`,板子 `192.168.1.11:8000`(不响应 ping)。

```powershell
python tools/demo_host.py --eth 192.168.1.11 --fw source_demo/fw/demo.bin `
  --pack models/fruit4_full_wide/model.bin `
  --pack2 models/traffic_sign10_full_wide/model.bin --quiet --web 8000
```

链接建立后按一次 KEY0,浏览器打开 `http://127.0.0.1:8000/`(零售)与 `/drive`(驾驶)。终端 `1`/`2` 切模型,`s` CPU 对拍,`c` 跑 CoreMark,`cam` 看各层周期。

**整机仿真**:Linux 下 `sim/run_demo_sim.sh [模型包] [图] [帧数]`,需要 verilator、RISC-V 工具链、python3 + numpy。

## 文档

- [`项目导览.md`](项目导览.md):系统概览、目录说明、完整流程、分工与阅读清单、关键数字、已知局限
- [`常用命令.md`](常用命令.md):日常构建、上板、训练的命令速查
- `docs/`:网口工程说明与 PDS 2025 修复记录

## 已知局限

- 时序裕量小,hold 最紧仅 0.04 ns 量级,换温度、换板子有风险。
- 加宽版位流尚未做长时间连续运行与多次冷启动测试。
- 交通标志训练数据为模板合成(背景用实拍图),无实拍标志;远处小限速牌数字易认错。
- 帧间跟踪简单(最近 3 帧出现 2 帧才显示),框会抖动。
- 网口只支持单个上位机会话,不支持 DHCP / TCP / ping;上位机重启需按 KEY0。
