# 边缘 AI 视觉检测平台（RISC-V 乱序核 + 卷积 TPU，紫光同创 PG2L200H）代码包

本包可在盘古 PG2L200H MINI 板上复现物品识别演示：水果 4 类、交通标志 10 类，KEY1 切换。
包里有位流、完整 PDS 工程（含流程输出）、固件、上位机、模型和整机仿真。

- 开发环境：PDS 2022.2-SP6.4；Python 3（numpy、pillow、pyserial）；riscv64-unknown-elf-gcc（rv32i_zmmul）；Verilator 5.x（仅仿真用）
- 系统时钟：CPU、缓存、DDR 用户口、预处理和 TPU 都在 DDR IP 的 core_clk，即 93.75 MHz；HDMI 74.25 / 371.25 MHz；相机 PCLK 约 96 MHz

## 目录

| 目录 | 内容 |
|---|---|
| `01_bitstream/` | 演示位流 `board_top_yolo_demo.sbit`、板上 CoreMark 原始输出、时序汇总（All Constraints Met，Setup WNS +0.085 ns，Hold WHS +0.077 ns）、资源报告、多种子结果 |
| `02_hardware_pds/` | PDS 工程 `yolo_demo.pds`：全部 RTL（`source_demo/`）、约束 `fdc/`、IP（`ipcore/ddr3`、`ipcore/mul`）、TCM 初始化 `source_demo/fw/tcm_*.dat`（与 `01_bitstream` 位流一致的启动镜像）；以及生成本包位流的完整 PDS 流程输出：`compile/`、`synthesize/`、`device_map/`、`place_route/`（含多种子结果，选用 seed_2）、`report_timing/`、`generate_bitstream/`、`constraint_check/`、`log/`、`run.log`、`impl.tcl` |
| `03_firmware/` | 固件 v6 源码 `sw/`（识别演示 + CoreMark 跑分，含 `sw/coremark/`）；编好的 `bin/demo_v6.bin`（`--fw` 下发）；`tcm_init_v6/` 是把 v6 固化进位流用的 TCM 初始化文件 |
| `04_host/` | 上位机 `demo_host.py`：下发模型和固件，显示逐帧结果，采图、拍原图、软件对拍 |
| `05_models/` | 模型包：`fruit4_wood`（苹果、香蕉、橘子、火龙果）；`traffic_sign10`（停车让行、禁止驶入、限速 20/40/60/80/120、左转、右转、人行横道） |
| `07_sim/` | 整机 Verilator 仿真：一张实拍图依次经过相机、预处理、TPU 和解码，与 Python 整数模型（`ref/`）逐位比对 |

## 一、上板复现识别（约 5 分钟）

1. **烧录**：PDS → Tools → Configuration，下载 `01_bitstream/board_top_yolo_demo.sbit`。烧完不要断电，.sbit 不写 Flash。
2. **连线**：OV5640 摄像头接板上相机口；HDMI 接 720p 显示器；USB 串口接电脑（下文以 COM9 为例）。
3. **安装依赖**：`pip install pyserial numpy`。
4. **启动**：先运行上位机，再按板上 KEY0（固件只在复位后 1 秒内接收 `--fw`）：
   ```
   python 04_host/demo_host.py --port COM9 --pack 05_models/fruit4_wood/model.bin --pack2 05_models/traffic_sign10/model.bin --fw 03_firmware/bin/demo_v6.bin --quiet
   ```
   本包的演示和跑分结果都是这样得到的：位流 `01_bitstream/board_top_yolo_demo.sbit` + 串口下发 `demo_v6.bin`。
   位流里固化的是更早的一版启动固件，不带 `--fw` 也能识别，但没有 `c` 跑分命令、KEY4 功能不同；要固化 v6 见第二节第 4 步。
5. **启动后**：终端依次出现 `BOOT_UART_OK`、`PACK 0/1`、`SELFTEST ... PASS`、`STREAM_START`。HDMI 上显示识别框，框上标类别名和置信度，第二行显示各类计数。

| 按键 | 作用 |
|---|---|
| KEY0 | 复位 |
| KEY1 | 切换模型 A 水果 / B 交通标志 |
| KEY2 | 文字和框标签显示 / 隐藏 |
| KEY3 | 采集 128×128 模型输入图到电脑（先在终端输入 `key <类别> [张数]`） |
| KEY4 | 白色裁剪框（模型看到的中央 640×640）显示 / 隐藏 |

| 终端命令 | 作用 |
|---|---|
| `s` | 同一帧用 CPU 软件再算一遍，与 TPU 逐字节比对，打印加速比和 `MATCH` |
| `r` | 保存 1280×720 相机原图，约 20 秒 |
| `c` | 在同一位流上跑 CoreMark（约 15 秒），跑完自动回到识别（见第六节） |
| `1` / `2` | 选模型 A / B |
| `f` | 帧间平滑开关 |
| `t` | 防撕裂开关 |
| `a <文件>` / `b <文件>` | 在线更换模型 A / B |
| `q` | 退出 |

**板上实测**（298 帧均值）：

| 项目 | 结果 |
|---|---|
| TPU 推理 | 8.34 ms |
| 预处理 | 0.65 ms |
| 单帧处理 | 9.28 ms |
| 帧率 | 34.2 fps，受相机 DVP 接口限制 |
| CPU 软件 vs TPU | 4101 ms vs 8.35 ms，491 倍，MATCH |
| CoreMark（同一位流） | 503.29，5.368 CoreMark/MHz @93.75 MHz（见第六节） |

## 二、重新生成位流

1. 用 PDS 打开 `02_hardware_pds/yolo_demo.pds`（源码和 IP 都用相对路径）。
2. **必须先改一处**：`source_demo/board_top_yolo_demo.v` 第 16、17 行的 `INIT_EVEN` / `INIT_ODD` 是原开发机上的绝对路径，要改成本包 `02_hardware_pds/source_demo/fw/tcm_even.dat`、`tcm_odd.dat` 的绝对路径。
3. 执行 Generate Bitstream。原工程配置为 performance 模式，4 个种子、并行 2；PDS 选最好的种子，本包位流用的是 seed 2。
4. （可选）把 v6 固件固化进位流：用 `03_firmware/tcm_init_v6/` 里的 `tcm_even.dat`、`tcm_odd.dat` 替换 `source_demo/fw/` 下的同名文件，`hdmi_display.v` 替换 `source_demo/hdmi_display.v`（复位默认不画裁剪框），再生成位流。之后不带 `--fw` 也是 v6。

## 三、重新编译固件

```
cd 03_firmware/sw && ./build.sh ../build            # Linux / WSL,生成 demo.bin 与 TCM 初始化 hex
python build.py --out ../build                      # Windows 等价脚本（直接输出 8192 行的 tcm_*.dat；--prefix 指定工具链）
```
`build/demo.bin` 可直接用 `--fw` 下发。要固化进位流，把 `tcm_even.hex` / `tcm_odd.hex` 补零到 8192 行，另存为 `.dat`，放进 `02_hardware_pds/source_demo/fw/` 后重新生成位流。

## 四、整机仿真（Linux）

```
cd 07_sim
./build_tb.sh                                              # 编译仿真（几分钟）
./run_demo_sim.sh ../05_models/fruit4_wood/model.bin sample_wood_mix.rgb 2
```
输出 `SELFTEST head_crc=f53d2f56 want=f53d2f56 ... PASS`，以及每帧的 `F0`/`F1` 识别结果（苹果、香蕉、橘子、火龙果 4 个框）。帧里的 `hcrc` 与 Python 整数模型的期望值逐位一致，HDMI 输出最后一帧保存为 `run/hdmi_last_frame.png`。仿真用的 RTL 就是 `02_hardware_pds/source_demo`，与位流是同一份源码。

## 五、模型与识别率

两个模型由我们自己的训练工具链得到：水果用 Fruits-360 公开数据集 + 板上实拍图，交通标志用程序合成数据；浮点训练、量化感知训练（2 的幂定点）后导出为 TPU 模型包。工具链和训练数据没有随初赛代码包提交。

**识别率**：

| 模型 | 测试集 | 结果 |
|---|---|---|
| 水果 | 木桌面多水果同场景留出 37 张 / 82 个水果 | 98.8% |
| 交通标志 | 独立合成测试集 1404 个标志 | 99.3% |

## 六、CoreMark 跑分（与识别演示同一位流）

识别和跑分用的是同一个位流、同一颗 CPU（乱序 RV32IM，core_clk 93.75 MHz），只是固件里多了一个命令：

1. 按第一节启动，`--fw 03_firmware/bin/demo_v6.bin`。
2. 出识别画面后，在终端输入 `c` 回车。
3. 固件暂停相机流，HDMI 上提示 "CoreMark running on this bitstream @93.75 MHz"，然后运行标准 CoreMark（EEMBC 源码未改动，2K performance run，7000 次迭代）。
4. 终端打印标准报告和一行汇总 `COREMARK_RESULT ... coremark=... coremark_per_mhz=...`；上位机把整段输出存成 `coremark_<时间>.txt`。
5. 跑完固件自动恢复相机，回到识别。

| 项目 | 设置 |
|---|---|
| 源码 | `03_firmware/sw/coremark/`（EEMBC CoreMark；`core_portme.c` 计时读 SYS_CYCLE，主频 93.75 MHz） |
| 编译器 | GCC 13.2.0，`-O3 -funroll-all-loops -finline-limit=1000 -fipa-pta -fno-common -march=rv32i_zmmul_zifencei`（被计时代码；只在计时外打印结果的 `ee_printf`、`core_portme` 用 `-Os`） |
| 内存 | 代码和数据都在 DDR3，经 I/D cache 访问 |
| 迭代 | 7000（约 15 秒，满足 CoreMark ≥10 秒的要求） |
| 仿真 | 整机仿真里 1 次迭代：seedcrc 0xe9f5、crclist 0xe714、crcmatrix 0x1fd7、crcstate 0x8e3a，与 CoreMark 2K performance run 的标准值一致；跑完识别恢复，检测头 CRC 与跑分前相同 |
| 板上实测 | **503.29 CoreMark，5.368 CoreMark/MHz**（7000 次迭代，1,303,912,263 周期 = 13.908 秒，"Correct operation validated"）。原始输出：`01_bitstream/coremark_board_20261103.txt` |

说明：CoreMark 报告里的 `Total time (secs): 13`、`Iterations/Sec: 538` 是移植层没开浮点（`HAS_FLOAT=0`）时按整数秒截断算出的；按实际周期数算，7000 × 93,750,000 / 1,303,912,263 = 503.29，即固件最后一行 `COREMARK_RESULT` 的值。

加了 CoreMark 后程序 78 KB，原样放不进 64 KiB TCM，所以固化进位流的程序用 LZ 压缩（`lz_pack.py`），启动程序 `boot.c` 的 `unpack` 把它解压到 DDR。`--fw` 下发不受影响。
