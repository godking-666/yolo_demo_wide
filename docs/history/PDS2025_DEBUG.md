# PDS 2025.2 位流问题交接(2026-11-11)

> **2026-11-12 secnd 上板结果：** 用户这轮普通内置固件三次 CoreMark 为 **734.771 / 734.587 / 734.782**，中位数约734.772，比此前638.249提高15.12%，与2022诊断对照735.088基本持平。A/B均MODEL_OK，模型A该帧CPU/TPU最终检测头 `mismatch=0 MATCH`；633帧统计TPU均值9.42ms、单帧处理11.41ms、约42.89fps。三次CAM_RECOVER是CoreMark结束后的主动恢复。此结果按用户任务关联磁盘777e8f0b位流，未读回FPGA身份；该轮未跑DDR专项探针或模型B推理对拍，也没有新的分支事件计数。**后续UART复测已成功：原始host上传83684字节普通固件后收到BOOT_UART_OK，随后A/B均MODEL_OK并STREAM_START；未加100ms延迟。** 见 [串口上传记录](coremark_recovery/results/secnd-uart-fw-777e8f0b/report.txt)。旧时序例外仍在。见 [上板结果](coremark_recovery/results/secnd-release-777e8f0b/report.txt)。

> **上板前静态审查记录（下文保留）：** secnd 的 D-cache tag `select_ram` 已通过此前地址探针；独立 TAGE bank 诊断工程三轮为 734.822/735.090/735.375，错误预测重定向比原2025减少89.20%。用户现已重建 secnd 原名 `yolo_demo_build_io_full_2025.pds`，新最终位流 SHA256 `777e8f0bfdd1f9d185a7f85ed549f1d57248a3ef8a516222b692125f92de004a` 保留 TAGE 和内存修复，内置普通固件且无诊断计数器。选中 seed0，CPU/DDR setup 与 hold 均为正，可上板验证；旧 HDMI skew、约束覆盖例外仍在，seed1失败原因缺失。新位流尚未板测，不能把诊断工程的735分当作本文件已测结果。普通 host 不带 `--fw`，不使用 `demo_perf.bin`/`run_capture.py`。见 [本次审查](coremark_recovery/secnd_release_777e8f0b/FINAL_REVIEW.txt)、[三版本报告](coremark_recovery/results/three_version_recovery_20261112/report.txt) 和 [调查记录](coremark_recovery/INVESTIGATION.txt)。**根目录 source_demo 仍不是完整修复快照，勿覆盖 secnd。** 具体硅碰撞机理尚未直接证实。

工程:`D:\riscv\ooo_riscv_ddr3\yolo_demo_build_io_full_2025`(PG2L200H-6 FBB676,PDS 2025.2 build 211867)。
对照:`yolo_demo_build_io_full_p32`(PDS 2022.2-SP6.4,同一套 RTL,上板全部正常)。

## 现状
- 已解决:CPU 完全不启动(串口无 BOOT)。
- 未解决:CPU 能启动、能打印固件横幅和 `MODEL? slot=A`,但上位机一下发模型包(串口连续收数据并写 DDR)板子就重启(跳回地址 0,重新打印 BOOT)。PDS 2022 位流无此问题。
- 时序满足(cpu_clk +0.204 ns,core +0.377 ns);另有一项 2025 新增的 HDMI 串化器时钟偏斜检查 -0.274 ns(2022 无此检查,HDMI 实际正常)。

## 已确认的 PDS 2025 综合 bug(已绕开)
`ooo_prf.v` 原写法:generate 循环里 `b0[ra[k]]`,`ra` 是 `wire [5:0] ra [0:6]`(非压缩数组按 genvar 取下标)。
PDS 2025 把 7 个读端口推断成 1 个(44 个 GTP_RAM64X1X4,7 个端口都读 ra0);PDS 2022 是 896 个 GTP_RAM64X1DP。
门级仿真证据:2025 网表 341 周期内寄存器堆读错 46 次,2022 网表 0 次。
绕开:每个读端口一个子模块实例(`ooo_prf_port`),原文件在 `backup_before_prf\`。

## 第二个问题的排查记录
已排除:
- TCM 初值(网表 DRM INIT 与 tcm_*.dat 一致);IO 电平/位置(与 2022 逐项相同);DDR(C19 亮,启动后固件从 DDR 运行)。
- mul IP 升级到 v1.7:门级仿真乘积正确,延迟 2 拍。
- 修复后的 2025 网表与 2022 网表门级仿真逐周期对比 9000 周期(TCM 取指/读写/串口)完全一致。
- 门级仿真小程序(串口收字节→写 DDR→CRC)在 2025 网表上收 24 字节正常(iverilog 太慢,没跑更久)。
试过但无效的推断:
- `ooo_sdp_ram`(64 位 + 字节写使能)在 2025 被映射成 36 位 TRUE_DUAL_PORT DRM,WEA/CEA 恒 1 只靠 BWEA;2022 是 8 块 8 位 SDP。
  RTL 仿真确认 D-cache 存在读写同地址。已把 `ooo_sdp_ram` 改成按字节独立存储(`ooo_sdp_ram8`,原文件在 `backup_before_ram8\`),
  重新生成位流后**现象不变**,所以这不是(唯一)原因。
未验证的线索:
- 综合日志里 2025 与 2022 对"恒为常数的寄存器位"判断相反的 9 处(2022 判 1,2025 判 0):
  `ca_cause[2]`(ooo_lsu)、`lp_we_n[1]`、`mstatus[11]`、`mstatus[12]`、`u_dc/L_a[30]`、DDR IP 的 `mux_dfi_{cas,cs,ras,we}_n[3]`。
  可能只是日志写法,也可能是真的把常 1 当成常 0。
- 2025 的其他 RAM 映射差异:TCM `ooo_tdp_ram32` 变成单块 TRUE_DUAL_PORT(A 口 READ_BEFORE_WRITE),TAGE RAM 宽度/模式不同;
  2025 把未用输入(RSTA、INJECT_*、DIA 高位)接 1。
- TPU / 相机 / 预处理 / HDMI 模块在门级仿真里是空壳,2025 对它们的综合未验证。
- seed_0 布局每次都 Error,只有 seed_1 跑完,原因未查。

## 门级仿真环境(云端,未打包;可按此重建)
- 网表:`prj_tasks\syn_1\synthesize\board_top_yolo_demo_syn.vm`(分层,GTP 原语)。
- 仿真库:PDS 安装目录的 GTP 仿真模型;iverilog 可用,LUT 用厂商模型(自写 LUT 模型会有 X 悲观),DFF 用自写简单模型,
  把库里的 `GRS_INST.GRSNET` 替换成 `1'b1`。
- 用脚本把 ddr3 / clk_cpu / clk_hdmi / rgb2tmds / tpu_conv_engine / tpu_dma 换成空壳(端口从网表模块头自动生成);
  ddr3 空壳给 core_clk、lock、init_done,需要 DDR 时接一个简单的 AXI 存储模型(读延迟 24 拍)。
- testbench:force `dut.key_resetn`,cpu_clk 半周期 3.636 ns,串口位宽 1083.6 ns。
- 速度约 130 个 CPU 周期/秒;Verilator 配厂商 DRM 模型更慢(模型里大量 #延迟)。
- 定位方法:与 2022 网表逐周期对比模块端口(TCM、ALU、PRF),或给模块加行为级检查器。

## 建议的下一步
1. 让故障能在仿真里复现:写自己的 DRM36K/18K 行为模型换掉厂商模型,用 Verilator 跑到"收模型"阶段(需把 TCM 换成行为 RAM + 短等待的固件)。
2. 或在板上二分:固件加打印,确定重启前最后执行到哪(收第几个字节、是否在 dcache 换出/`.` 打印处)。
3. 核实上面 9 处常数差异是否真实(在网表里找对应读出逻辑)。
