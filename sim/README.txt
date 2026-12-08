整机 RTL 仿真(Verilator)   2026-11-16 验证

内容:CPU(137.5 MHz)+ 外设域(93.75 MHz)+ 跨时钟邮箱 + DDR3 行为模型 + 摄像头模型 + 预处理 + TPU + HDMI + UART/GPIO。
RTL 直接取自 ../source_demo(与位流同一份);网口模块不在仿真里(NET_ENABLE=0 时 SoC 走串口),网口测试见 ../test_ethernet。

需要(Linux / WSL):verilator 5.x、riscv64-unknown-elf-gcc、python3 + numpy + pillow
  ./build_tb.sh                                     # 编译仿真器(几分钟)
  ./run_demo_sim.sh [模型包] [256x144 .rgb] [帧数]  # 默认 ../models/fruit4_full_wide/model.bin + sample_full.rgb + 2 帧

输出:SELFTEST head_crc= want=(TPU 结果与 Python 整数参考是否逐位一致)、每帧 F 行(检测结果、TPU 用时)、
     run/hdmi_last_frame.png(HDMI 输出最后一帧)。DDR 写延迟和相机像素时钟按板上实测校准(+DDR_WLAT=14 +CAM96)。

2026-11-16 用加宽水果模型 + sample_full.rgb 跑的结果:
  SELFTEST head_crc=9cc4b08e want=9cc4b08e(一致)
  TPU 18735 us、单帧 21005 us;板上实测 18780 us、20960 us
  检出 8 个水果(2 火龙果、2 苹果、2 橙子 ...)

文件:tb_demo.sv(整机顶层)、ddr_model_demo.sv、ov5640_config_sim.v、afifo_16i_64o_512_sim.v、mul_model.v(IP 的仿真替身)、
     make_ddr.py(把模型包和图片写进 DDR 初值,并用 ref/ 里的整数参考算出期望 CRC)、make_cam.py(摄像头帧)、
     tb_tpu_net_rnd.v(TPU 单独随机测试)、test_swnet.c(CPU 软件网络测试)、sample_*.rgb(板上实拍图)
