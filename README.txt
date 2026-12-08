先看根目录的《项目导览.md》:系统概览、目录说明、完整流程、三人分工与阅读清单、关键数字、已知局限。

yolo_demo_wide:加宽版(TPU 输入通道上限 64 -> 128)工程   2026-11-14

来源:yolo_demo_build_io_full_2025 - ethernet 的正式冻结工程 build_07(网口版,PDS 2025.2),
只带输入文件,不带任何旧的综合/布局布线/位流产物。

打开哪个工程:yolo_demo_wide.pds(用 PDS 2025.2)。
  源文件、约束、IP、布局布线选项都取自网口正式工程 build_07;
  去掉了原工程里"生成位流时指定已有布局布线结果"的选项(它会让界面只跑位流这一步)。
  yolo_demo_wide_full.pds 是 build_07.pds 的副本(同样去掉了该选项),备用,可以自己删掉。
  yolo_demo_wide.pds.empty_bak 是新建时的空工程备份。

相对网口正式版的改动(只有这些):
  source_demo\soc_demo.v            TPU 参数 NCBMAX 8 -> 16
  sw\demo.c                         模型加载的两处通道上限 64 -> 128(第 169、214 行)
  source_demo\fw\*                  用改后的 demo.c 重新编译(demo.bin 与原版差 2 字节)
  source_demo\board_top_yolo_demo.v 固件初始化文件的绝对路径改到本目录

目录:
  source_demo\   RTL(含 ethernet\ 网口模块、fw\ 固件镜像)
  fdc\           约束(yolo_demo.fdc、ethernet.fdc、ethernet_cdc.fdc)
  ipcore\        clk_cpu、ddr3、mul 三个 IP
  sw\            固件源码
  tools\         上位机 demo_host.py(串口 / 网口 / --web 网页)
  models\        fruit4_wood、traffic_sign10(基础版);wide_rnd_test(随机权重加宽包,只用于测速和对拍)
  docs\          网口工程说明

状态(2026-11-14 上板,位流 prj_tasks\pnr_1\generate_bitstream\board_top_yolo_demo.sbit,SHA256 开头 be90a731):
  时序:全部通过。CPU setup/hold +0.142/+0.043 ns,DDR/TPU +0.435/+0.046 ns,网口发送最紧 +0.051 ns,HDMI 偏斜 +0.289 ns。
  资源:36K 块存储 144 -> 176(总占用 36.0% -> 43.7%),其余与网口正式版相同。
  回归(基础版两个模型):对拍两次 mismatch=0 MATCH,TPU 9.47 ms,43.17 fps,CoreMark 734.736,网口上传正常。
  加宽随机模型(models\wide_rnd_test):对拍 mismatch=0 MATCH(CPU 14838.1 ms / TPU 18.79 ms,790 倍);
    TPU 均值 18.78 ms(仿真预测 18.73);各层周期 L4 17.8 万,L5~L7 各约 34.7 万。
    随机模型乱框多,解码约 5 ms,单帧 25.25 ms,帧率 38~39;真实模型的解码时间和帧率还没测。
  还没做:真实加宽模型的训练和上板对比、长时间运行。
  本目录移动或改名后,要同步改 board_top_yolo_demo.v 第 16、17 行的路径。
