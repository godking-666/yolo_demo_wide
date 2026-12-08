网口977e4286使用与实板验证说明（2026-11-13）

正式可重建入口（已完成的冻结工程）
D:\riscv\ooo_riscv_ddr3\yolo_demo_build_io_full_2025 - ethernet\ethernet_work\timing_fix_20261113\build_07\build_07.pds
启动器：Open_ethernet_PDS2025.cmd，使用 PDS2025.2 build211867 的 -project 参数。
启动器仅在自身及PDS子进程中设置已验证的PANGO_LICENSE_FILE，不修改系统环境。
根目录的 yolo_demo_build_io_full_2025_ethernet.pds 是开发入口，不作为本次发布重建入口。

发布位流
D:\riscv\ooo_riscv_ddr3\yolo_demo_build_io_full_2025 - ethernet\ethernet_release_977e4286\board_top_yolo_demo_ethernet.sbit
大小：9188552字节；器件头：Logos2-PG2L200H--6-FBB676。
SHA256：977e4286ea7fabcadc79e5931b819a31b2c2fe3413bc111227d6b39446a6d652
原始生成文件位于上述build_07工程的prj_tasks/pnr_1/generate_bitstream/board_top_yolo_demo.sbit。

状态
本副本从已验证的 2025 - secnd 复制；没有修改原 secnd。
复制时2074个非动态文件的SHA256一致，只有原PDS正在写入的log/jtagserver.log发生变化。
修改前文件备份在 patch_backups/before_ethernet；完整复制身份在 ethernet_work/baseline_manifest.json。
旧 prj_tasks、旧工程文件和启动器保存在 baseline_secnd，里面的777e8f0b位流没有网口功能。
build_07已完成整机综合、布局布线、最终Report Timing及位流生成；生成前后236项冻结输入、
68项实现产物与报告哈希全部一致。最终12份timing summary的128行数值slack均非负。
本完整977e4286已由用户完成网口普通固件上传、A/B模型接收、按需图像回传、
两轮CoreMark，以及模型A/B最终HEAD_OUT软件/TPU对拍，均mismatch=0。
最新模型B补测与首轮模型A记录分列如下；不扩大为全部中间层或识别准确率验证。
用户已在独立7b587527 PHY诊断位流上确认同一PC/板/线缆建立1Gbps链路；诊断不含MAC/YOLO。
旧失败构建及build_05未完成路由均为历史排查证据，不能代替本次build_07结果。
原secnd仍是既有已板测版本；其777e8f0bfdd1f9d185a7f85ed549f1d57248a3ef8a516222b692125f92de004a
位流已重新核对未变。本次网口与原secnd分别保留各自证据；不覆盖原有板测及旧发布记录。

588a9352之后的修复与实板诊断
旧588a9352保留在原release目录作为历史证据，不再作为本轮首次完整网口板测候选。
MDIO读回应答相对于MDC上升沿经过t6=0..300ns后变化；旧master在高电平末尾仍按
TA index16/data15..0采样，实际多错开一位。旧TB在下降沿推进PHY数据，掩盖了这个偏差。
独立正确posedge+t6引脚模型中旧版88/88次读失败；新版B在产生下一次MDC上升沿时，
读取前一次上升沿后已稳定、经两级同步的数据，保留完整Z0/16位读帧。
build_07同时把PHY复位释放后的settle设为200ms；实际综合网表的采样CE和25,000,000周期
等待终值均已确认。fdc/ethernet.fdc尚有50ms旧说明注释，实际硬件为200ms，冻结文件未为
文字整理而改变。正确t6=0ns/300ns模型各146事务通过，含扫描、读回、速率门控和恢复；
短复位会取消尚未送出的延迟PHY响应，避免污染下一事务。
用户下载独立7b587527后报告Windows 1Gbps，PHY地址1，ID001C/C916，ready1/link1/fault0、
err0、valid3F，PHYSR382E/302E。该证据支持B采样+200ms组合，不单独证明10Mbps的唯一根因。
证据：ethernet_work/link10_diagnosis_20261113/BOARD_PHY_DIAG_USER_REPORT.txt，
ethernet_work/link10_diagnosis_20261113/mdio_alignment/summary.json，以及test_ethernet/phy_init_test_results.json。

实现内容
1. RTL8211F管理：独立上电复位、MDIO身份检查、TX/RX内部2ns延迟读改写及读回、
   仅广告千兆全双工、关闭EEE/ALDPS、链路轮询。KEY0用于应用/网络会话复位，不重置PHY。
2. RGMII：原厂IDDR/ODDR，双沿数据和RX错误保留；不复制原例程的PLL相位/IODELAY魔数。
3. ARP/IPv4/UDP：先收完整帧并验证FCS、长度、地址、IP/UDP校验和，再交付应用。
   本版限定千兆、同网段、无VLAN/分片/IP选项；零载荷UDP丢弃。
4. YNET可靠字节通道：双向独立序号、ACK、超时重传、重复包去重、peer/session/epoch绑定。
   CPU和网口之间使用受反压控制的异步FIFO。接收忙时整帧丢弃，由YNET重传恢复。
5. 复用原固件YFW1/YPK1、F检测日志、YIMG与YBLB图像协议。
   普通固件、模型、PRF、D-cache tag分布式RAM、TAGE独立bank及DDR AW锁存修复保留。
   uart_mmio在会话建立后切换到网络字节通道；没有网口会话时仍可用原串口。
   网络模式下物理UART输出仅尽力镜像，不能把它当作完整日志或混用两个host输入。
6. tools/demo_host.py新增 --eth；网络模式不打开COM9，不依赖pyserial。
   目前提供检测结果/CSV和按需图像回传；尚未新增网页实时视频流，也没有实测吞吐保证。
7. HDMI改用同源IOCLKBUF串行时钟与IOCLKDIV_E2 /5区域像素时钟，消除旧硬宏skew违例。
   原PLL参数、TMDS编码和引脚不变；74.25MHz像素时钟为40%占空，现有像素逻辑均用上升沿。

厂商例程审查
原资料：D:\riscv\100K200KMINI\2_Demo\2_11_ethernet_test\2_11_ethernet_test\source
arp_rx.v:117：以OR判断目标IP，会匹配其他地址。
udp_rx.v：零载荷长度8仍进入数据状态；缺乏真实帧结束约束；FCS校验前已输出应用数据。
ethernet_test.v：PHY RX错误悬空，PHY复位依赖RXC产生的PLL lock。
原FDC没有RGMII双沿IO延迟预算。因此仅参考引脚与原语，不直接把原协议栈挂到DDR。
新FDC的PCB偏斜与PHY名义延迟是有说明的工程预算，不是测得的板级PVT结论。

本地验证
- Ethernet core：45项包级场景，Python独立核对FCS/IP/UDP/长度及载荷。
- core+transport组合：13类场景、962字节CPU输入与12个输出以太帧逐项核对。
- transport：16252周期，双向最大包、丢ACK、重复、反压、错误peer/epoch与复位恢复。
- 主机/main：10项，含真实83684字节普通固件与两个模型的发送内容/长度/CRC，
  首握手旧BOOT禁止上传、KEY0后新BOOT上传、解析旧请求时复位取消发送。
- 异步FIFO顺序/满空/回绕/复位，UART网络MMIO握手和切换竞态。
- 两个512/2048字节FIFO的综合网表配原厂未修改RAM模型，独立队列逐字节核对76288字节；
  覆盖真正填满/排空、多次完整回绕与复位，使用非256周期重复的数据花样。
  该项取自build_05综合网表，属于无SDF功能门级仿真，不代替硅上CDC或板测。
- 当前MDIO主回归使用正确posedge+t6模型，t6=0ns、300ns各146事务通过；包括引脚级配置、
  地址0回退、缺失TA、读回失败、10/100Mbps及半双工门控、故障恢复和短复位延迟响应取消。
  单独复现：.\test_ethernet\run_phy_tests.ps1 -Scope Init。旧下降沿TB只保留作历史对照。
- PDS原厂DDR原语连续511字节回环。
- 精确HDMI时钟/复位块配原厂IOCLK模型：25次KEY释放、25次PLL重新锁定、2000像素周期通过。
- PDS build_07完整流程及最终物理审查通过；上述功能仿真与静态报告均不等于硅上验证。
复现：在副本目录运行 .\test_ethernet\run_local_checks.ps1。
包级/组合结果：test_ethernet/core_build/core_result.json、e2e_build/e2e_result.json。
FIFO门级证据：test_ethernet/gate_fifo_check/result.json、manifest.json。
早期复制/输入审计：ethernet_work/final_input_audit.json，按历史阶段理解。

最终静态验收与证据
- CPU同域最小setup/hold：+0.208/+0.046ns；DDR/TPU core：+0.400/+0.044ns。
  125MHz网口域：+0.576/+0.046ns；这些最差同域路径的Exception字段均为空。
  全局MPW最小+0.201ns。
- RGMII全部160条双沿详细路径、其中严格±2ns子集80条均通过；最小TX fast setup为+0.051ns。
- HDMI pix->serial / serial->pix skew：slow +0.452/+0.814ns，fast +0.289/+1.114ns。
  全机361像素负载直接使用区域时钟，没有额外HDMI全局BUFG。
- PRF七路、D-cache tag LUTRAM、TAGE十个18K bank及普通boot初始化保留；CDC物理端点已审查。
- 保留IO覆盖边界：no_input_delay=52、no_output_delay=91；包含原DDR/相机/TMDS等项。
  通用未设IO-delay提示不表示局部max-delay必然缺失，MDIO/MDC已另有实际路径审查。
- RGMII通过基于名义PHY内部2ns延迟、PCB偏斜预算与厂商模型，未测真实板级全PVT。
  STA-3004同源TXC汇聚提示已按实际边沿/路径核验后保留，不宣称厂商内部机制已完全证明。
  virtual_clock摘要提示也已与实际生效的RX路径交叉核对。不能称全外部IO覆盖PASS。

以下文件均在 ethernet_work/timing_fix_20261113/build_07/：
inputs_sha256.json、timing_audit.json、final_physical_review.txt、retained_structure_review.json、
RGMII_FINAL_REVIEW.txt、rgmii_edge_audit.json、cdc_physical_review.txt、cdc_physical_coverage.json。
重建时打开顶部build_07.pds；复现本次完整网口板测可直接使用已发布977e4286位流，无需补跑PDS。
发布身份清单位于 ethernet_release_977e4286/ARTIFACT_MANIFEST.json，SHA256：
5a4776651e5f0da6090086136994ab505c664206195f962eaed7efaf9c9b0343。
PDS许可证仅对子进程使用 C:\pango\PDS_2022.2-SP6.4\license\new_pds_00e04cf107df.lic。

首轮完整板测记录（977e4286，2026-11-13；模型A）
本节根据用户提供的网口会话和本地文件更新；代理未操作板卡、JTAG或COM9。
发布目录原ARTIFACT_MANIFEST的“待板测”是交付时状态，原文件保持不变；最新证据归档：
ethernet_work/results/977e4286_first_board_20261113/report.txt
ethernet_work/results/977e4286_first_board_20261113/manifest.json
ethernet_work/results/977e4286_first_board_20261113/user_log_excerpt.txt
抓图及CoreMark等源文件的归档副本位于同目录artifacts/。

- 初次epoch3中的旧BOOT_BUILTIN未触发上传，符合host保护逻辑；按KEY0后epoch4收到
  新BOOT，普通83684字节固件BOOT_UART_OK，随后MODEL_OK A187424/B188608及STREAM_START。
  YNET ACK和这些应用接收确认仍不是DDR整包读回CRC；B模型接收不等于B推理或对拍通过。
- cap preview 1成功取得256x144预处理图，实际文件：
  captures/eth_test/preview/preview_eth_test_000.png及preview_eth_test_000.rgb。
  .rgb的CRC32=c22dced6，与captures/eth_test/index.jsonl一致。
  r成功取得1280x720原图：captures/raw/raw_20261113_231945.png；两张PNG均已查看并核对维度。
  这是按需单次抓图成功，不是连续网络视频吞吐或网页视频验证。
- CoreMark本地文件coremark_20261113_232031.txt确认CRC验证通过：11000轮，
  ticks=2058658924、CPU137.5MHz，COREMARK_RESULT=734.701；按ticks精确计算约734.701597。
  中间Iterations/Sec=785采用整数秒口径，不作为精确跑分。CAM_RECOVER1是主动停相机跑分后恢复。
- 本次未切换模型，s对拍使用默认模型A：CPU6.51059s、TPU9.42177ms，约691倍；
  最终HEAD_OUT mismatch=0。比较的是最终检测头输出，不是全部中间层，也没有验证模型B对拍。
- COUNT0表示当前无显示框；本次抓图为背景画面，不能把它解释为帧数0或网络失败。
  fps10_est432是相机时序估算约43.2fps，不是实测网络视频fps。
- ethernet_after_fix.csv修改时间23:18:34，早于本次抓图，且当前会话尚未退出；
  该CSV按较早会话单独归档，不与本轮抓图、CoreMark或对拍混算。

模型B补测结果（977e4286，2026-11-13；首轮记录保留如上）
新会话epoch1中的旧BOOT_BUILTIN及重复MODEL?处于等待KEY0阶段，未误触发上传；
KEY0后epoch2新BOOT触发普通83684字节固件上传成功，MODEL_OK A187424/B188608。
用户明确输入2，收到SWITCH_PACK 1（内部索引1，即模型B），随后s得到最终HEAD_OUT
mismatch=0 MATCH。结合首轮默认模型A结果，A/B均已完成最终检测头对拍，不代表逐层对拍。

- B对拍：cpu_cycles=905198806、cpu_us=6583264；tpu_cycles=1306903、tpu_us=9504；
  speedup_x10=6926，约692.6倍。CPU/TPU耗时计数均使用137.5MHz timer；TPU引擎为93.75MHz。
  按cycles折算CPU约6.583264s、TPU约9.504749ms，不能用引擎频率换算上述timer计数。
- 本轮CoreMark：11000轮、ticks=2058382221、137.5MHz，报告734.800/5.344每MHz，
  精确约734.800361453，CRC验证通过。文件coremark_20261113_234328.txt；
  两轮报告分数分别734.701/734.800。CAM_RECOVER1是主动停相机后正常恢复。
- 本轮raw seq855：captures/raw/raw_20261113_234251.png（1280x720）；
  preview：captures/eth_test/preview/preview_eth_test_001.png及.rgb（256x144），
  RGB110592字节、CRC32=d6397367，与index seq1537一致。
- COUNT limit_120=1与total=0交替只说明显示预测框变化；没有标注真值，不能声称识别正确。
  抓图与这些COUNT并非同帧，也不能仅凭异帧图片断言必为误检。

本轮独立归档（不混入首轮或改写旧归档）：
ethernet_work/results/977e4286_model_b_board_20261113/report.txt
ethernet_work/results/977e4286_model_b_board_20261113/manifest.json
ethernet_work/results/977e4286_model_b_board_20261113/user_log_excerpt.txt
对应文件副本在同目录artifacts/；发布目录新增BOARD_TEST_MODEL_B_20261113.txt作为补充记录。
应用ACK仍不是DDR整包读回CRC；本轮无识别准确率、长期稳定性、持续带宽或连续网页视频证据。

完整网口板测复现（由用户下载位流、操作板卡；本程序不自动上板）
1. 若还在PHY诊断串口miniterm，先按Ctrl+]退出；结束旧demo_host会话。
2. 下载上面ethernet_release_977e4286中的完整位流，替换独立7b诊断或旧588a。
3. 保持RJ45直连，等待Windows以太网重新显示1.0Gbps，然后执行下面--eth命令。
4. 等正式提示“链路已建立，现在按一次KEY0；收到新BOOT后才上传固件和模型。”，再按KEY0。
   “等待YNET握手”仅是等待提示，不代表握手已经成功。网络host无需COM9。
FPGA静态地址192.168.1.11，UDP8000，MAC02:50:41:4e:47:55。
PC的专用有线网卡可设为192.168.1.100/24，连接千兆网口；本程序不自动改变PC网络设置。
本版不响应ping/ICMP，不能用ping失败判断网口模块一定没工作。

Set-Location -LiteralPath "D:\riscv\ooo_riscv_ddr3\yolo_demo_build_io_full_2025 - ethernet"
python tools/demo_host.py --eth 192.168.1.11 --fw source_demo/fw/demo.bin --quiet --pack sim_work_20261112/full/models/fruit4_wood/model.bin --pack2 sim_work_20261112/full/models/traffic_sign10/model.bin

--fw模式按上述正式提示操作；初次握手缓存中的BOOT不会触发上传。
需要观察逐帧F检测日志时可去掉--quiet，上传协议与命令参数保持原实现。
不带--fw则使用内置固件、仅下发模型。
普通demo.bin为83684字节，SHA256：
f77633e85245bb3fe48cd6de364afe220c5b841a7eae1388467c7d9b19bf04c4
预期应用确认仍为BOOT_UART_OK、MODEL_OK slot=A/B、STREAM_START；名字沿用原固件。
YNET ACK仅表示可靠字节通道接受；上述应用ACK也不是DDR整包读回CRC。
运行中 c 跑CoreMark，s 做当前模型软件/TPU对拍，1/2切模型；检测结果可用--csv保存。
输入 r 将1280x720 RGB565相机原图保存到captures/raw/raw_YYYYMMDD_HHMMSS.png；
该固件抓图期间会暂停采集。旧成功提示提及_crop.png，但当前实现实际只写原图PNG。
输入 cap preview 1 保存256x144预处理图到captures/live/preview/preview_live_000.png及.rgb，
索引在captures/live/index.jsonl；这是按需抓图接口，不能宣称连续实时视频已经实现。
退出/崩溃后重开host时，旧会话可能仍占用：先按KEY0释放旧会话，握手成功后等正式提示
再按KEY0上传（可能需要两次按键）；重新配置/断电重启FPGA后也应重启host。
上传中KEY0或ACK超时会明确失败，不会把跨复位的半包继续接成完整上传。

本完整977e4286已有网口固件/模型接收、按需图像、两轮CoreMark，以及模型A/B实际推理
和最终HEAD_OUT对拍通过的实板证据；全部中间层未逐层对拍，真实物体识别准确率、
长期稳定性、持续网络带宽及连续网页视频仍未验证。
本次交付范围是网口固件/模型上传、检测结果和按需图像通道，不是连续网页视频系统。
