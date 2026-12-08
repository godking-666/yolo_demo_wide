#!/bin/bash
# 一次完整的整机仿真:真实模型 + 一张板上实拍图 -> 相机 -> 预处理 -> TPU -> 解码,打印每帧识别结果
#   ./run_demo_sim.sh <model.bin> <256x144 .rgb 全画面图> [帧数]
# DDR 写延迟和相机像素时钟按板上实测校准(+DDR_WLAT=14 +CAM96),TPU 周期与板上相差约 0.3%
# 需要:verilator、riscv64-unknown-elf-gcc、python3 + numpy(+torch 不需要)
set -e
cd "$(dirname "$0")"
PACK=${1:-../models/fruit4_full_wide/model.bin}; IMG=${2:-sample_full.rgb}; NF=${3:-2}
[ -x obj_demo/Vtb_demo ] || ./build_tb.sh
rm -rf run && mkdir -p run
EXTRA="-DSIM -DSIM_FRAMES=$NF" ../sw/build.sh run/fw > run/fw_build.log
cp run/fw/tcm_even.hex run/fw/tcm_odd.hex run/
python3 make_ddr.py --pack "$PACK" --image "$IMG" --out run/preload.hex --halt 0
python3 make_cam.py --rgb "$IMG" --out run/cam_frame.hex
cd run && ../obj_demo/Vtb_demo +DDRINIT=preload.hex +CAM +CAM96 +DDR_WLAT=14 +MAXCYC=120000000 +VIDDUMP > sim.log 2>&1 || true
strings sim.log | grep -E "BOOT|PACK|SELFTEST|^F[0-9]|COUNT|END" 
python3 - <<'PY'
from PIL import Image
L=open('vid_last.ppm').read().split(); Image.frombytes('RGB',(1280,720),bytes(map(int,L[4:]))).save('hdmi_last_frame.png'); print('HDMI 输出最后一帧 -> run/hdmi_last_frame.png')
PY
