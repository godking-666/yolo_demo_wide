#!/bin/bash
# build.sh [out_dir] : 编译演示固件 + 启动程序,生成 TCM 初始化文件(tcm_even.hex / tcm_odd.hex)
# 依赖 riscv64-unknown-elf-gcc(或用 PREFIX=riscv-none-elf- 指定 xpack 工具链)
set -e
D=$(cd "$(dirname "$0")" && pwd); O=${1:-$D/../source_demo/fw}; P=${PREFIX:-riscv64-unknown-elf-}
mkdir -p $O
CF="$EXTRA -march=rv32i_zmmul_zifencei -mabi=ilp32 -O2 -Wall -Wextra -ffreestanding -fno-builtin -nostdlib -nostartfiles -msmall-data-limit=0 -fno-pic"
# CoreMark(同一位流跑分):被计时代码与独立跑分工程相同的编译选项;CPU 137.5 MHz,SYS_CYCLE 按 CPU 时钟计
CMI=${CM_ITER:-11000}
CMF="-march=rv32i_zmmul_zifencei -mabi=ilp32 -O3 -funroll-all-loops -finline-limit=1000 -fipa-pta -fno-common -ffreestanding -fno-builtin -nostdlib -msmall-data-limit=0 -fno-pic"
CMD="-DTOTAL_DATA_SIZE=2000 -DCLOCKS_PER_SEC=137500000 -DITERATIONS=$CMI -DPERFORMANCE_RUN=1 -Dmain=coremark_main"
for f in core_list_join core_main core_matrix core_state core_util core_portme ee_printf; do
  OPT=""; case $f in ee_printf|core_portme) OPT="-Os -fno-unroll-loops";; esac
  ${P}gcc $CMF $OPT $CMD "-DFLAGS_STR=\"-O3 -funroll-all-loops -finline-limit=1000 -fipa-pta -fno-common -march=rv32i_zmmul_zifencei\"" \
    "-DMEM_LOCATION=\"DDR3 + I/D cache (demo SoC, same bitstream as recognition, CPU 137.5 MHz)\"" -I$D/coremark -c $D/coremark/$f.c -o $O/cm_$f.o
done
${P}gcc $CF -DCM_ITER=$CMI -T $D/demo.ld $D/start.S $D/demo.c $D/swnet.c $O/cm_*.o -o $O/demo.elf -lgcc -Wl,--no-relax -Wl,-Map=$O/demo.map
${P}objcopy -O binary $O/demo.elf $O/demo.bin
python3 $D/lz_pack.py $O/demo.bin $O/payload.bin   # 固化进 TCM 的程序 LZ 压缩,boot.c 的 unpack 解压
(cd $O && ${P}gcc $CF -Os -Wl,-Ttext=0 -Wl,--no-relax $D/boot.S $D/boot.c -o boot.elf -lgcc)
${P}objcopy -O binary $O/boot.elf $O/boot.bin
python3 - "$O" <<'PY'
import struct, sys, os
o = sys.argv[1]
b = open(os.path.join(o, 'boot.bin'), 'rb').read(); b += b'\0' * ((-len(b)) % 8)
assert len(b) <= 65536 - 64, 'TCM 64KiB 放不下:%d' % len(b)
w = [struct.unpack_from('<I', b, i)[0] for i in range(0, len(b), 4)]
w += [0] * (65536 // 4 - len(w))
for name, bank in [('tcm_even', w[0::2]), ('tcm_odd', w[1::2])]:
    text = '\n'.join('%08x' % x for x in bank) + '\n'
    for extension in ['hex', 'dat']:
        open(os.path.join(o, name + '.' + extension), 'w').write(text)
print('demo.bin %d B, TCM 镜像 %d B / 65536' % (os.path.getsize(os.path.join(o, 'demo.bin')), len(b)))
PY
${P}size $O/demo.elf
