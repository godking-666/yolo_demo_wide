"""编译演示固件 v6(CPU 137.5 MHz,含 CoreMark;Windows / Linux 通用),生成 demo.bin 和 PDS 用的 TCM 初始化文件.

    python build.py                          # 输出到 ../build/(demo.bin、tcm_even.dat / tcm_odd.dat)
    python build.py --out build_sim --sim    # 仿真版(超时缩短 + 每帧打印 CRC)

工具链默认 D:/riscv/RISCV/xpack-riscv-none-elf-gcc-15.2.0-1/bin/riscv-none-elf-*,也可用 --prefix 指定(例如 riscv64-unknown-elf-)。
本包的 demo_v6.bin 与 CoreMark 成绩用的是 GCC 13.2.0(riscv64-unknown-elf-);换工具链编译结果和跑分会有差异。
不重跑 PDS 直接用:python ../../04_host/demo_host.py --port COMx --baud 921600 --pack model.bin --fw ../build/demo.bin
"""
import argparse
import os
import shutil
import struct
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
DEFAULT_PREFIX = 'D:/riscv/RISCV/xpack-riscv-none-elf-gcc-15.2.0-1/bin/riscv-none-elf-'


def find_prefix(p):
    cands = [p] if p else [DEFAULT_PREFIX, 'riscv-none-elf-', 'riscv64-unknown-elf-', 'riscv32-unknown-elf-']
    for c in cands:
        exe = c + 'gcc' + ('.exe' if os.name == 'nt' and not c.endswith('.exe') else '')
        if Path(exe).exists() or shutil.which(c + 'gcc'):
            return c
    sys.exit('找不到 RISC-V gcc,请用 --prefix 指定(试过:%s)' % cands)


def run(cmd, cwd):
    print('>', ' '.join(map(str, cmd)))
    r = subprocess.run([str(c) for c in cmd], cwd=cwd)
    if r.returncode:
        sys.exit(r.returncode)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default=str(HERE.parent / 'build'))
    ap.add_argument('--prefix', default=None)
    ap.add_argument('--sim', action='store_true')
    ap.add_argument('--sim-frames', type=int, default=2)
    ap.add_argument('--cm-iter', type=int, default=11000, help='串口命令 C 跑 CoreMark 的迭代次数(CPU 137.5 MHz 下约 15 秒)')
    a = ap.parse_args()
    P = find_prefix(a.prefix)
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    cf = ['-march=rv32i_zmmul_zifencei', '-mabi=ilp32', '-O2', '-Wall', '-Wextra', '-ffreestanding', '-fno-builtin',
          '-nostdlib', '-nostartfiles', '-msmall-data-limit=0', '-fno-pic']
    if a.sim:
        cf += ['-DSIM', '-DSIM_FRAMES=%du' % a.sim_frames]
    # CoreMark(同一位流跑分):被计时的基准代码 -O3 + 循环展开,与独立跑分工程相同;main 改名为 coremark_main
    cmf = ['-march=rv32i_zmmul_zifencei', '-mabi=ilp32', '-O3', '-funroll-all-loops', '-finline-limit=1000', '-fipa-pta', '-fno-common',
           '-ffreestanding', '-fno-builtin', '-nostdlib', '-msmall-data-limit=0', '-fno-pic',
           '-DTOTAL_DATA_SIZE=2000', '-DCLOCKS_PER_SEC=137500000', '-DITERATIONS=%d' % a.cm_iter, '-DPERFORMANCE_RUN=1',
           '-Dmain=coremark_main', '-DFLAGS_STR="-O3 -funroll-all-loops -finline-limit=1000 -fipa-pta -fno-common -march=rv32i_zmmul_zifencei"',
           '-DMEM_LOCATION="DDR3 + I/D cache (demo SoC, same bitstream as recognition, CPU 137.5 MHz)"', '-I', HERE / 'coremark']
    objs = []
    for f in ('core_list_join', 'core_main', 'core_matrix', 'core_portme', 'core_state', 'core_util', 'ee_printf'):   # 与 build.sh 的链接顺序相同
        opt = ['-Os', '-fno-unroll-loops'] if f in ('ee_printf', 'core_portme') else []   # 只在计时外打印结果,省 TCM
        run([P + 'gcc', *cmf, *opt, '-c', HERE / 'coremark' / (f + '.c'), '-o', out / ('cm_%s.o' % f)], out)
        objs.append(out / ('cm_%s.o' % f))
    run([P + 'gcc', *cf, '-DCM_ITER=%d' % a.cm_iter, '-T', HERE / 'demo.ld', HERE / 'start.S', HERE / 'demo.c', HERE / 'swnet.c', *objs,
         '-o', out / 'demo.elf', '-lgcc', '-Wl,--no-relax', '-Wl,-Map=' + str(out / 'demo.map')], out)
    run([P + 'objcopy', '-O', 'binary', out / 'demo.elf', out / 'demo.bin'], out)
    sys.path.insert(0, str(HERE)); import lz_pack           # 固化进 TCM 的程序 LZ 压缩,启动时 boot.c 的 unpack 解压到 DDR
    c = lz_pack.pack((out / 'demo.bin').read_bytes()); assert lz_pack.unpack(c) == (out / 'demo.bin').read_bytes()
    (out / 'payload.bin').write_bytes(c)
    run([P + 'gcc', *cf, '-Os', '-Wl,-Ttext=0', '-Wl,--no-relax', HERE / 'boot.S', HERE / 'boot.c', '-o', out / 'boot.elf', '-lgcc'], out)
    run([P + 'objcopy', '-O', 'binary', out / 'boot.elf', out / 'boot.bin'], out)
    b = (out / 'boot.bin').read_bytes()
    b += b'\0' * ((-len(b)) % 8)
    if len(b) > 65536 - 64:
        sys.exit('TCM 64 KiB 放不下:%d 字节' % len(b))
    w = [struct.unpack_from('<I', b, i)[0] for i in range(0, len(b), 4)]
    w += [0] * (65536 // 4 - len(w))              # 补满 64 KiB(每个 bank 8192 行),综合器不用猜未初始化部分
    for name, ws in (('tcm_even', w[0::2]), ('tcm_odd', w[1::2])):
        txt = '\n'.join('%08x' % x for x in ws) + '\n'
        (out / (name + '.dat')).write_text(txt)
        (out / (name + '.hex')).write_text(txt)
    print('demo.bin %d 字节, TCM 镜像 %d / 65536 字节 -> %s' % ((out / 'demo.bin').stat().st_size, len(b), out))
    print('位流里的 TCM 初值在 board_top_yolo_demo.v 的 INIT_EVEN / INIT_ODD 参数(默认就是这个目录)')


if __name__ == '__main__':
    main()
