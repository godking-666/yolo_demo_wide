"""AI 演示上位机:串口下发模型包、显示每帧检测结果、统计延迟/帧率(写报告用).

用法(先运行本程序,再按板子 KEY0 复位;或者板子已经在等模型时直接运行):
    python demo_host.py --port COM7 --pack D:/riscv/yolo_out/model_pack/model.bin
    python demo_host.py --port COM7 --pack A/model.bin --pack2 B/model.bin       # 两套权重,KEY1 或输入 2 切换
    python demo_host.py --port COM7 --pack model.bin --fw demo.bin                # 顺带下发新固件(不用重新生成位流)
    python demo_host.py --port COM7 --pack model.bin --stats 300 --csv run.csv    # 统计 300 帧后退出
    python demo_host.py --port COM7 --pack A/model.bin --quiet --web 8000         # 开网页(零售货架),浏览器打开 http://127.0.0.1:8000/ 和 /drive(驾驶辅助)

    python demo_host.py --port COM7 --pack model.bin --dataset D:/riscv/dataset --session s6   # 边演示边采数据

运行中可在终端输入(回车):
    1 / 2        切到模型 A / B
    cap <类别> <张数> [间隔秒]   采集预处理后的 256x144 全屏输入图到 --dataset/--session/<类别>/(全屏版)
                 例:cap background 5   cap cup 40 2
    key <类别> [张数]  按键采集:之后每按一次板上 KEY3 存一张到 <类别>(摆好物体、在 HDMI 裁剪框里确认位置再按)
                 张数省略 = 不限,直到 key off;例:key apple 40   key off
    s            纯 CPU 软件跑一遍同一网络(约 2 秒),打印 SWBENCH:CPU 周期 / TPU 周期 / 加速比 / 与 TPU 结果是否逐字节一致
    t            切换防撕裂显示(无撕裂但约 15 fps;默认 30 fps)
    f            开 / 关帧间平滑(默认开:最近 3 帧里出现 2 帧才显示;关掉看原始检测,画面顶行显示 raw)
    a <文件>     在线把新模型包下发到槽 A(0.56 MB 约 6 秒 @921600),下发完自动切过去
    b <文件>     同上,槽 B
    q            退出

协议(与 demo.c / boot.c 对应):
    固件提示 "MODEL? slot=A|B" 时发 "YPK1" + 长度(u32 LE) + 数据 + CRC32(u32 LE)
    启动程序打印 "BOOT" 后 1 秒内发 "YFW1" + 长度 + 固件 + CRC32 可替换内置固件
    每帧一行:F<n> seq= tpu_us= pp_us= work_us= fps10= n= [类别 p=置信度 box=x0,y0,x1,y1] ...
        work_us = 拿到相机帧 -> 预处理 -> TPU -> 解码完成 的处理延迟(不含等相机)
    发 'D':固件在下一帧打印 IMG_BEGIN,随后 "YIMG" + 长度 + 256x144x3 RGB + CRC32,再打印 IMG_DONE
    发 'R'(终端命令 r):固件把下一帧完整的 1280x720 相机原图(RGB565)用 BLOB 发回,约 20 秒;
        存为 <dataset>/raw/raw_<时间>.png(原图)和 raw_<时间>_crop.png(画出模型看到的中央 640x640 区域)
本副本用于 CPU 137.5 MHz / 外设 93.75 MHz,串口保持 921600。
需要:pip install pyserial
"""
import argparse
import json
import queue
import re
import struct
import sys
import threading
import time
import zlib
from pathlib import Path

try:
    import serial
except ImportError:
    serial = None

from ethernet_transport import EthernetSerial, EthernetError
TransportError = (OSError, serial.SerialException) if serial else (OSError,)


def frame(magic, data):
    return magic + struct.pack('<I', len(data)) + data + struct.pack('<I', zlib.crc32(data) & 0xffffffff)


CPU_HZ = 137_500_000
PERIPH_HZ = 93_750_000
IMG_W, IMG_H = 256, 144   # 全屏版位流:预处理输出 256x144(整个 1280x720 画面按 5:1)
PACK_IMG = 128            # 模型包仍按 128x128 训练/导出(全卷积,固件加载时换算到 256x144)


def swbench_times(line):
    """Return CPU/TPU wall time in ms and speedup, honoring firmware units.

    Legacy tpu_cycles counts run_net SYS_CYCLE ticks, not T_CYC engine ticks.
    The 140 MHz firmware emits direct us values and explicit clock metadata.
    """
    fields = {key: int(value) for key, value in re.findall(r'(\w+)=(\d+)', line)}
    if 'cpu_cycles' not in fields or not fields.get('tpu_cycles'):
        return None
    cpu_hz = fields.get('cpu_hz', CPU_HZ)
    tpu_hz = fields.get('tpu_hz', CPU_HZ)
    if not cpu_hz or not tpu_hz:
        return None
    cpu_ms = (fields['cpu_us'] / 1000.0 if 'cpu_us' in fields
              else fields['cpu_cycles'] * 1000.0 / cpu_hz)
    tpu_ms = (fields['tpu_us'] / 1000.0 if 'tpu_us' in fields
              else fields['tpu_cycles'] * 1000.0 / tpu_hz)
    if not tpu_ms:
        return None
    return cpu_ms, tpu_ms, cpu_ms / tpu_ms


def write_png(path, rgb, w=IMG_W, h=IMG_H):
    raw = b''.join(b'\x00' + rgb[y * w * 3:(y + 1) * w * 3] for y in range(h))

    def chunk(tag, data):
        return struct.pack('>I', len(data)) + tag + data + struct.pack('>I', zlib.crc32(tag + data) & 0xffffffff)
    Path(path).write_bytes(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0)) +
                           chunk(b'IDAT', zlib.compress(raw, 6)) + chunk(b'IEND', b''))




def save_raw(dataset, data, w=1280, h=720):
    """RGB565 小端 -> PNG(全屏版:模型看整个画面,不再另存裁剪框图)"""
    out = Path(dataset) / 'raw'
    out.mkdir(parents=True, exist_ok=True)
    stem = out / ('raw_' + time.strftime('%Y%m%d_%H%M%S'))
    try:
        import numpy as np
        v = np.frombuffer(data, '<u2').reshape(h, w).astype(np.uint16)
        r = ((v >> 11) & 31); g = ((v >> 5) & 63); b = v & 31
        rgb = np.stack([(r << 3) | (r >> 2), (g << 2) | (g >> 4), (b << 3) | (b >> 2)], -1).astype(np.uint8)
        write_png(str(stem) + '.png', rgb.tobytes(), w, h)
    except ImportError:                                      # 没有 numpy:逐像素转换(慢几秒)
        px = struct.unpack('<%dH' % (w * h), data)
        rgb = bytearray(w * h * 3)
        for i, v in enumerate(px):
            r, g, b = (v >> 11) & 31, (v >> 5) & 63, v & 31
            rgb[3 * i:3 * i + 3] = bytes(((r << 3) | (r >> 2), (g << 2) | (g >> 4), (b << 3) | (b >> 2)))
        write_png(str(stem) + '.png', bytes(rgb), w, h)
    return str(stem) + '.png'


def check_pack(b, name):
    if len(b) < 48 or b[:4] != b'YTPU':
        sys.exit('%s 不是模型包(应以 YTPU 开头,由 tools/yolo_tpu/export.py 生成)' % name)
    nl, ncls = struct.unpack_from('<II', b, 8)
    img = struct.unpack_from('<I', b, 24)[0]
    if img != PACK_IMG:
        sys.exit('%s 是 %dx%d 输入的模型,全屏版固件要 %dx%d 导出的模型包(加载时换算到 %dx%d)' % (name, img, img, PACK_IMG, PACK_IMG, IMG_W, IMG_H))
    names = [b[48 + 24 + 16 * i:48 + 24 + 16 * (i + 1)].split(b'\0')[0].decode() for i in range(ncls)]
    print('[host] %s: %d 字节, %d 层, 类别 %s' % (name, len(b), nl, names))
    return b


FRAME_RE = re.compile(r'^F(\d+) seq=(\d+) tpu_us=(\d+) pp_us=(\d+) work_us=(\d+) fps10=(\d+) n=(\d+)(.*)$')
DET_RE = re.compile(r'\[(\S+) p=(\d+) box=(-?\d+),(-?\d+),(-?\d+),(-?\d+)\]')


class Stats:
    def __init__(self):
        self.rows = []

    def add(self, m):
        f, seq, tpu, pp, work, fps10, n, rest = m.groups()
        dets = DET_RE.findall(rest)
        self.rows.append(dict(frame=int(f), seq=int(seq), tpu_us=int(tpu), pp_us=int(pp), work_us=int(work),
                              fps=int(fps10) / 10.0, n=int(n), top=dets[0][0] if dets else '', p=int(dets[0][1]) if dets else 0))

    def summary(self):
        r = self.rows[2:] if len(self.rows) > 4 else self.rows        # 去掉刚起流的头两帧
        if not r:
            return '没有帧数据'
        def st(k):
            v = sorted(x[k] for x in r)
            return '均值 %.2f  最小 %.2f  最大 %.2f  中位 %.2f' % (sum(v) / len(v), v[0], v[-1], v[len(v) // 2])
        cls = {}
        for x in r:
            cls[x['top'] or '(无)'] = cls.get(x['top'] or '(无)', 0) + 1
        return ('帧数 %d\n  TPU 推理(ms)   %s\n  预处理(ms)     %s\n  单帧处理(ms)   %s\n  帧率(fps)      %s\n  首选类别分布   %s'
                % (len(r), st('tpu_ms'), st('pp_ms'), st('work_ms'), st('fps'), cls))

    def finalize(self):
        for x in self.rows:
            x['tpu_ms'] = x['tpu_us'] / 1000.0
            x['pp_ms'] = x['pp_us'] / 1000.0
            x['work_ms'] = x['work_us'] / 1000.0


def main():
    ap = argparse.ArgumentParser()
    transport = ap.add_mutually_exclusive_group(required=True)
    transport.add_argument('--port', help='串口，例如 COM9')
    transport.add_argument('--eth', help='网口版 FPGA 静态 IPv4，例如 192.168.1.11')
    ap.add_argument('--net-port', type=int, default=8000, help='FPGA UDP 端口，默认8000')
    ap.add_argument('--baud', type=int, default=921600, help='与位流 UART_BAUD 一致;旧 115200 位流用 --baud 115200')
    ap.add_argument('--pack', required=True, help='模型包 A(model.bin)')
    ap.add_argument('--pack2', help='模型包 B(可选)')
    ap.add_argument('--fw', help='可选:新固件 demo.bin(启动程序 BOOT 后 1 秒内下发)')
    ap.add_argument('--stats', type=int, default=0, help='统计 N 帧后打印汇总并退出')
    ap.add_argument('--csv', help='把每帧数据写到 CSV')
    ap.add_argument('--quiet', action='store_true', help='只打印汇总,不逐帧打印')
    ap.add_argument('--dataset', default=str(Path(__file__).resolve().parent.parent / 'captures'), help='cap 命令的保存根目录(默认本副本 captures)')
    ap.add_argument('--rawlog', help='把板子发回的每一行(含每帧检测结果)加主机时间存到这个文件;--quiet 时也照存,用来离线调跟踪参数')
    ap.add_argument('--web', type=int, default=0, help='开网页后台的端口(如 8000);浏览器打开 http://127.0.0.1:8000/ 看零售货架页面')
    ap.add_argument('--web-host', default='127.0.0.1', help='0.0.0.0 = 允许局域网内其他设备访问网页')
    ap.add_argument('--session', default='live', help='cap 命令的场景名(同一场地/光照用同一个名字)')
    a = ap.parse_args()

    packs = {'A': check_pack(Path(a.pack).read_bytes(), a.pack)}
    if a.pack2:
        packs['B'] = check_pack(Path(a.pack2).read_bytes(), a.pack2)
    fw = Path(a.fw).read_bytes() if a.fw else None

    if a.eth:
        ser = EthernetSerial(a.eth, a.net_port, timeout=0.05)
        print('[host] 网口 %s:%d;等待YNET握手。链路建立后按KEY0可上传固件；本模式不打开串口。' % (a.eth, a.net_port))
    else:
        if serial is None:
            ap.error('串口模式需要 pyserial: pip install pyserial')
        ser = serial.Serial(a.port, a.baud, timeout=0.05)
        print('[host] 打开 %s @%d;等待板子(没反应就按 KEY0 复位)' % (a.port, a.baud))
    net_generation = 0
    # The first handshake may replay BOOT from before link negotiation finished.
    # Firmware upload requires a fresh KEY0 epoch after the host is connected.
    net_upload_armed = not (a.eth and fw is not None)

    def send_bytes(data):
        if a.eth:
            return ser.write(data, expected_generation=net_generation)
        return ser.write(data)

    cmds = queue.Queue()

    def stdin_reader():
        for line in sys.stdin:
            cmds.put(line.strip())
    threading.Thread(target=stdin_reader, daemon=True).start()

    stats = Stats()
    rawlog = open(a.rawlog, 'w', encoding='utf-8') if a.rawlog else None
    t_raw0 = time.time()
    web = None
    if a.web:
        from web_demo import WebDemo       # 同目录 web_demo.py + web/
        web = WebDemo('board')
        web.start(a.web, a.web_host)
        web.send_cmd = cmds.put            # 网页上的"切换模型"按钮 = 终端输入 1 / 2
    boot_phase = True                # 板子刚启动(还没出帧):按提示下发 --pack / --pack2
    buf = b''
    pending = {}                     # 在线下发:槽 -> 数据
    cap = None                       # 采集状态
    keycap = None                    # 按键采集:{'label', 'left'(None=不限)}
    img_mode = False
    img_seq = 0
    img_from_key = False             # 下一张 YIMG 是板上 KEY3 触发的
    blob_name = None                 # 诊断数据块(固件 send_blob)
    diag_dir = Path('diag') / time.strftime('%Y%m%d_%H%M%S')
    t_last = time.time()
    cm_log = None                    # CoreMark 输出(c 命令),跑完存到 coremark_时间.txt
    try:
        while True:
            # ---- 终端命令
            while not cmds.empty():
                c = cmds.get()
                if c == 'q':
                    raise KeyboardInterrupt
                if c in ('1', '2'):
                    send_bytes(c.encode())
                elif c == 's':
                    send_bytes(b'S'); print('[host] 软件基准:板子下一帧后用 CPU 跑整网,约 2~3 秒')
                elif c == 't':
                    send_bytes(b'T')
                elif c == 'f':
                    send_bytes(b'F')
                elif c == 'cam':
                    send_bytes(b'K')
                elif c.startswith('hts '):
                    try:
                        v = int(c.split()[1], 0)
                        send_bytes(b'H' + struct.pack('<H', v))
                        print('[host] 设相机 HTS=%d(帧率约正比于 1/HTS;画面出错就调大)' % v)
                    except (IndexError, ValueError):
                        print('[host] 用法:hts <行总长>,例如 hts 1600')
                elif c == 'c':
                    send_bytes(b'C'); cm_log = []
                    print('[host] CoreMark:在当前位流上跑分(CPU 137.5 MHz,约 15 秒,期间相机暂停),跑完自动回到识别')
                elif c == 'r':
                    send_bytes(b'R')
                    print('[host] 请求相机原图 1280x720(RGB565 1.8 MB)，期间相机采集会暂停；传输时间以实测为准。')
                elif c[:2] in ('a ', 'b '):
                    sl = 'A' if c[0] == 'a' else 'B'
                    try:
                        pending[sl] = check_pack(Path(c[2:].strip()).read_bytes(), c[2:].strip())
                        send_bytes(b'M' if sl == 'A' else b'N')
                    except OSError as e:
                        print('[host] 读文件失败:', e)
                elif c.startswith('cap '):
                    p = c.split()
                    try:
                        cap = dict(label=p[1].lower(), left=int(p[2]) if len(p) > 2 else 1,
                                   interval=float(p[3]) if len(p) > 3 else 2.0, next=time.time() + 1.0, wait=False)
                        print('[host] 采集 %s x%d,间隔 %.1f 秒 -> %s/%s/%s' % (cap['label'], cap['left'], cap['interval'],
                              a.dataset, a.session, cap['label']))
                    except (IndexError, ValueError):
                        print('[host] 用法:cap <类别> <张数> [间隔秒]')
                elif c == 'key off' or c == 'key':
                    keycap = None; print('[host] 按键采集已关闭')
                elif c.startswith('key '):
                    p = c.split()
                    try:
                        keycap = dict(label=p[1].lower(), left=int(p[2]) if len(p) > 2 else None)
                        print('[host] 按键采集 %s%s -> %s/%s/%s:摆好物体后按板上 KEY3' % (
                              keycap['label'], '' if keycap['left'] is None else ' x%d' % keycap['left'],
                              a.dataset, a.session, keycap['label']))
                    except (IndexError, ValueError):
                        print('[host] 用法:key <类别> [张数]   或 key off')
                elif c:
                    print('[host] 命令:1 / 2 / a <文件> / b <文件> / cap <类别> <张数> [间隔] / key <类别> [张数] / key off / s / t / f / cam(相机时序) / hts <N>(调相机帧率) / r(相机原图) / c(CoreMark 跑分) / q')
            if cap and not cap['wait'] and time.time() >= cap['next']:
                send_bytes(b'D'); cap['wait'] = True; cap['t'] = time.time()
            if cap and cap['wait'] and time.time() - cap['t'] > 15:
                print('[host] 采集超时,放弃'); cap = None
            # ---- 串口
            try:
                d = ser.read(4096)
            except TransportError as e:
                print('[host] 传输断开:', e)
                break
            if a.eth and ser.last_read_generation != net_generation:
                was_connected = net_generation != 0
                net_generation = ser.last_read_generation
                buf = b''; img_mode = False; blob_name = None; boot_phase = True
                pending.clear(); cap = None; img_from_key = False; cm_log = None
                if fw is not None:
                    net_upload_armed = was_connected
                print('[host] YNET已连接，FPGA epoch=%d；已清理上一轮接收状态。' % ser.epoch)
                if not net_upload_armed:
                    print('[host] 链路已建立，现在按一次KEY0；收到新BOOT后才上传固件和模型。')
            if not d:
                continue
            buf += d
            while True:
                if blob_name:
                    k = buf.find(b'YBLB')
                    if k < 0 or len(buf) < k + 8:
                        break
                    n = struct.unpack_from('<I', buf, k + 4)[0]
                    if len(buf) < k + 12 + n:
                        break
                    data = buf[k + 8:k + 8 + n]
                    crc = struct.unpack_from('<I', buf, k + 8 + n)[0]
                    buf = buf[k + 12 + n:]
                    ok = (zlib.crc32(data) & 0xffffffff) == crc
                    if blob_name.startswith('raw_rgb565') and n == 1280 * 720 * 2:
                        if ok:
                            print('[host] 相机原图已保存:', save_raw(a.dataset, data), '(另有 _crop.png 画出了模型看到的区域)')
                        else:
                            print('[host] 相机原图 CRC 错,丢弃;再输入一次 r')
                        blob_name = None
                        continue
                    diag_dir.mkdir(parents=True, exist_ok=True)
                    (diag_dir / (blob_name + '.bin')).write_bytes(data)
                    print('[host] 诊断数据 %s %d 字节 %s -> %s' % (blob_name, n,
                          'CRC OK' if ok else 'CRC 错', diag_dir / (blob_name + '.bin')))
                    blob_name = None
                    continue
                if img_mode:
                    k = buf.find(b'YIMG')
                    if k < 0 or len(buf) < k + 8:
                        break
                    n = struct.unpack_from('<I', buf, k + 4)[0]
                    if len(buf) < k + 8 + n + 4:
                        break
                    rgb = buf[k + 8:k + 8 + n]
                    crc = struct.unpack_from('<I', buf, k + 8 + n)[0]
                    buf = buf[k + 12 + n:]
                    img_mode = False
                    def save_img(label):
                        folder = Path(a.dataset) / a.session / label
                        folder.mkdir(parents=True, exist_ok=True)
                        no = len(list(folder.glob('*.rgb')))
                        stem = '%s_%s_%03d' % (label, a.session, no)
                        (folder / (stem + '.rgb')).write_bytes(rgb)
                        write_png(folder / (stem + '.png'), rgb)
                        rec = dict(file='%s/%s.rgb' % (label, stem), label=label, session=a.session,
                                   seq=img_seq, crc32='%08x' % crc, time=time.strftime('%Y-%m-%d %H:%M:%S'))
                        with (Path(a.dataset) / a.session / 'index.jsonl').open('a', encoding='utf-8') as f:
                            f.write(json.dumps(rec, ensure_ascii=False) + '\n')
                        return stem
                    from_key = img_from_key
                    img_from_key = False
                    if (zlib.crc32(rgb) & 0xffffffff) != crc or n != IMG_W * IMG_H * 3:
                        print('[host] 图像 CRC 错,丢弃' + ('(按键采集:请再按一次 KEY3)' if from_key else ''))
                    elif from_key:
                        if keycap is None:
                            print('[host] 收到 KEY3 图像,但没设类别,已丢弃。先输入 key <类别>')
                        else:
                            stem = save_img(keycap['label'])
                            if keycap['left'] is None:
                                print('[host] 按键采到 %s' % stem)
                            else:
                                keycap['left'] -= 1
                                print('[host] 按键采到 %s(还剩 %d 张)' % (stem, keycap['left']))
                                if keycap['left'] <= 0:
                                    print('[host] 按键采集完成,已关闭'); keycap = None
                    elif cap:
                        stem = save_img(cap['label'])
                        cap['left'] -= 1
                        print('[host] 采到 %s(还剩 %d 张,挪一下物体)' % (stem, cap['left']))
                        if cap['left'] <= 0:
                            print('[host] 采集完成'); cap = None
                        else:
                            cap['wait'] = False; cap['next'] = time.time() + cap['interval']
                    continue
                if b'\n' not in buf:
                    break
                raw, buf = buf.split(b'\n', 1)
                line = raw.decode('utf-8', 'replace').strip('\r .')
                if not line:
                    continue
                if rawlog:
                    rawlog.write('%.3f %s\n' % (time.time() - t_raw0, line))
                if web:
                    web.on_line(line)          # 帧数据 + SWITCH_PACK(切模型)
                m = FRAME_RE.match(line)
                if m:
                    boot_phase = False
                    stats.add(m)
                    if not a.quiet:
                        now = time.time()
                        print('%s   (主机间隔 %.0f ms)' % (line, (now - t_last) * 1000))
                        t_last = now
                    if a.stats and len(stats.rows) >= a.stats:
                        raise KeyboardInterrupt
                    continue
                if line.startswith('BLOB_BEGIN'):
                    blob_name = line.split()[1] if len(line.split()) > 1 else 'blob'
                    continue
                if line == 'BLOB_DONE':
                    continue
                if line.startswith('KEY_CAP'):
                    img_from_key = True
                    if keycap is None:
                        print('[board]', line, '(没设类别:先输入 key <类别>)')
                    continue
                if line.startswith('IMG_BEGIN'):
                    img_mode = True
                    mm = re.search(r'seq=(\d+)', line)
                    img_seq = int(mm.group(1)) if mm else 0
                    continue
                if line == 'IMG_DONE':
                    continue
                if a.quiet and line.startswith('COUNT'):   # --quiet 时不刷计数行(网页照常收到)
                    continue
                print('[board]', line)
                if line.startswith('COREMARK_BEGIN'):
                    cm_log = []
                if cm_log is not None:
                    cm_log.append(line)
                    if line.startswith('COREMARK_RESULT'):
                        mm = re.search(r'coremark=([\d.]+) coremark_per_mhz=([\d.]+) core_clk_hz=(\d+)', line)
                        if mm:
                            print('[host] CoreMark %s(%s CoreMark/MHz @%.2f MHz),与识别演示同一位流' % (mm.group(1), mm.group(2), int(mm.group(3)) / 1e6))
                    if line == 'COREMARK_END':
                        fn = 'coremark_%s.txt' % time.strftime('%Y%m%d_%H%M%S')
                        Path(fn).write_text('\n'.join(cm_log) + '\n', encoding='utf-8')
                        print('[host] CoreMark 输出已存到', fn); cm_log = None
                if line.startswith('SWBENCH'):
                    timing = swbench_times(line)
                    if timing is not None:
                        print('[host] CPU 软件 %.1f ms  vs  TPU %.2f ms  ->  加速 %.0f 倍' % timing)
                if line == 'BOOT' or line.startswith('YOLO_DEMO'):
                    boot_phase = True
                if (line == 'BOOT' and a.eth and fw is not None and
                        (b'BOOT_BUILTIN' in buf or b'YOLO_DEMO' in buf)):
                    net_upload_armed = False
                    print('[host] 收到的是已过上传窗口的BOOT缓存，请按KEY0重新启动。')
                if line == 'BOOT' and fw is not None and net_upload_armed:
                    send_bytes(frame(b'YFW1', fw)); print('[host] 已下发固件 %d 字节' % len(fw))
                mm = re.match(r'MODEL\? slot=([AB])', line)
                if mm:
                    sl = mm.group(1)
                    data = pending.pop(sl, None)
                    if data is None and boot_phase and net_upload_armed:
                        data = packs.get(sl)
                    if data is not None:
                        if a.eth:
                            print('[host] 网口下发模型包 %s:%d 字节 ...' % (sl, len(data)))
                        else:
                            print('[host] 下发模型包 %s:%d 字节,预计 %.0f 秒 ...' % (sl, len(data), len(data) * 10 / a.baud))
                        send_bytes(frame(b'YPK1', data))
                        ser.flush()
                        packs[sl] = data
    except KeyboardInterrupt:
        pass
    except TransportError as e:
        print('[host] 传输失败:', e)
        print('[host] 本次上传未确认成功；按KEY0后重新运行，勿把主机ACK当成DDR读回校验。')
    finally:
        ser.close()
    if rawlog:
        rawlog.close(); print('[host] 原始记录已存到', a.rawlog)
    stats.finalize()
    print('\n==== 统计 ====')
    print(stats.summary())
    if a.csv and stats.rows:
        import csv
        with open(a.csv, 'w', newline='', encoding='utf-8') as f:
            w = csv.DictWriter(f, fieldnames=list(stats.rows[0].keys()))
            w.writeheader(); w.writerows(stats.rows)
        print('已写', a.csv)


if __name__ == '__main__':
    main()
