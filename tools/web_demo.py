"""演示网页后台:把板子每帧的检测结果变成网页(智能零售货架).

不改硬件、不改固件:数据仍走串口 -> demo_host.py -> 本模块 -> 浏览器。只用 Python 标准库。

用法 1(接板子,由 demo_host.py 带起来):
    python demo_host.py --port COM9 --pack A/model.bin --pack2 B/model.bin --quiet --web 8000
    浏览器打开 http://127.0.0.1:8000/(零售货架)  http://127.0.0.1:8000/drive(驾驶辅助)

用法 2(不接板子,先看页面 / 排练):
    python web_demo.py --sim                      # 模拟一个货架:有人拿走、放回、手遮挡、偶发误检
    python web_demo.py --replay run.log           # 回放保存下来的 F 行(demo_host 不加 --quiet 时的输出)

防误判(Shelf 类):
    每帧统计各类水果个数 -> 取最近 window 秒内出现最多的个数(众数)作为"这一次检查看到的个数"
    每 check_interval 秒检查一次;看到的个数与已确认个数不同,且连续 confirm_checks 次都是同一个新值,才改库存、记流水。
    所以单帧漏检 / 多检、手短暂遮挡(< check_interval * confirm_checks 秒)都不会改金额。
驾驶辅助(Drive 类):
    某类标志在最近 window 秒的帧里出现比例 >= on_ratio 才算"识别到"(挡掉单帧误检);比例 <= off_ratio 才算离开(挡掉单帧漏检)。
    限速值保持到下一块限速牌;其他标志离开视野后提示再保留 hold_s 秒。车速是网页上的滑块(模拟),板子不测车速。
价格、名称、参数在 web/retail_config.json 里改,改完点页面上的"重新盘点"或重启即可生效。
"""
import argparse
import json
import random
import re
import threading
import time
from collections import Counter, deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

WEB_DIR = Path(__file__).resolve().parent / 'web'
FRAME_RE = re.compile(r'^F(\d+) seq=(\d+) tpu_us=(\d+) pp_us=(\d+) work_us=(\d+) fps10=(\d+) n=(\d+)(.*)$')
DET_RE = re.compile(r'\[(\S+) p=(\d+) box=(-?\d+),(-?\d+),(-?\d+),(-?\d+)\]')
IMG_W, IMG_H = 256, 144

DEFAULT_CFG = {
    'items': [
        {'cls': 'apple', 'name': '苹果', 'price': 3.0, 'color': '#d8262c'},
        {'cls': 'banana', 'name': '香蕉', 'price': 2.0, 'color': '#e2b100'},
        {'cls': 'orange', 'name': '橙子', 'price': 2.5, 'color': '#f07d12'},
        {'cls': 'pitaya', 'name': '火龙果', 'price': 8.0, 'color': '#c2187a'},
    ],
    'window_s': 1.0,          # 取最近多少秒的帧求众数
    'check_interval_s': 0.5,  # 多久检查一次
    'confirm_checks': 3,      # 连续多少次检查一致才改库存
    'min_conf': 60,           # 置信度低于它的框不计数(百分数)
}


def load_cfg():
    p = WEB_DIR / 'retail_config.json'
    cfg = json.loads(json.dumps(DEFAULT_CFG))
    if p.exists():
        try:
            cfg.update(json.loads(p.read_text(encoding='utf-8')))
        except (ValueError, OSError) as e:
            print('[web] retail_config.json 读取失败,用默认值:', e)
    else:
        try:
            p.write_text(json.dumps(DEFAULT_CFG, ensure_ascii=False, indent=2), encoding='utf-8')
        except OSError:
            pass
    return cfg


class Shelf:
    """货架库存 + 防误判。金额内部用"分"(整数)."""

    def __init__(self, cfg):
        self.apply(cfg)

    def apply(self, cfg):
        self.cfg = cfg
        self.items = cfg['items']
        self.cls = [it['cls'] for it in self.items]
        self.price = {it['cls']: int(round(float(it['price']) * 100)) for it in self.items}
        self.name = {it['cls']: it['name'] for it in self.items}
        self.reset()

    def reset(self):
        self.win = deque()                 # (t, {cls: 个数})
        self.last_check = 0.0
        self.count = None                  # 已确认个数;None = 还在盘点
        self.base = None                   # 盘点时的个数(补货会抬高)
        self.seen = {c: 0 for c in self.cls}
        self.pend = {c: None for c in self.cls}      # [目标个数, 已连续次数]
        self.init_streak = 0
        self.init_last = None
        self.events = deque(maxlen=60)
        self.event_id = 0
        self.paused = False                # 板子切到别的模型时暂停,免得把"看不到水果"当成全被拿走

    def pause(self):
        self.paused = True
        self.win.clear()
        self.pend = {c: None for c in self.cls}

    def total(self, cnt=None):
        cnt = self.count if cnt is None else cnt
        return sum(cnt[c] * self.price[c] for c in self.cls) if cnt else 0

    def _event(self, kind, **kw):
        self.event_id += 1
        self.events.appendleft(dict(id=self.event_id, time=time.strftime('%H:%M:%S'), kind=kind, **kw))

    def on_frame(self, t, dets):
        cnt = Counter(d['cls'] for d in dets if d['p'] >= self.cfg['min_conf'] and d['cls'] in self.price)
        if self.paused:
            if not cnt:
                return
            self.paused = False                              # 又看到水果了:从头攒一个窗口再判断
        self.win.append((t, cnt))
        while self.win and t - self.win[0][0] > self.cfg['window_s']:
            self.win.popleft()
        if t - self.last_check < self.cfg['check_interval_s'] or len(self.win) < 5:
            return
        self.last_check = t
        need = self.cfg['confirm_checks']
        for c in self.cls:
            votes = Counter(w[c] for _, w in self.win).most_common()
            best = votes[0][0]
            cur = self.count[c] if self.count else None
            if cur is not None and any(v == cur and k == votes[0][1] for v, k in votes):
                best = cur                                   # 票数打平:维持现状
            self.seen[c] = best
        if self.count is None:                               # 盘点:连续 need 次完全一致才定下来
            snap = dict(self.seen)
            self.init_streak = self.init_streak + 1 if snap == self.init_last else 1
            self.init_last = snap
            if self.init_streak >= need:
                self.count = snap
                self.base = dict(snap)
                self._event('init', n=sum(snap.values()), total=self.total())
            return
        for c in self.cls:
            s, cur = self.seen[c], self.count[c]
            if s == cur:
                self.pend[c] = None
                continue
            if self.pend[c] and self.pend[c][0] == s:
                self.pend[c][1] += 1
            else:
                self.pend[c] = [s, 1]
            if self.pend[c][1] >= need:
                self.count[c] = s
                self.pend[c] = None
                d = s - cur
                if s > self.base[c]:
                    self.base[c] = s
                self._event('put' if d > 0 else 'take', cls=c, name=self.name[c], n=abs(d),
                            amount=d * self.price[c], total=self.total())

    def state(self):
        need = self.cfg['confirm_checks']
        rows = []
        for it in self.items:
            c = it['cls']
            p = self.pend[c]
            rows.append(dict(cls=c, name=it['name'], color=it.get('color', '#888'), price=self.price[c],
                             count=self.count[c] if self.count else None, seen=self.seen[c],
                             taken=max(0, self.base[c] - self.count[c]) if self.count else 0,
                             pending=dict(target=p[0], streak=p[1], need=need) if p else None))
        taken_n = sum(r['taken'] for r in rows)
        taken_v = sum(r['taken'] * r['price'] for r in rows)
        return dict(ready=self.count is not None, paused=self.paused, init=dict(streak=self.init_streak, need=need),
                    items=rows, total=self.total(), taken_n=taken_n, taken_value=taken_v,
                    events=list(self.events),
                    rule=dict(window_s=self.cfg['window_s'], check_interval_s=self.cfg['check_interval_s'],
                              confirm_checks=need,
                              hold_s=round(self.cfg['check_interval_s'] * need, 2)))


SIGNS = {'stop': '停车让行', 'no_entry': '禁止驶入', 'crosswalk': '人行横道',
         'turn_left': '向左转弯', 'turn_right': '向右转弯'}
SIGNS.update({'limit_%d' % v: '限速 %d' % v for v in (20, 40, 60, 80, 120)})
DRIVE_CFG = {'window_s': 0.4, 'on_ratio': 0.7, 'off_ratio': 0.2, 'hold_s': 2.0, 'min_conf': 60}


class Drive:
    """交通标志 -> 驾驶提示,带防误判."""

    def __init__(self, cfg=None):
        self.cfg = dict(DRIVE_CFG, **(cfg or {}))
        self.reset()

    def reset(self):
        self.win = deque()                 # (t, {出现的类别})
        self.first = {}                    # 类别 -> 这一次最早看到的时刻
        self.active = {}                   # 类别 -> dict(since, latency_ms, gone)
        self.limit = None
        self.events = deque(maxlen=40)
        self.event_id = 0

    def on_frame(self, t, dets):
        cfg = self.cfg
        seen = {d['cls'] for d in dets if d['p'] >= cfg['min_conf'] and d['cls'] in SIGNS}
        self.win.append((t, seen))
        while self.win and t - self.win[0][0] > cfg['window_s']:
            self.win.popleft()
        n = len(self.win)
        hits = Counter(c for _, s in self.win for c in s)
        for c in seen:
            self.first.setdefault(c, t)
        for c in list(self.first):
            if hits[c] == 0:
                del self.first[c]
        if n < 8:
            return
        for c, k in hits.items():
            if c not in self.active and k / n >= cfg['on_ratio']:
                lat = int(round((t - self.first.get(c, t)) * 1000))
                self.active[c] = dict(since=t, latency_ms=lat, gone=None)
                if c.startswith('limit_'):
                    self.limit = int(c[6:])
                self.event_id += 1
                self.events.appendleft(dict(id=self.event_id, time=time.strftime('%H:%M:%S'), cls=c,
                                            name=SIGNS[c], latency_ms=lat))
        for c in list(self.active):
            a = self.active[c]
            if hits[c] / n <= cfg['off_ratio']:
                if a['gone'] is None:
                    a['gone'] = t
                if t - a['gone'] >= (0.0 if c.startswith('limit_') else cfg['hold_s']):
                    del self.active[c]
            else:
                a['gone'] = None

    def state(self):
        n = max(1, len(self.win))
        hits = Counter(c for _, s in self.win for c in s)
        return dict(limit=self.limit,
                    active=[dict(cls=c, name=SIGNS[c], latency_ms=a['latency_ms'], in_view=a['gone'] is None)
                            for c, a in sorted(self.active.items(), key=lambda kv: kv[1]['since'])],
                    confirmed=[c for c, a in self.active.items() if a['gone'] is None],
                    pending=[dict(cls=c, ratio=round(k / n, 2)) for c, k in hits.items() if c not in self.active],
                    events=list(self.events), names=SIGNS, rule=self.cfg)


class WebDemo:
    def __init__(self, source='board'):
        self.lock = threading.Lock()
        self.shelf = Shelf(load_cfg())
        self.source = source
        self.frames = 0
        self.last_t = 0.0
        self.dets = []
        self.perf = dict(fps=0.0, tpu_ms=0.0, work_ms=0.0)
        self.other = Counter()            # 不在价目表里的类别(比如切到了交通标志模型)
        self.drive = Drive()
        self.kind = None                  # 板子当前模型:'fruit' / 'sign' / None(还没看到物体)
        self.pack = 0                     # 板子当前模型槽:0 = A,1 = B
        self.send_cmd = None              # demo_host 填进来:往串口发命令
        self.sim_inject = None            # 模拟模式下切模型
        self.httpd = None

    # ---- 数据入口
    def on_line(self, line):
        m = FRAME_RE.match(line)
        if not m:
            sw = re.match(r'SWITCH_PACK (\d+)', line)
            if sw:
                with self.lock:
                    self.pack = int(sw.group(1))
                    self.kind = None
                    self.shelf.pause()
                    self.drive.active.clear(); self.drive.win.clear(); self.drive.first.clear()
            return False
        f, seq, tpu, pp, work, fps10, n, rest = m.groups()
        dets = [dict(cls=c, p=int(p), box=[int(a), int(b), int(x), int(y)]) for c, p, a, b, x, y in DET_RE.findall(rest)]
        t = time.monotonic()
        with self.lock:
            self.frames += 1
            self.last_t = t
            self.dets = dets
            k = 0.1
            for key, v in (('fps', int(fps10) / 10.0), ('tpu_ms', int(tpu) / 1000.0), ('work_ms', int(work) / 1000.0)):
                self.perf[key] = v if self.frames < 3 else self.perf[key] * (1 - k) + v * k
            alien = [d['cls'] for d in dets if d['cls'] not in self.shelf.price]
            if any(d['cls'] in SIGNS for d in dets):
                self.kind = 'sign'
            elif any(d['cls'] in self.shelf.price for d in dets):
                self.kind = 'fruit'
            if alien:
                self.other.update(alien)
                if not self.shelf.paused and sum(self.other.values()) > 20:
                    self.shelf.pause()
            elif self.frames % 64 == 0:
                self.other.clear()
            self.shelf.on_frame(t, dets)
            self.drive.on_frame(t, dets)
        return True

    def reset(self):
        with self.lock:
            self.shelf.apply(load_cfg())
            self.other.clear()
            self.drive.reset()

    def switch_model(self):
        """让板子切到另一套模型(相当于终端输入 1 / 2 或按 KEY1)."""
        c = '2' if self.pack == 0 else '1'
        if self.send_cmd:
            self.send_cmd(c)
        elif self.sim_inject:
            self.sim_inject(c)
        return c

    def state(self):
        with self.lock:
            age = time.monotonic() - self.last_t if self.frames else None
            s = self.shelf.state()
            s.update(source=self.source, frames=self.frames, online=age is not None and age < 1.5,
                     age=None if age is None else round(age, 2), dets=self.dets,
                     kind=self.kind, pack='AB'[self.pack & 1], drive=self.drive.state(),
                     img=[IMG_W, IMG_H], other=sum(self.other.values()) > 20,
                     perf={k: round(v, 2) for k, v in self.perf.items()})
            return s

    # ---- HTTP
    def start(self, port, host='127.0.0.1'):
        demo = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _send(self, code, body, ctype):
                self.send_response(code)
                self.send_header('Content-Type', ctype)
                self.send_header('Content-Length', str(len(body)))
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                path = self.path.split('?')[0]
                if path == '/api/state':
                    return self._send(200, json.dumps(demo.state(), ensure_ascii=False).encode('utf-8'), 'application/json; charset=utf-8')
                page = {'/': 'retail.html', '/retail': 'retail.html', '/drive': 'drive.html'}.get(path)
                if page and (WEB_DIR / page).exists():
                    return self._send(200, (WEB_DIR / page).read_bytes(), 'text/html; charset=utf-8')
                self._send(404, '没有这个页面'.encode('utf-8'), 'text/plain; charset=utf-8')

            def do_POST(self):
                if self.path.split('?')[0] == '/api/reset':
                    demo.reset()
                    return self._send(200, b'{"ok":true}', 'application/json')
                if self.path.split('?')[0] == '/api/switch':
                    demo.switch_model()
                    return self._send(200, b'{"ok":true}', 'application/json')
                self._send(404, b'{}', 'application/json')

        self.httpd = ThreadingHTTPServer((host, port), H)
        self.httpd.daemon_threads = True
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        print('[web] 网页已启动:http://%s:%d/(零售货架)   http://%s:%d/drive(驾驶辅助)' % ((('127.0.0.1' if host in ('0.0.0.0', '') else host), port) * 2))


# ---------------------------------------------------------------- 不接板子:模拟 / 回放
def sim_sign_dets(rnd, t, st):
    """模拟行车:标志从远处(小框)靠近到近处(大框)后驶过;偶发漏检和单帧误检."""
    if st.get('end', 0) <= t:
        seq = ['limit_60', 'crosswalk', 'turn_right', 'limit_40', 'stop', 'limit_80', 'no_entry', 'turn_left', 'limit_120', 'limit_20']
        st.update(cls=seq[st.get('i', 0) % len(seq)], start=t + rnd.uniform(1.5, 3.0), i=st.get('i', 0) + 1,
                  side=rnd.choice([-1, 1]))
        st['end'] = st['start'] + rnd.uniform(2.5, 3.5)
    dets = []
    if t >= st['start'] and rnd.random() > 0.06:
        k = (t - st['start']) / (st['end'] - st['start'])
        size = 14 + 46 * k * k
        cx = 128 + st['side'] * (20 + 85 * k) + rnd.uniform(-1, 1)
        cy = 62 - 26 * k + rnd.uniform(-1, 1)
        dets.append('[%s p=%d box=%d,%d,%d,%d]' % (st['cls'], rnd.randint(80, 100), cx - size / 2, cy - size / 2, cx + size / 2, cy + size / 2))
    if rnd.random() < 0.015:
        x, y = rnd.randint(0, 220), rnd.randint(0, 100)
        dets.append('[%s p=%d box=%d,%d,%d,%d]' % (rnd.choice(['stop', 'limit_20', 'turn_left']), rnd.randint(60, 72), x, y, x + 18, y + 18))
    return dets


def sim_lines(demo=None, seed=1):
    """模拟货架:固定摆位的水果 + 框抖动 + 偶发漏检/多检 + 手遮挡 + 有人拿走/放回."""
    rnd = random.Random(seed)
    slots = [('apple', 46, 44, 79, 81), ('apple', 175, 44, 212, 81), ('apple', 122, 96, 156, 131),
             ('banana', 80, 21, 118, 88), ('banana', 124, 14, 160, 78),
             ('orange', 4, 48, 42, 81), ('orange', 212, 46, 250, 83),
             ('pitaya', 28, 83, 91, 129), ('pitaya', 166, 83, 221, 129)]
    on = [True] * len(slots)
    f = 0
    t0 = time.monotonic()
    next_act = 6.0
    hide_until, hide = 0.0, set()
    model = ['1']
    sign_st = {}
    switched = []
    if demo is not None:
        demo.sim_inject = lambda c: (model.__setitem__(0, c), switched.append(c))
    while True:
        t = time.monotonic() - t0
        if switched:
            yield 'SWITCH_PACK %d' % (int(switched.pop()) - 1)
        if model[0] == '2':
            dets = sim_sign_dets(rnd, t, sign_st)
            yield 'F%d seq=%d tpu_us=%d pp_us=%d work_us=%d fps10=432 n=%d %s' % (
                f, f + 1, 9500 + rnd.randint(-15, 15), 1150 + rnd.randint(-20, 20), 11500 + rnd.randint(-30, 30), len(dets), ' '.join(dets))
            f += 1
            time.sleep(max(0.0, t0 + f / 43.2 - time.monotonic()))
            next_act = max(next_act, t + 3.0)
            continue
        if t >= next_act:
            if rnd.random() < 0.35:                                   # 手伸进来挡 0.4~0.9 秒,不拿
                hide = set(rnd.sample(range(len(slots)), 2)); hide_until = t + rnd.uniform(0.4, 0.9)
            else:
                i = rnd.randrange(len(slots))
                if sum(on) <= 3:
                    i = on.index(False)
                on[i] = not on[i]
            next_act = t + rnd.uniform(4.0, 7.0)
        dets = []
        for i, (c, x0, y0, x1, y1) in enumerate(slots):
            if not on[i] or (t < hide_until and i in hide) or rnd.random() < 0.03:
                continue
            j = lambda: rnd.randint(-1, 1)
            dets.append('[%s p=%d box=%d,%d,%d,%d]' % (c, rnd.randint(88, 100), x0 + j(), y0 + j(), x1 + j(), y1 + j()))
        if rnd.random() < 0.02:                                       # 偶发多检
            x, y = rnd.randint(0, 220), rnd.randint(0, 110)
            dets.append('[%s p=%d box=%d,%d,%d,%d]' % (rnd.choice(['apple', 'orange']), rnd.randint(60, 75), x, y, x + 30, y + 30))
        yield 'F%d seq=%d tpu_us=%d pp_us=%d work_us=%d fps10=432 n=%d %s' % (
            f, f + 1, 9430 + rnd.randint(-15, 15), 1150 + rnd.randint(-20, 20), 11450 + rnd.randint(-30, 30), len(dets), ' '.join(dets))
        f += 1
        time.sleep(max(0.0, t0 + f / 43.2 - time.monotonic()))


def replay_lines(path):
    rows = [m.group(0) for m in (re.search(r'F\d+ seq=.*', ln) for ln in Path(path).read_text(encoding='utf-8', errors='replace').splitlines()) if m]
    if not rows:
        raise SystemExit('%s 里没有 F 行' % path)
    print('[web] 回放 %d 帧,循环播放' % len(rows))
    while True:
        for r in rows:
            m = FRAME_RE.match(r)
            yield r
            time.sleep(1.0 / max(1.0, int(m.group(6)) / 10.0) if m else 0.023)


def main():
    ap = argparse.ArgumentParser(description='演示网页后台(不接板子的模拟 / 回放模式)')
    ap.add_argument('--sim', action='store_true', help='模拟:先是水果货架,网页上点"切换模型"变成行车标志')
    ap.add_argument('--replay', help='回放含 F 行的日志文件')
    ap.add_argument('--web', type=int, default=8000, help='端口,默认 8000')
    ap.add_argument('--web-host', default='127.0.0.1', help='0.0.0.0 = 允许局域网内其他设备访问')
    a = ap.parse_args()
    if not a.sim and not a.replay:
        ap.error('请加 --sim 或 --replay <文件>;接板子请用 demo_host.py --web 8000')
    demo = WebDemo('replay' if a.replay else 'sim')
    demo.start(a.web, a.web_host)
    print('[web] %s中,Ctrl+C 退出' % ('回放' if a.replay else '模拟'))
    try:
        for ln in (replay_lines(a.replay) if a.replay else sim_lines(demo)):
            demo.on_line(ln)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
