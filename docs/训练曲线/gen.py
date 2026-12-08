# -*- coding: utf-8 -*-
"""从 train_log.txt 与板测 csv 生成训练曲线 SVG/HTML（不依赖 matplotlib）。"""
import csv, json, os, statistics as st

BASE = r"I:\ai\yolo_demo_wide"
WORK = os.path.dirname(os.path.abspath(__file__))
mdir = os.path.join(BASE, "docs", "训练曲线")
os.makedirs(WORK, exist_ok=True)
os.makedirs(mdir, exist_ok=True)

FRUIT = "#2563eb"
SIGN = "#7c3aed"
QAT = "#ea580c"
INK = "#1f2937"
MUTED = "#6b7280"
GRID = "#eef2f7"
AXIS = "#d1d5db"


def load_curves():
    return json.load(open(os.path.join(WORK, "curves.json"), encoding="utf-8"))


def read_csv(name):
    p = os.path.join(BASE, name)
    with open(p, encoding="utf-8", errors="replace") as f:
        return list(csv.DictReader(f))


def sx(v, lo, hi, x0, x1):
    return x0 + (v - lo) / (hi - lo) * (x1 - x0) if hi > lo else x0


def sy(v, lo, hi, y0, y1):
    return y1 - (v - lo) / (hi - lo) * (y1 - y0) if hi > lo else y1


def path(points):
    return "M " + " L ".join("%.1f,%.1f" % p for p in points)


def head(w, h, title, sub=""):
    return (
        '<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" viewBox="0 0 %d %d" '
        'font-family="Microsoft YaHei, Segoe UI, sans-serif">\n'
        '<rect width="100%%" height="100%%" fill="#ffffff"/>\n'
        '<text x="36" y="40" font-size="19" font-weight="700" fill="%s">%s</text>\n'
        % (w, h, w, h, INK, title)
    ) + ('<text x="36" y="62" font-size="12" fill="%s">%s</text>\n' % (MUTED, sub) if sub else "")


def axes(x0, y0, x1, y1, xticks, yticks, xfmt="%d", yfmt="%.1f", ylab="", yscale=1):
    s = ""
    for v in yticks:
        y = sy(v, yticks[0], yticks[-1], y0, y1)
        s += '<line x1="%d" y1="%.1f" x2="%d" y2="%.1f" stroke="%s" stroke-width="1"/>' % (x0, y, x1, y, GRID)
        s += '<text x="%d" y="%.1f" font-size="11" fill="%s" text-anchor="end">%s</text>' % (
            x0 - 8, y + 4, MUTED, yfmt % (v * yscale))
    for v in xticks:
        x = sx(v, xticks[0], xticks[-1], x0, x1)
        s += '<line x1="%.1f" y1="%d" x2="%.1f" y2="%d" stroke="%s" stroke-width="1"/>' % (x, y0, x, y0 + 4, AXIS)
        s += '<text x="%.1f" y="%d" font-size="11" fill="%s" text-anchor="middle">%s</text>' % (
            x, y1 + 18, MUTED, xfmt % v)
    s += '<line x1="%d" y1="%d" x2="%d" y2="%d" stroke="%s" stroke-width="1"/>' % (x0, y1, x1, y1, AXIS)
    if ylab:
        s += '<text x="%d" y="%d" font-size="11" fill="%s">%s</text>' % (x0, y0 - 12, MUTED, ylab)
    return s


def legend(x, y, items):
    s = ""
    for i, (label, color, dash) in enumerate(items):
        yy = y + i * 20
        s += '<line x1="%d" y1="%d" x2="%d" y2="%d" stroke="%s" stroke-width="2.5"%s/>' % (
            x, yy, x + 22, yy, color, ' stroke-dasharray="5,4"' if dash else "")
        s += '<text x="%d" y="%d" font-size="12" fill="%s">%s</text>' % (x + 30, yy + 4, INK, label)
    return s


def qat_band(x0, x1, xstart, xend, y0, y1):
    a, b = sx(xstart, x0[0], x0[-1], x0[2], x0[3]), 0
    return ""


# ---------------- 图 1：损失曲线 ----------------
def chart_loss(data):
    W, H = 900, 430
    s = head(W, H, "训练损失曲线", "纵轴：YOLOv2 式总损失；横轴：累计训练轮数（每 10 轮记录一次）")
    panels = [("水果 4 类", data["fruit"], 150, 0, 6.5), ("交通标志 10 类", data["sign"], 125, 0, 6.5)]
    for i, (name, d, endep, ylo, yhi) in enumerate(panels):
        px0 = 90 + i * 420
        px1 = px0 + 340
        py0, py1 = 110, 360
        yt = [0, 1, 2, 3, 4, 5, 6]
        xt = [0, 30, 60, 90, 120, 150]
        s += '<text x="%d" y="%d" font-size="13" font-weight="600" fill="%s">%s</text>' % (px0, py0 - 26, INK, name)
        s += axes(px0, py0, px1, py1, xt if endep == 150 else [0, 25, 50, 75, 100, 125],
                  yt, ylab="loss")
        f = d["float"]
        q = d["qat"]
        fe = f[-1]["ep"]
        s += '<rect x="%.1f" y="%d" width="%.1f" height="%d" fill="#fff7ed"/>' % (
            sx(fe, 0, endep, px0, px1), py0, sx(endep, 0, endep, px0, px1) - sx(fe, 0, endep, px0, px1), py1 - py0)
        s += '<line x1="%.1f" y1="%d" x2="%.1f" y2="%d" stroke="%s" stroke-width="1" stroke-dasharray="3,3"/>' % (
            sx(fe, 0, endep, px0, px1), py0, sx(fe, 0, endep, px0, px1), py1, QAT)
        pts = [(sx(x["ep"], 0, endep, px0, px1), sy(x["loss"], ylo, yhi, py0, py1)) for x in f]
        s += '<path d="%s" fill="none" stroke="%s" stroke-width="2.4"/>' % (path(pts), FRUIT if i == 0 else SIGN)
        for p in pts:
            s += '<circle cx="%.1f" cy="%.1f" r="2.8" fill="%s"/>' % (p[0], p[1], FRUIT if i == 0 else SIGN)
        qpts = [(sx(fe + x["ep"], 0, endep, px0, px1), sy(x["loss"], ylo, yhi, py0, py1)) for x in q]
        s += '<path d="%s" fill="none" stroke="%s" stroke-width="2.4" stroke-dasharray="6,4"/>' % (path(qpts), QAT)
        for p in qpts:
            s += '<circle cx="%.1f" cy="%.1f" r="3" fill="#fff" stroke="%s" stroke-width="2"/>' % (p[0], p[1], QAT)
        s += '<text x="%.1f" y="%d" font-size="11" fill="%s">QAT</text>' % (
            sx(fe + 4, 0, endep, px0, px1), py0 + 14, QAT)
        s += '<text x="%.1f" y="%.1f" font-size="11" fill="%s" text-anchor="end">%.2f</text>' % (
            pts[-1][0] - 4, pts[-1][1] - 10, INK, f[-1]["loss"])
        s += '<text x="%.1f" y="%.1f" font-size="11" fill="%s" text-anchor="end">%.2f</text>' % (
            qpts[-1][0] - 4, qpts[-1][1] + 16, QAT, q[-1]["loss"])
    s += legend(706, 30, [("浮点段", FRUIT, False), ("QAT 段", QAT, True)])
    s += '<text x="36" y="405" font-size="11" fill="%s">注：QAT 段横坐标接在浮点段之后（水果 121–150 轮，标志 101–125 轮）</text>' % MUTED
    return s + "</svg>"


# ---------------- 图 2：四项指标 ----------------
def chart_metrics(data):
    W, H = 900, 640
    s = head(W, H, "训练过程四项指标", "每 10 轮在留出测试场景上评估一次；蓝=浮点段，橙=QAT 段")
    spec = [
        ("det_acc", "检出率（目标级召回）", [0.90, 0.925, 0.95, 0.975, 1.0], "%.1f%%", 100),
        ("mAP50", "mAP50（IoU>0.5 平均精度）", [0.60, 0.70, 0.80, 0.90, 1.0], "%.2f", 1),
        ("mean_iou", "平均 IoU（框贴合度）", [0.70, 0.775, 0.85, 0.925, 1.0], "%.2f", 1),
        ("bg_fp", "空图误检率（越低越好）", [0.0, 0.05, 0.10, 0.15, 0.20], "%.0f%%", 100),
    ]
    for i, (key, name, yt, yfmt, mul) in enumerate(spec):
        ylo, yhi = yt[0], yt[-1]
        col, row = i % 2, i // 2
        px0 = 90 + col * 430
        px1 = px0 + 340
        py0 = 130 + row * 250
        py1 = py0 + 170
        s += '<text x="%d" y="%d" font-size="13" font-weight="600" fill="%s">%s</text>' % (px0, py0 - 24, INK, name)
        s += axes(px0, py0, px1, py1, [0, 30, 60, 90, 120, 150], yt,
                  yfmt=yfmt, ylab="", yscale=mul)
        for mname, color in (("fruit", FRUIT), ("sign", SIGN)):
            for tag, dash, col_ in (("float", False, color), ("qat", True, QAT)):
                pts = []
                for x in data[mname][tag]:
                    v = x.get(key, 0)
                    if tag == "qat":
                        ep = data[mname]["float"][-1]["ep"] + x["ep"]
                    else:
                        ep = x["ep"]
                    pts.append((sx(ep, 0, 150, px0, px1), sy(min(max(v, ylo), yhi), ylo, yhi, py0, py1)))
                s += '<path d="%s" fill="none" stroke="%s" stroke-width="2.2"%s%s/>' % (
                    path(pts), col_, ' stroke-dasharray="5,4"' if dash else "",
                    ' opacity="0.75"' if mname == "sign" else "")
    s += legend(700, 34, [("水果模型", FRUIT, False), ("标志模型", SIGN, False), ("QAT 段", QAT, True)])
    s += '<text x="36" y="612" font-size="11" fill="%s">注：空图误检率的分母是测试集里的纯背景图（水果 17 张、标志 78 张），1 张误检即 5.9%%；QAT 段横坐标接在浮点段之后</text>' % MUTED
    return s + "</svg>"


# ---------------- 图 3：板上置信度分布 ----------------
def chart_conf(real, speed):
    W, H = 900, 430
    s = head(W, H, "板上实测置信度分布", "来自网口逐帧记录的 top-1 置信度（固件解码后的 sig16 值，0–100）")
    p1 = [int(r["p"]) for r in real if int(r["n"]) > 0]
    p2 = [int(r["p"]) for r in speed if int(r["n"]) > 0]
    bins = [(50, 60), (60, 70), (70, 80), (80, 90), (90, 101)]
    labels = ["50–59", "60–69", "70–79", "80–89", "90–100"]
    x0, x1, y0, y1 = 100, 700, 130, 330
    gw = (x1 - x0) / len(bins)
    # y 轴网格
    for v in (0, 20, 40, 60, 80, 100):
        y = sy(v, 0, 100, y0, y1)
        s += '<line x1="%d" y1="%.1f" x2="%d" y2="%.1f" stroke="%s" stroke-width="1"/>' % (x0, y, x1, y, GRID)
        s += '<text x="%d" y="%.1f" font-size="11" fill="%s" text-anchor="end">%d</text>' % (x0 - 8, y + 4, MUTED, v)
    s += '<line x1="%d" y1="%d" x2="%d" y2="%d" stroke="%s" stroke-width="1"/>' % (x0, y1, x1, y1, AXIS)
    s += '<text x="%d" y="%d" font-size="11" fill="%s">帧占比 %%</text>' % (x0, y0 - 14, MUTED)
    bw = gw / 3.0
    for i, (lo, hi) in enumerate(bins):
        a = 100.0 * sum(1 for v in p1 if lo <= v < hi) / len(p1)
        b = 100.0 * sum(1 for v in p2 if lo <= v < hi) / len(p2)
        cx = x0 + gw * (i + 0.5)
        for val, dx, col, lab in ((a, -bw / 2 - 2, FRUIT, INK), (b, bw / 2 + 2, "#f59e0b", "#b45309")):
            hgt = y1 - sy(val, 0, 100, y0, y1)
            if hgt < 2:
                hgt = 2
            s += '<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" fill="%s" rx="2"/>' % (
                cx + dx - bw / 2, y1 - hgt, bw, hgt, col)
            s += '<text x="%.1f" y="%.1f" font-size="10.5" fill="%s" text-anchor="middle">%s</text>' % (
                cx + dx, y1 - hgt - 6, lab, ("%.0f%%" % val) if val >= 0.5 else "<1%")
        s += '<text x="%.1f" y="%d" font-size="11" fill="%s" text-anchor="middle">%s</text>' % (cx, y1 + 20, MUTED, labels[i])
    # 60% 门限画在 50–59 与 60–69 之间
    tx = x0 + gw
    s += '<line x1="%.1f" y1="%d" x2="%.1f" y2="%d" stroke="#dc2626" stroke-width="1.5" stroke-dasharray="6,4"/>' % (tx, y0 - 6, tx, y1)
    s += '<text x="%.1f" y="%d" font-size="11" fill="#dc2626" text-anchor="middle">60%% 计数门限</text>' % (tx, y0 - 12)
    s += legend(660, 34, [("水果实拍 %d 帧" % len(p1), FRUIT, False), ("8 目标场景 %d 帧" % len(p2), "#f59e0b", False)])
    s += '<text x="36" y="398" font-size="11" fill="%s">水果实拍：中位数 %.0f，低于门限仅 %.1f%%；8 目标场景：中位数 %.0f，最低 %d</text>' % (
        MUTED, st.median(p1), 100.0 * sum(1 for v in p1 if v < 60) / len(p1), st.median(p2), min(p2))
    return s + "</svg>"


# ---------------- 图 4：置信度时序 ----------------
def chart_timeline(speed):
    W, H = 900, 380
    s = head(W, H, "置信度逐帧波动（8 目标同时出现，前 300 帧）",
             "纵轴：top-1 置信度；红线为 60% 计数门限——多目标时单帧会掉到 60 出头，这是要多帧投票的原因")
    rows = speed[:300]
    x0, x1, y0, y1 = 90, 840, 110, 300
    s += axes(x0, y0, x1, y1, [0, 50, 100, 150, 200, 250, 300], [50, 60, 70, 80, 90, 100], yfmt="%d")
    s += '<line x1="%d" y1="%.1f" x2="%d" y2="%.1f" stroke="#dc2626" stroke-width="1.4" stroke-dasharray="6,4"/>' % (
        x0, sy(60, 50, 100, y0, y1), x1, sy(60, 50, 100, y0, y1))
    s += '<text x="%d" y="%.1f" font-size="11" fill="#dc2626">60%% 计数门限</text>' % (
        x1 - 96, sy(60, 50, 100, y0, y1) - 8)
    pts = []
    for i, r in enumerate(rows):
        n = int(r["n"])
        if n > 0:
            pts.append((sx(i, 0, 300, x0, x1), sy(min(max(int(r["p"]), 50), 100), 50, 100, y0, y1)))
    s += '<path d="%s" fill="none" stroke="#f59e0b" stroke-width="1.6"/>' % path(pts)
    ps = [int(r["p"]) for r in rows if int(r["n"]) > 0]
    s += '<text x="36" y="352" font-size="11" fill="%s">这 300 帧全部检出 8 个目标（框寄存器上限）；置信度 %.0f–%.0f，中位数 %.0f，最低值距门限只差 %d</text>' % (
        MUTED, min(ps), max(ps), st.median(ps), min(ps) - 60)
    return s + "</svg>"



# ---------------- 图 5：置信度门限扫描（帧级保留率） ----------------
def chart_threshold(real, speed):
    W, H = 900, 420
    s = head(W, H, "置信度门限扫描：还把多少帧留得住",
             "纵轴：top-1 置信度 ≥ 门限的帧占比（板测记录）；横轴：门限。这是召回侧的直观代价，不是 F1")
    p1 = [int(r["p"]) for r in real if int(r["n"]) > 0]
    p2 = [int(r["p"]) for r in speed if int(r["n"]) > 0]
    x0, x1, y0, y1 = 96, 700, 126, 330
    yt = [0, 25, 50, 75, 100]
    for v in yt:
        y = sy(v, 0, 100, y0, y1)
        s += '<line x1="%d" y1="%.1f" x2="%d" y2="%.1f" stroke="%s" stroke-width="1"/>' % (x0, y, x1, y, GRID)
        s += '<text x="%d" y="%.1f" font-size="11" fill="%s" text-anchor="end">%d</text>' % (x0 - 8, y + 4, MUTED, v)
    for v in (50, 60, 70, 80, 90, 100):
        x = sx(v, 50, 100, x0, x1)
        s += '<text x="%.1f" y="%d" font-size="11" fill="%s" text-anchor="middle">%d</text>' % (x, y1 + 18, MUTED, v)
    s += '<line x1="%d" y1="%d" x2="%d" y2="%d" stroke="%s" stroke-width="1"/>' % (x0, y1, x1, y1, AXIS)
    s += '<text x="%d" y="%d" font-size="11" fill="%s">保留帧占比 %%</text>' % (x0, y0 - 12, MUTED)
    s += '<text x="%d" y="%d" font-size="11" fill="%s">门限</text>' % (x1 - 26, y1 + 38, MUTED)
    for arr, col, lab in ((p1, FRUIT, "水果实拍"), (p2, "#f59e0b", "8 目标场景")):
        pts = []
        for t in range(50, 101):
            v = 100.0 * sum(1 for x in arr if x >= t) / len(arr)
            pts.append((sx(t, 50, 100, x0, x1), sy(v, 0, 100, y0, y1)))
        s += '<path d="%s" fill="none" stroke="%s" stroke-width="2.4" stroke-linejoin="round"/>' % (path(pts), col)
    tx = sx(60, 50, 100, x0, x1)
    s += '<line x1="%.1f" y1="%d" x2="%.1f" y2="%d" stroke="#dc2626" stroke-width="1.5" stroke-dasharray="6,4"/>' % (tx, y0, tx, y1)
    s += '<text x="%.1f" y="%d" font-size="11" fill="#dc2626" text-anchor="middle">60%% 采用值</text>' % (tx, y0 + 18)
    a = 100.0 * sum(1 for x in p2 if x >= 80) / len(p2)
    bx = sx(80, 50, 100, x0, x1)
    s += '<circle cx="%.1f" cy="%.1f" r="4" fill="#fff" stroke="#f59e0b" stroke-width="2"/>' % (bx, sy(a, 0, 100, y0, y1))
    s += '<text x="%.1f" y="%.1f" font-size="11" fill="#b45309">80 以上只剩 %.1f%%</text>' % (bx + 8, sy(a, 0, 100, y0, y1) + 4, a)
    s += legend(600, 196, [("水果实拍", FRUIT, False), ("8 目标场景", "#f59e0b", False)])
    s += '<text x="36" y="392" font-size="11" fill="%s">水果实拍门限提到 90 还有 97.1%%；8 目标场景提到 80 只剩 1.6%% —— 拥挤场景对门限极其敏感，60 是两边的共同安全点</text>' % MUTED
    return s + "</svg>"


def write(name, svg):
    p = os.path.join(WORK, name + ".html")
    with open(p, "w", encoding="utf-8") as f:
        f.write('<!DOCTYPE html><html><head><meta charset="utf-8"><style>'
                'html,body{margin:0;padding:0;background:#fff;overflow:hidden}'
                'svg{display:block}</style></head><body>' + svg + '</body></html>')
    return p


if __name__ == "__main__":
    data = load_curves()
    real = read_csv("wide_real.csv")
    speed = read_csv("wide_speed.csv")
    files = {
        "01_损失曲线": chart_loss(data),
        "02_四项指标": chart_metrics(data),
        "03_置信度分布": chart_conf(real, speed),
        "04_置信度时序": chart_timeline(speed),
        "05_门限扫描": chart_threshold(real, speed),
    }
    for k, v in files.items():
        print(write(k, v))
