# -*- coding: utf-8 -*-
"""用 export.py --dump-scores 导出的逐候选框分数, 画「置信度—F1 / P / R」曲线。

用法:
    # 1) 在训练机上导出分数(整数模型 = 板上 TPU 的语义)
    python export.py --ckpt D:/riscv/yolo_fruit4_full_wide/model_qat.pt \
        --data D:/riscv/dataset_mix_w,D:/riscv/dataset_full1*4 \
        --test-sessions mixw_t,full1_t --out D:/riscv/pack_tmp --dump-scores D:/riscv/scores_fruit.csv

    # 2) 画图(纯标准库, 不需要 matplotlib)
    python plot_f1.py --csv D:/riscv/scores_fruit.csv --out D:/riscv/f1_fruit.png

csv 格式(export.py 自动生成):
    # npos,83
    score,hit
    0.987312,1
    0.973004,0
    ...

说明:
  * hit=1 表示这个候选框与某个真值同类且 IoU>=0.5(命中), hit=0 表示误检;
  * 门限 t 下: TP = #{score>=t 且 hit=1}, FP = #{score>=t 且 hit=0},
    R = TP/npos, P = TP/(TP+FP), F1 = 2PR/(P+R);
  * npos 是测试集真值总数, 所以 R 会把"根本没检出"的真值算进分母, 不会虚高。
"""
import argparse
import os
import subprocess
import sys

FRUIT = "#2563eb"
F1C = "#dc2626"
MUTED = "#6b7280"
INK = "#1f2937"
GRID = "#eef2f7"
AXIS = "#d1d5db"


def load(csv_path):
    npos, pairs = None, []
    with open(csv_path, encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            if line.startswith("#"):
                if line.startswith("# npos,"):
                    npos = int(line.split(",")[1])
                continue
            if line.startswith("score"):
                continue
            a, b = line.split(",")[:2]
            pairs.append((float(a), int(b)))
    if npos is None:
        raise SystemExit("csv 缺少 '# npos,<整数>' 头, 无法算召回率")
    return npos, pairs


def sweep(npos, pairs, step=0.01):
    ts = [round(step * i, 4) for i in range(1, int(1 / step))]
    rows = []
    for t in ts:
        tp = sum(1 for s, h in pairs if s >= t and h == 1)
        fp = sum(1 for s, h in pairs if s >= t and h == 0)
        r = tp / npos if npos else 0.0
        p = tp / (tp + fp) if (tp + fp) else 0.0
        f1 = 2 * p * r / (p + r) if (p + r) else 0.0
        rows.append(dict(t=t, p=p, r=r, f1=f1, tp=tp, fp=fp))
    return rows


def pick(rows, t):
    return min(rows, key=lambda r: abs(r["t"] - t))


def sx(v, lo, hi, a, b):
    return a + (v - lo) / (hi - lo) * (b - a)


def sy(v, lo, hi, a, b):
    return b - (v - lo) / (hi - lo) * (b - a)


def render(rows, npos, title, sub):
    W, H = 900, 470
    x0, x1, y0, y1 = 96, 700, 118, 360
    s = ['<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" viewBox="0 0 %d %d" '
         'font-family="Microsoft YaHei, Segoe UI, sans-serif">' % (W, H, W, H),
         '<rect width="100%%" height="100%%" fill="#ffffff"/>',
         '<text x="36" y="40" font-size="19" font-weight="700" fill="%s">%s</text>' % (INK, title),
         '<text x="36" y="62" font-size="12" fill="%s">%s</text>' % (MUTED, sub)]
    for v in (0, 0.2, 0.4, 0.6, 0.8, 1.0):
        y = sy(v, 0, 1, y0, y1)
        s.append('<line x1="%d" y1="%.1f" x2="%d" y2="%.1f" stroke="%s" stroke-width="1"/>' % (x0, y, x1, y, GRID))
        s.append('<text x="%d" y="%.1f" font-size="11" fill="%s" text-anchor="end">%.1f</text>' % (x0 - 8, y + 4, MUTED, v))
    for v in (0, 0.2, 0.4, 0.6, 0.8, 1.0):
        x = sx(v, 0, 1, x0, x1)
        s.append('<text x="%.1f" y="%d" font-size="11" fill="%s" text-anchor="middle">%.1f</text>' % (x, y1 + 18, MUTED, v))
    s.append('<line x1="%d" y1="%d" x2="%d" y2="%d" stroke="%s" stroke-width="1"/>' % (x0, y1, x1, y1, AXIS))
    s.append('<text x="%d" y="%d" font-size="11" fill="%s">置信度门限 t</text>' % (x1 - 70, y1 + 38, MUTED))

    def line(key, color, dash, width):
        pts = [(sx(r["t"], 0, 1, x0, x1), sy(r[key], 0, 1, y0, y1)) for r in rows]
        d = "M " + " L ".join("%.1f,%.1f" % p for p in pts)
        return '<path d="%s" fill="none" stroke="%s" stroke-width="%s"%s/>' % (
            d, color, width, ' stroke-dasharray="6,4"' if dash else "")

    s.append(line("r", "#94a3b8", True, 2))
    s.append(line("p", "#0ea5e9", True, 2))
    s.append(line("f1", F1C, False, 2.6))

    best = max(rows, key=lambda r: r["f1"])
    bx, by = sx(best["t"], 0, 1, x0, x1), sy(best["f1"], 0, 1, y0, y1)
    s.append('<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%d" stroke="%s" stroke-width="1" stroke-dasharray="2,3"/>' % (
        bx, by, bx, y1, MUTED))
    s.append('<circle cx="%.1f" cy="%.1f" r="4.5" fill="#fff" stroke="%s" stroke-width="2.5"/>' % (bx, by, F1C))
    lx = bx + 12 if bx < x1 - 150 else bx - 150
    s.append('<rect x="%.1f" y="%.1f" width="150" height="18" fill="#ffffff" opacity="0.92"/>' % (
        lx - 4, by + 6))
    s.append('<text x="%.1f" y="%.1f" font-size="11.5" fill="%s">F1 峰值 %.3f @ t=%.2f</text>' % (
        lx, by + 20, F1C, best["f1"], best["t"]))
    for t, lab in ((0.5, "t=0.50"), (0.6, "t=0.60")):
        r = pick(rows, t)
        xx = sx(r["t"], 0, 1, x0, x1)
        s.append('<line x1="%.1f" y1="%d" x2="%.1f" y2="%d" stroke="#e2e8f0" stroke-width="1"/>' % (xx, y0, xx, y1))
        s.append('<text x="%.1f" y="%d" font-size="10.5" fill="%s" text-anchor="middle">%s</text>' % (
            xx, y1 + 34, MUTED, lab))

    s.append('<line x1="700" y1="118" x2="722" y2="118" stroke="%s" stroke-width="2.6"/>' % F1C)
    s.append('<text x="730" y="122" font-size="12" fill="%s">F1</text>' % INK)
    s.append('<line x1="700" y1="140" x2="722" y2="140" stroke="#0ea5e9" stroke-width="2" stroke-dasharray="6,4"/>')
    s.append('<text x="730" y="144" font-size="12" fill="%s">精确率 P</text>' % INK)
    s.append('<line x1="700" y1="162" x2="722" y2="162" stroke="#94a3b8" stroke-width="2" stroke-dasharray="6,4"/>')
    s.append('<text x="730" y="166" font-size="12" fill="%s">召回率 R</text>' % INK)
    s.append('<text x="36" y="432" font-size="11" fill="%s">测试集真值 %d 个；t=0.50 时 P=%.3f R=%.3f F1=%.3f，t=0.60 时 P=%.3f R=%.3f F1=%.3f</text>' % (
        MUTED, npos, pick(rows, 0.5)["p"], pick(rows, 0.5)["r"], pick(rows, 0.5)["f1"],
        pick(rows, 0.6)["p"], pick(rows, 0.6)["r"], pick(rows, 0.6)["f1"]))
    s.append("</svg>")
    return "\n".join(s)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", required=True, help="export.py --dump-scores 生成的文件")
    ap.add_argument("--out", default=None, help="输出 png（需要本机 Chrome/Edge）")
    ap.add_argument("--html", default=None, help="另外保存一份 html")
    ap.add_argument("--title", default="置信度—F1 曲线")
    ap.add_argument("--sub", default="纵轴：F1 / 精确率 / 召回率；横轴：置信度门限")
    a = ap.parse_args()

    npos, pairs = load(a.csv)
    rows = sweep(npos, pairs)
    best = max(rows, key=lambda r: r["f1"])
    print("候选框 %d 个，真值 %d 个" % (len(pairs), npos))
    print("t=0.50  P=%.4f R=%.4f F1=%.4f" % (pick(rows, .5)["p"], pick(rows, .5)["r"], pick(rows, .5)["f1"]))
    print("t=0.60  P=%.4f R=%.4f F1=%.4f" % (pick(rows, .6)["p"], pick(rows, .6)["r"], pick(rows, .6)["f1"]))
    print("F1 峰值 %.4f @ t=%.2f (P=%.4f R=%.4f)" % (best["f1"], best["t"], best["p"], best["r"]))

    svg = render(rows, npos, a.title, a.sub)
    html = ('<!DOCTYPE html><html><head><meta charset="utf-8"><style>html,body{margin:0;padding:0;'
            'background:#fff;overflow:hidden}svg{display:block}</style></head><body>' + svg + '</body></html>')
    html_path = a.html or os.path.splitext(a.csv)[0] + "_f1.html"
    open(html_path, "w", encoding="utf-8").write(html)
    print("html:", html_path)
    if a.out:
        for exe in (r"C:\Program Files\Google\Chrome\Application\chrome.exe",
                    r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"):
            if os.path.exists(exe):
                subprocess.run([exe, "--headless=new", "--disable-gpu", "--hide-scrollbars",
                                "--no-first-run", "--no-default-browser-check",
                                "--force-device-scale-factor=2", "--window-size=900,470",
                                "--screenshot=" + os.path.abspath(a.out),
                                "file:///" + os.path.abspath(html_path).replace("\\", "/")],
                               check=False, capture_output=True)
                print("png:", a.out)
                return
        print("未找到 Chrome/Edge，只生成了 html")


if __name__ == "__main__":
    sys.exit(main())
