"""中国道路交通标志(GB 5768 样式简化)模板:程序绘制,带少量样式随机,返回 RGBA.

类别(形状/颜色差异明显,128x128 输入下 20~40 像素也能区分):
  stop        停车让行   红色八角形 + 白边 + 白色"停"
  no_entry    禁止驶入   红色圆 + 白色横杠
  limit_20 ~ limit_120 限速 20/40/60/80/120  白底红圈 + 黑色数字(每个数值一类;
              speed_limit = 不区分数值的旧类别,只为兼容保留)
  turn_left   向左转弯   蓝色圆 + 白色左转箭头
  turn_right  向右转弯   蓝色圆 + 白色右转箭头(左右互为镜像:训练时水平翻转要交换类别)
  crosswalk   人行横道   蓝色方形 + 白色三角 + 黑色行人与斑马线
"""
import math
import random
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

SPEEDS = [20, 40, 60, 80, 120]
CLASSES = ['stop', 'no_entry'] + ['limit_%d' % v for v in SPEEDS] + ['turn_left', 'turn_right', 'crosswalk']
NO_FLIP = ['limit_%d' % v for v in SPEEDS]      # 数字水平翻转后是镜像字,训练时含这些类别的图不做水平翻转
FLIP_PAIRS = [('turn_left', 'turn_right')]
SS = 4                       # 超采样倍数(抗锯齿)
# 字体候选(按顺序找第一个存在的):Linux / Windows / macOS.找不到就报错,不再悄悄退回默认字体
#(默认字体画不出中文和大号数字 —— 那样"停"字和限速数字会全部缺失)
FONTS_CJK = ['/usr/share/fonts/opentype/noto/NotoSansCJK-Black.ttc', '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc',
             'C:/Windows/Fonts/msyhbd.ttc', 'C:/Windows/Fonts/msyh.ttc', 'C:/Windows/Fonts/simhei.ttf',
             'C:/Windows/Fonts/simsun.ttc', '/System/Library/Fonts/PingFang.ttc', '/System/Library/Fonts/STHeiti Medium.ttc']
FONTS_NUM = ['C:/Windows/Fonts/arialbd.ttf', '/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf',
             '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf',
             'C:/Windows/Fonts/arial.ttf', 'C:/Windows/Fonts/msyhbd.ttc', '/System/Library/Fonts/Supplemental/Arial Bold.ttf']
# 合成数据时限速数字随机换字体(实际标志和打印件的字体不一定和训练一致);存在的才用
FONTS_NUM_RAND = ['C:/Windows/Fonts/arialbd.ttf', 'C:/Windows/Fonts/msyhbd.ttc', 'C:/Windows/Fonts/simhei.ttf',
                  'C:/Windows/Fonts/segoeuib.ttf', 'C:/Windows/Fonts/verdanab.ttf', 'C:/Windows/Fonts/tahomabd.ttf',
                  'C:/Windows/Fonts/calibrib.ttf', 'C:/Windows/Fonts/bahnschrift.ttf', 'C:/Windows/Fonts/impact.ttf',
                  '/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf', '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf',
                  '/usr/share/fonts/truetype/freefont/FreeSansBold.ttf', '/usr/share/fonts/opentype/inter/Inter-Bold.otf',
                  '/usr/share/fonts/truetype/crosextra/Carlito-Bold.ttf', '/usr/share/fonts/truetype/dejavu/DejaVuSansCondensed-Bold.ttf']
_rand_ok = None
_font_cache = {}


def _font(kind, size):
    key = (kind, size)
    if key not in _font_cache:
        for p in (FONTS_CJK if kind == 'cjk' else FONTS_NUM):
            if Path(p).exists():
                try:
                    _font_cache[key] = ImageFont.truetype(p, size)
                    break
                except OSError:
                    continue
        else:
            raise SystemExit('找不到%s字体,试过:%s' % ('中文' if kind == 'cjk' else '数字', FONTS_CJK if kind == 'cjk' else FONTS_NUM))
    return _font_cache[key]


def _font_rand(size, rng):
    global _rand_ok
    if _rand_ok is None:
        _rand_ok = [p for p in FONTS_NUM_RAND if Path(p).exists()]
    if not _rand_ok:
        return _font('num', size)
    p = rng.choice(_rand_ok)
    key = (p, size)
    if key not in _font_cache:
        _font_cache[key] = ImageFont.truetype(p, size)
    return _font_cache[key]


def num_fonts():
    """合成数据会用到的数字字体(实际存在的)"""
    _font_rand(10, random.Random(0))
    return _rand_ok


def self_check():
    """画一张"停"和一张限速,确认字真的画上去了(白字 / 黑字像素占比),否则报错"""
    import numpy as np
    a = np.asarray(draw('stop', 128, random.Random(0)).convert('RGB')).astype(int)
    c = a[34:94, 34:94]
    white = ((c.min(axis=2) > 200)).mean()
    b = np.asarray(draw('speed_limit', 128, random.Random(0)).convert('RGB')).astype(int)
    dark = (b[40:88, 30:98].max(axis=2) < 80).mean()
    if white < 0.30 or dark < 0.12:
        raise SystemExit('字体自检失败:"停"白字占比 %.2f,限速黑字占比 %.2f(字体不支持中文或数字)' % (white, dark))
    return white, dark


def _jit(c, rng, a=18):
    return tuple(int(max(0, min(255, v + rng.randint(-a, a)))) for v in c)


def _arrow_turn(d, cx, cy, r, left, col):
    """白色 90 度转弯箭头:竖杆从下往上,到上部拐向左(右),末端三角箭头"""
    w = r * 0.24
    x0 = cx + (r * 0.18 if left else -r * 0.18)
    yb, yt = cy + r * 0.62, cy - r * 0.18
    d.rectangle([x0 - w / 2, yt - w / 2, x0 + w / 2, yb], fill=col)
    xe = cx - r * 0.38 if left else cx + r * 0.38
    xa, xb = sorted([x0, xe])
    d.rectangle([xa, yt - w / 2, xb, yt + w / 2], fill=col)
    h = r * 0.32
    tip = xe - h if left else xe + h
    d.polygon([(tip, yt), (xe, yt - h * 0.9), (xe, yt + h * 0.9)], fill=col)


def _pedestrian(d, cx, cy, s, col):
    """简化行人:头 + 身体 + 迈步的腿和手臂"""
    hr = s * 0.09
    d.ellipse([cx - hr + s * 0.02, cy - s * 0.42 - hr, cx + hr + s * 0.02, cy - s * 0.42 + hr], fill=col)
    lw = max(2, int(s * 0.07))
    hip, sh = (cx, cy + s * 0.02), (cx + s * 0.02, cy - s * 0.28)
    d.line([sh, hip], fill=col, width=lw + 2)
    d.line([hip, (cx - s * 0.16, cy + s * 0.30)], fill=col, width=lw)
    d.line([hip, (cx + s * 0.18, cy + s * 0.28)], fill=col, width=lw)
    d.line([(cx + s * 0.01, cy - s * 0.22), (cx - s * 0.16, cy - s * 0.04)], fill=col, width=lw)
    d.line([(cx + s * 0.03, cy - s * 0.22), (cx + s * 0.19, cy - s * 0.08)], fill=col, width=lw)


def draw(cls, size=128, rng=None, font_rand=False):
    """-> RGBA,size x size(八角形 / 圆 / 方形内接于画布);font_rand = 限速数字随机字体(合成训练数据用)"""
    rng = rng or random.Random()
    S = size * SS
    im = Image.new('RGBA', (S, S), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    c = S / 2
    red, blue, white, black = _jit((205, 25, 35), rng), _jit((20, 70, 165), rng), _jit((245, 245, 240), rng, 8), _jit((20, 20, 20), rng, 10)
    if cls == 'stop':
        def octa(r):
            return [(c + r * math.cos(math.pi / 8 + k * math.pi / 4), c + r * math.sin(math.pi / 8 + k * math.pi / 4)) for k in range(8)]
        R = S / 2 / math.cos(math.pi / 8) * 0.999
        d.polygon(octa(R), fill=white)
        d.polygon(octa(R * 0.90), fill=red)
        f = _font('cjk', int(S * 0.56))
        d.text((c, c * 1.02), '停', fill=white, font=f, anchor='mm')
    elif cls == 'no_entry':
        d.ellipse([0, 0, S - 1, S - 1], fill=white)
        d.ellipse([S * 0.03, S * 0.03, S * 0.97, S * 0.97], fill=red)
        d.rectangle([S * 0.18, c - S * 0.09, S * 0.82, c + S * 0.09], fill=white)
    elif cls == 'speed_limit' or cls.startswith('limit_'):
        d.ellipse([0, 0, S - 1, S - 1], fill=red)
        d.ellipse([S * 0.12, S * 0.12, S * 0.88, S * 0.88], fill=white)
        num = cls[6:] if cls.startswith('limit_') else str(rng.choice([20, 30, 40, 50, 60, 70, 80, 100, 120]))
        fs = int(S * (0.40 if len(num) == 2 else 0.31))
        f = _font_rand(fs, rng) if font_rand else _font('num', fs)
        d.text((c, c), num, fill=black, font=f, anchor='mm')
    elif cls in ('turn_left', 'turn_right'):
        d.ellipse([0, 0, S - 1, S - 1], fill=white)
        d.ellipse([S * 0.025, S * 0.025, S * 0.975, S * 0.975], fill=blue)
        _arrow_turn(d, c, c, S / 2, cls == 'turn_left', white)
    elif cls == 'crosswalk':
        d.rounded_rectangle([0, 0, S - 1, S - 1], radius=S * 0.06, fill=white)
        d.rounded_rectangle([S * 0.03, S * 0.03, S * 0.97, S * 0.97], radius=S * 0.05, fill=blue)
        t = [(c, S * 0.10), (S * 0.08, S * 0.86), (S * 0.92, S * 0.86)]
        d.polygon(t, fill=white)
        for k in range(4):                                   # 斑马线
            x = S * (0.30 + 0.12 * k)
            d.polygon([(x, S * 0.82), (x + S * 0.07, S * 0.82), (x + S * 0.04, S * 0.74), (x - S * 0.02, S * 0.74)], fill=black)
        _pedestrian(d, c, S * 0.53, S * 0.42, black)
    else:
        raise ValueError(cls)
    return im.resize((size, size), Image.LANCZOS)


NAMES = {'stop': '停车让行 stop', 'no_entry': '禁止驶入 no_entry', 'speed_limit': '限速 speed_limit',
         'turn_left': '向左转弯 turn_left', 'turn_right': '向右转弯 turn_right', 'crosswalk': '人行横道 crosswalk'}
NAMES.update({'limit_%d' % v: '限速 %d limit_%d' % (v, v) for v in SPEEDS})


def print_sheet(out_png, dpi=150):
    """A4 打印:
    第 1 页 停车/禁止驶入/左转/右转/人行横道/限速 40,各约 7 cm;
    第 2 页 限速 20/40/60/80/120,各约 7 cm;
    第 3 页 大小混排(2~5 cm,10 类各 2 个),剪下来搭复杂场景、测小标志."""
    W, H = int(8.27 * dpi), int(11.69 * dpi)
    f = _font('cjk', int(dpi * 0.18))
    sz = int(dpi * 2.8)                                      # 约 7.1 cm
    pages = []
    for lst in (['stop', 'no_entry', 'turn_left', 'turn_right', 'crosswalk', 'limit_40'],
                ['limit_%d' % v for v in SPEEDS]):
        sheet = Image.new('RGB', (W, H), 'white')
        d = ImageDraw.Draw(sheet)
        for i, cls in enumerate(lst):
            im = draw(cls, sz, random.Random(i * 7 + len(pages) * 100))
            x = int(dpi * 0.6) + (i % 2) * int(dpi * 3.7)
            y = int(dpi * 0.5) + (i // 2) * int(dpi * 3.6)
            sheet.paste(im, (x, y), im)
            d.text((x + sz // 2, y + sz + int(dpi * 0.2)), NAMES[cls], fill=(60, 60, 60), font=f, anchor='mm')
        pages.append(sheet)
    # 第 3 页:大小混排,每类 2 个,直径 2~5 cm,简单行排布不重叠
    sheet = Image.new('RGB', (W, H), 'white')
    d = ImageDraw.Draw(sheet)
    rng = random.Random(7)
    items = CLASSES * 2
    rng.shuffle(items)
    x, y, row_h, m = int(dpi * 0.4), int(dpi * 0.4), 0, int(dpi * 0.25)
    fs = _font('cjk', int(dpi * 0.11))
    for i, cls in enumerate(items):
        cm = [5.0, 2.0, 3.5, 2.5, 4.0, 2.0][i % 6]
        s = int(dpi * cm / 2.54)
        if x + s > W - int(dpi * 0.4):
            x, y, row_h = int(dpi * 0.4), y + row_h + m + int(dpi * 0.15), 0
        if y + s + int(dpi * 0.3) > H:
            break
        im = draw(cls, s, random.Random(i))
        sheet.paste(im, (x, y), im)
        d.text((x + s // 2, y + s + int(dpi * 0.08)), '%s %.1fcm' % (cls, cm), fill=(120, 120, 120), font=fs, anchor='mm')
        x += s + m
        row_h = max(row_h, s)
    pages.append(sheet)
    Path(out_png).parent.mkdir(parents=True, exist_ok=True)
    pages[0].save(out_png)
    pages[0].save(Path(out_png).with_suffix('.pdf'), save_all=True, append_images=pages[1:], resolution=dpi)
    return pages


if __name__ == '__main__':
    import sys
    out = Path(sys.argv[1] if len(sys.argv) > 1 else 'sign_print.png')
    print_sheet(out)
    print('写到', out, out.with_suffix('.pdf'))
