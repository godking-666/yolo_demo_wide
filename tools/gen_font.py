"""用 DejaVu Sans Mono 生成 8x16 点阵字库(ASCII 32..127)-> Verilog case ROM."""
import sys
from PIL import Image, ImageDraw, ImageFont
font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf', 14)
rows = {}
for ch in range(32, 128):
    im = Image.new('L', (8, 16), 0)
    d = ImageDraw.Draw(im)
    c = chr(ch) if ch < 127 else ' '
    bbox = d.textbbox((0, 0), c, font=font)
    w = bbox[2] - bbox[0]
    d.text(((8 - w) // 2 - bbox[0], 12), c, font=font, fill=255, anchor='ls')
    for y in range(16):
        v = 0
        for x in range(8):
            if im.getpixel((x, y)) > 110:
                v |= 1 << (7 - x)
        rows[(ch, y)] = v
out = ['// 自动生成:demo/tools/gen_font.py(DejaVu Sans Mono Bold 13px -> 8x16 点阵,ASCII 32..127)',
       'module font_rom (input wire clk, input wire [6:0] ch, input wire [3:0] row, output reg [7:0] bits);',
       '    always @(posedge clk) begin', '        case ({ch, row})']
for (ch, y), v in sorted(rows.items()):
    if v:
        out.append("            11'h%03x: bits <= 8'h%02x;" % ((ch << 4) | y, v))
out += ["            default: bits <= 8'h00;", '        endcase', '    end', 'endmodule', '']
open(sys.argv[1], 'w').write('\n'.join(out))
# 预览
for ch in 'A0cy':
    print(ch)
    for y in range(16):
        print(''.join('#' if rows[(ord(ch), y)] >> (7 - x) & 1 else '.' for x in range(8)))
