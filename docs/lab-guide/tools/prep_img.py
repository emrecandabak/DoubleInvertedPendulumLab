"""Crops and annotates the lab-guide screenshots (numbered orange callouts)."""
from PIL import Image, ImageDraw, ImageFont
import pathlib, sys
# Usage: python prep_img.py [shots_dir]   (default shots/lab, written by shoot_lab.mjs)
SRC = pathlib.Path(sys.argv[1] if len(sys.argv) > 1 else 'shots/lab'); OUT = pathlib.Path('../img')
F = ImageFont.truetype('C:/Windows/Fonts/arialbd.ttf', 34)
OR = (255, 122, 0)

def mark(d, n, x, y, r=25):
    d.ellipse([x - r, y - r, x + r, y + r], fill=OR, outline='white', width=3)
    d.text((x, y), str(n), font=F, fill='white', anchor='mm')

def boxes(im, items, pos='tl'):
    d = ImageDraw.Draw(im)
    for n, (x0, y0, x1, y1), *opt in items:
        d.rounded_rectangle([x0, y0, x1, y1], radius=8, outline=OR, width=5)
    for n, (x0, y0, x1, y1), *opt in items:
        p = opt[0] if opt else pos
        cx = {'tl': x0, 'tr': x1, 'bl': x0, 'br': x1, 'l': x0}[p]; cy = {'tl': y0, 'tr': y0, 'bl': y1, 'br': y1, 'l': (y0 + y1) // 2}[p]
        mark(d, n, max(28, min(im.width - 28, cx)), max(28, min(im.height - 28, cy)))
    return im

def save(im, name, w=None):
    if w and im.width > w: im = im.resize((w, round(im.height * w / im.width)), Image.LANCZOS)
    im.convert('RGB').save(OUT / (name + '.png'), optimize=True); print(name, im.size)

def load(n): return Image.open(SRC / (n + '.png')).convert('RGB')

# overview with numbered areas (layout of 13 Dec 2026: three header rows, Ts field and CSV button)
im = load('g01_overview')
boxes(im, [(1, (262, 10, 534, 62), 'br'), (2, (676, 10, 1038, 62), 'br'), (3, (1148, 10, 1428, 62), 'br'),
           (4, (1470, 10, 1888, 62), 'br'), (5, (1898, 10, 2096, 62), 'br'), (6, (20, 66, 282, 118), 'bl'),
           (7, (180, 126, 500, 174), 'tl'), (8, (4, 186, 436, 236), 'tr'), (9, (8, 250, 562, 1298), 'tr'),
           (10, (604, 208, 1010, 456), 'tr'), (11, (1090, 240, 1900, 622), 'tr'),
           (12, (592, 930, 2390, 1292), 'tl'), (13, (14, 1310, 480, 1347), 'tr'), (14, (1700, 1310, 2392, 1347), 'tl'),
           (15, (1440, 894, 1540, 918), 'tr')])
save(im, 'overview', 2000)
# header strip
im = load('g02_header'); save(im, 'header', 2000)
# four tabs, top parts
for n, h in [('g03_tab_plant', 1100), ('g04_tab_controller', 1100), ('g05_tab_initial', 720), ('g06_tab_forces', 1116)]:
    im = load(n); save(im.crop((0, 0, im.width, min(h, im.height))), n[4:])
# tooltip
save(load('g07_help').crop((560, 0, 1700, 980)), 'help')
save(load('g08_footer'), 'footer', 2000)
# no server and error banner
if (SRC.parent / 'g_noserver.png').exists():  # shoot_err.mjs, run with the API server stopped
    save(Image.open(SRC.parent / 'g_noserver.png').convert('RGB').crop((232, 152, 768, 408)), 'noserver')
save(load('g09_error').crop((0, 0, 2400, 240)), 'error', 2000)
# experiment shots, full window, slightly reduced
for n in ['e1_setup', 'e1_falling', 'e1_fallen', 'e2_balanced', 'e2_push', 'e2_recovered', 'e2_reference', 'e2_paused', 'e3_offset', 'e4_setup', 'e4_swingup', 'e4_capture']:
    save(load(n), n, 1600)
im = load('e4_balance'); boxes(im, [('A', (1936, 208, 2376, 406), 'tl'), ('B', (16, 430, 514, 502), 'tr')]); save(im, 'e4_balance', 1600)
im = load('e3_tab_pid'); save(im.crop((0, 0, im.width, 1150)), 'tab_pid')
im = load('e2_forces_running'); save(im, 'forces_running')
