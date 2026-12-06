"""Crops and annotates the lab-guide screenshots (numbered orange callouts)."""
from PIL import Image, ImageDraw, ImageFont
import pathlib
SRC = pathlib.Path('shots/lab'); OUT = pathlib.Path('../img')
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

# overview with numbered areas
im = load('g01_overview')
boxes(im, [(1, (262, 10, 534, 62), 'br'), (2, (676, 10, 1038, 62), 'br'), (3, (1148, 10, 1428, 62), 'br'), (4, (1530, 10, 1648, 62), 'br'),
           (5, (1786, 10, 1888, 62), 'br'), (6, (1942, 10, 2200, 62), 'br'), (7, (180, 72, 394, 118), 'tr'), (8, (4, 134, 436, 182), 'tr'),
           (9, (8, 196, 562, 1296), 'tr'), (10, (604, 155, 1010, 402), 'tr'), (11, (1070, 190, 1910, 600), 'tr'),
           (12, (592, 912, 2390, 1292), 'tl'), (13, (14, 1310, 462, 1347), 'tr'), (14, (1760, 1310, 2392, 1347), 'tl'),
           (15, (1430, 874, 1550, 898), 'tr')])
save(im, 'overview', 2000)
# header strip
im = load('g02_header'); save(im, 'header', 2000)
# four tabs, top parts
for n, h in [('g03_tab_plant', 1100), ('g04_tab_controller', 1100), ('g05_tab_initial', 720), ('g06_tab_forces', 1116)]:
    im = load(n); save(im.crop((0, 0, im.width, min(h, im.height))), n[4:])
# tooltip
save(load('g07_help').crop((0, 0, 1180, 420)), 'help')
save(load('g08_footer'), 'footer', 2000)
# no server and error banner
save(Image.open('shots/g_noserver.png').convert('RGB').crop((232, 152, 768, 408)), 'noserver')
save(load('g09_error').crop((0, 0, 2400, 210)), 'error', 2000)
# experiment shots, full window, slightly reduced
for n in ['e1_setup', 'e1_falling', 'e1_fallen', 'e2_balanced', 'e2_push', 'e2_recovered', 'e2_reference', 'e2_paused', 'e3_offset', 'e4_setup', 'e4_swingup', 'e4_capture']:
    save(load(n), n, 1600)
im = load('e4_balance'); boxes(im, [('A', (1936, 155, 2376, 352), 'tl'), ('B', (16, 376, 514, 448), 'tr')]); save(im, 'e4_balance', 1600)
im = load('e3_tab_pid'); save(im.crop((0, 0, im.width, 1150)), 'tab_pid')
im = load('e2_forces_running'); save(im, 'forces_running')
