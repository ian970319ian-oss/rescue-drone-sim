"""Procedural texture atlas for the disaster district (one 2048x2048 PNG, 16x16 cells of 128 px)
plus a few repeating textures (asphalt, paving, grass, rubble). All drawn by code: no copyright issues."""
import numpy as np, cv2, json, os
from PIL import Image, ImageDraw, ImageFont

C = 128; N = 16
OUT = '/home/claude/work/dz/textures'
rng = np.random.default_rng(5)
FONTB = '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'

atlas = np.zeros((N*C, N*C, 3), np.uint8)
cells = {}
def put(name, img):
    k = len(cells); r, c = divmod(k, N)
    atlas[r*C:(r+1)*C, c*C:(c+1)*C] = np.clip(img, 0, 255).astype(np.uint8)
    cells[name] = k

def noise(sz, scale, amp):
    small = rng.normal(0, 1, (max(2, sz//scale), max(2, sz//scale)))
    return cv2.resize(small, (sz, sz), interpolation=cv2.INTER_CUBIC) * amp
def base(rgb, amp=6, scale=8):
    img = np.ones((C, C, 3)) * np.array(rgb, float)
    img += noise(C, scale, amp)[..., None] + rng.normal(0, amp*0.4, (C, C, 1))
    return img
def tile_grid(img, tw, th, col_delta=-18, offset=True):
    """二丁掛 small facing tiles: thin grout lines"""
    for y in range(0, C, th):
        cv2.line(img, (0, y), (C, y), tuple(float(v)+col_delta for v in img[y, 0]), 1)
        sh = (y//th % 2)*(tw//2) if offset else 0
        for x in range(-sh, C, tw):
            cv2.line(img, (x, y), (x, y+th), tuple(float(v)+col_delta for v in img[y, max(x, 0)]), 1)
    return img
def stains(img, k=3, strength=25):
    for _ in range(k):
        x = rng.integers(0, C); w = rng.integers(3, 10); L = rng.integers(20, 80)
        m = np.zeros((C, C)); cv2.line(m, (x, rng.integers(0, 40)), (x+rng.integers(-3, 4), L+40), 1.0, int(w))
        m = cv2.GaussianBlur(m, (0, 0), 3)
        img -= m[..., None]*strength
    return img

WALLS = dict(white=(228, 226, 218), beige=(214, 196, 160), pink=(208, 168, 158), gray=(178, 178, 172),
             bluegray=(168, 184, 192), brown=(150, 102, 72))

def window_alu(img, x0, y0, x1, y1, grille=True, grille_col=(235, 235, 230), rust=False):
    cv2.rectangle(img, (x0-2, y0-2), (x1+2, y1+2), (205, 205, 200), -1)
    glass = np.array([70, 92, 98], float) + rng.normal(0, 8, 3)
    img[y0:y1, x0:x1] = glass
    # sky reflection gradient
    g = np.linspace(1, 0, y1-y0)[:, None, None]
    img[y0:y1, x0:x1] += g*np.array([45, 55, 60])
    mx = (x0+x1)//2
    cv2.line(img, (mx, y0), (mx, y1), (190, 190, 186), 2)
    if grille:  # 鐵窗: protruding iron grille
        gc = np.array((150, 85, 55) if rust else grille_col, float)
        cv2.rectangle(img, (x0-4, y0-4), (x1+4, y1+4), gc.tolist(), 2)
        for x in range(x0, x1+1, 6): cv2.line(img, (x, y0-4), (x, y1+4), gc.tolist(), 1)
        for y in (y0+(y1-y0)//3, y0+2*(y1-y0)//3): cv2.line(img, (x0-4, y), (x1+4, y), gc.tolist(), 1)
        # small awning (雨遮)
        cv2.rectangle(img, (x0-8, y0-10), (x1+8, y0-5), (120, 130, 135), -1)
    return img

def facade(col, kind, cracked=False):
    img = base(WALLS[col], 5); img = tile_grid(img, 10, 4, -14)
    rust = rng.random() < 0.4
    if kind == 'A':     # 1 big window with 鐵窗
        window_alu(img, 22, 30, 106, 92, True, rust=rust)
    elif kind == 'B':   # balcony: railing + sliding glass door
        window_alu(img, 20, 14, 108, 104, False)
        cv2.rectangle(img, (10, 70), (118, 76), (200, 200, 195), -1)
        for x in range(12, 118, 7): cv2.line(img, (x, 76), (x, 112), (190, 190, 185), 2)
        cv2.rectangle(img, (8, 112), (120, 120), (170, 170, 165), -1)
        # potted plants / laundry
        for x in rng.integers(15, 110, 3):
            cv2.circle(img, (int(x), 64), int(rng.integers(5, 9)), (60, 120, 50), -1)
    elif kind == 'C':   # two small windows + AC
        window_alu(img, 14, 36, 54, 84, True, rust=rust); window_alu(img, 76, 36, 114, 70, False)
        cv2.rectangle(img, (80, 80), (112, 102), (225, 225, 220), -1); cv2.circle(img, (96, 91), 8, (140, 140, 140), 1)
    # floor band
    cv2.rectangle(img, (0, C-6), (C, C), (np.array(WALLS[col])*0.8).tolist(), -1)
    img = stains(img, 2, 18)
    if cracked:
        for _ in range(2):
            p = np.array([rng.integers(0, C), 0]); pts = [p.copy()]
            for i in range(10): p = p + np.array([rng.integers(-12, 13), 13]); pts.append(p.copy())
            cv2.polylines(img, [np.array(pts, np.int32)], False, (60, 55, 50), 2, cv2.LINE_AA)
    return img

def ground_floor(kind):
    img = base((150, 150, 148), 4)
    if kind.startswith('shutter'):
        col = dict(shutter_g=(170, 175, 172), shutter_b=(110, 140, 170), shutter_gr=(120, 150, 120))[kind]
        img[22:C, 6:C-6] = np.array(col, float) + rng.normal(0, 3, (C-22, C-12, 3))
        for y in range(24, C, 5): cv2.line(img, (6, y), (C-6, y), (np.array(col)*0.75).tolist(), 1)
        cv2.rectangle(img, (6, 10), (C-6, 22), (95, 95, 95), -1)
        img = stains(img, 2, 22)
    elif kind == 'shop':
        img[30:C, 8:C-8] = (55, 60, 62)
        for _ in range(14):
            x, y = rng.integers(14, C-24), rng.integers(70, C-14)
            c = rng.integers(60, 255, 3)
            cv2.rectangle(img, (int(x), int(y)), (int(x+rng.integers(6, 16)), int(y+rng.integers(6, 14))), c.tolist(), -1)
        cv2.rectangle(img, (10, 32), (C-10, 60), (95, 105, 108), -1)
        cv2.rectangle(img, (8, 8), (C-8, 28), tuple(int(v) for v in rng.integers(40, 230, 3)), -1)
        cv2.line(img, (C//2, 30), (C//2, C), (180, 180, 180), 2)
    elif kind == 'door':
        cv2.rectangle(img, (40, 26), (88, C), (110, 70, 45), -1)
        cv2.rectangle(img, (44, 30), (84, 70), (90, 110, 115), -1)
        for x in range(44, 85, 5): cv2.line(img, (x, 30), (x, 70), (200, 200, 195), 1)
        window_alu(img, 98, 40, 122, 80, True); window_alu(img, 6, 40, 30, 80, True)
    return img

def plain_wall(col):
    img = base(WALLS[col], 6, 10); img = tile_grid(img, 10, 4, -10); return stains(img, 3, 22)

def concrete(tone=150, amp=10):
    img = base((tone, tone, tone-4), amp, 6)
    for _ in range(25):
        cv2.circle(img, (int(rng.integers(0, C)), int(rng.integers(0, C))), int(rng.integers(1, 3)), (tone-35,)*3, -1)
    return img

def corrugated(rgb, rust=0.0):
    img = np.ones((C, C, 3))*np.array(rgb, float)
    x = np.arange(C); wave = (np.sin(x/C*2*np.pi*12)*0.5+0.5)
    img *= (0.78 + 0.32*wave)[None, :, None]
    if rust:
        m = np.clip(noise(C, 10, 0.6) + rust*1.6 - 0.95, 0, 1)
        img = img*(1-m[..., None]) + np.array([120, 70, 40])*m[..., None]
    return img + rng.normal(0, 3, (C, C, 1))

def broken_concrete():
    img = concrete(155, 14)
    for _ in range(9):
        p = rng.integers(0, C, 2); q = p + rng.integers(-40, 40, 2)
        cv2.line(img, tuple(int(v) for v in p), tuple(int(v) for v in q), (70, 68, 64), 2, cv2.LINE_AA)
    for _ in range(6):  # rebar ends
        x, y = rng.integers(5, C-5, 2); cv2.circle(img, (int(x), int(y)), 2, (110, 60, 35), -1)
    return img

def interior():
    img = base((200, 195, 182), 8)
    cv2.rectangle(img, (0, 0), (C, 10), (120, 118, 112), -1)           # ceiling slab edge
    cv2.rectangle(img, (0, C-12), (C, C), (130, 125, 118), -1)          # floor slab
    for x in (30, 92): cv2.rectangle(img, (x, 10), (x+8, C-12), (175, 170, 160), -1)
    cv2.rectangle(img, (44, 50), (80, C-12), (95, 70, 50), -1)          # door / furniture
    for _ in range(5):
        p = rng.integers(0, C, 2); cv2.line(img, tuple(int(v) for v in p), tuple(int(v) for v in p + rng.integers(-30, 30, 2)), (90, 85, 80), 1, cv2.LINE_AA)
    return img

def rubble_tex(sz=512, seed=1):
    r = np.random.default_rng(seed)
    img = np.ones((sz, sz, 3))*np.array([128, 122, 112], float)
    img += cv2.resize(r.normal(0, 1, (sz//16, sz//16)), (sz, sz))[..., None]*18
    pal = [(165, 160, 150), (140, 135, 128), (190, 186, 176), (120, 100, 85), (150, 95, 70), (95, 90, 85), (205, 200, 190), (170, 150, 120)]
    for _ in range(int(sz*sz/90)):
        x, y = r.integers(0, sz, 2); s = r.integers(3, 18)
        c = np.array(pal[r.integers(0, len(pal))], float) + r.normal(0, 8, 3)
        pts = np.array([[x+r.integers(-s, s), y+r.integers(-s, s)] for _ in range(r.integers(3, 6))], np.int32)
        cv2.fillPoly(img, [pts], c.tolist(), cv2.LINE_AA)
        cv2.polylines(img, [pts], True, (c*0.55).tolist(), 1, cv2.LINE_AA)
    for _ in range(sz//6):  # rebar & wires
        x, y = r.integers(0, sz, 2); a = r.uniform(0, np.pi); L = r.integers(15, 60)
        cv2.line(img, (int(x), int(y)), (int(x+L*np.cos(a)), int(y+L*np.sin(a))), (95, 55, 35), 2, cv2.LINE_AA)
    return img

def asphalt(sz=512):
    img = np.ones((sz, sz, 3))*82 + rng.normal(0, 9, (sz, sz, 1)) + cv2.resize(rng.normal(0, 1, (sz//32, sz//32)), (sz, sz))[..., None]*7
    for _ in range(6):  # patches & cracks
        p = rng.integers(0, sz, 2); q = p + rng.integers(-120, 120, 2)
        cv2.line(img, tuple(int(v) for v in p), tuple(int(v) for v in q), (55, 55, 55), 2, cv2.LINE_AA)
    return img
def paving(sz=512):
    img = np.ones((sz, sz, 3))*np.array([168, 164, 156]) + rng.normal(0, 6, (sz, sz, 1))
    for y in range(0, sz, 64): cv2.line(img, (0, y), (sz, y), (130, 128, 122), 2)
    for x in range(0, sz, 64): cv2.line(img, (x, 0), (x, sz), (130, 128, 122), 2)
    return stains_big(img)
def stains_big(img):
    sz = img.shape[0]; m = cv2.resize(rng.normal(0, 1, (sz//64, sz//64)), (sz, sz)); return img - np.clip(m, 0, 2)[..., None]*15
def grass(sz=512):
    img = np.ones((sz, sz, 3))*np.array([88, 128, 62]) + cv2.resize(rng.normal(0, 1, (sz//32, sz//32)), (sz, sz))[..., None]*np.array([12, 18, 10])
    img += rng.normal(0, 10, (sz, sz, 1)); return img

def sign(text, bg, fg):
    im = Image.new('RGB', (C, C), bg); d = ImageDraw.Draw(im)
    d.rectangle((3, 3, C-4, C-4), outline=fg, width=3)
    f = ImageFont.truetype(FONTB, 44 if len(text) <= 2 else 34, index=3)
    if len(text) <= 2:
        d.text((C//2, C//2), text, font=f, fill=fg, anchor='mm')
    else:
        d.text((C//2, C//2), text, font=f, fill=fg, anchor='mm')
    return np.array(im, float)
def vsign(text, bg, fg):
    """vertical sign (projecting 直立招牌): text top-to-bottom"""
    im = Image.new('RGB', (C, C), bg); d = ImageDraw.Draw(im)
    d.rectangle((2, 2, C-3, C-3), outline=fg, width=3)
    f = ImageFont.truetype(FONTB, 30, index=3)
    for i, ch in enumerate(text[:3]):
        d.text((C//2, 22 + i*40), ch, font=f, fill=fg, anchor='mm')
    return np.array(im, float)

def car_side(col):
    """side of a sedan: matches PROFILE in build3d (x -2.2..2.2 -> u, z 0.3..1.42 -> v)"""
    img = np.ones((C, C, 3))*np.array(col, float); img += rng.normal(0, 2, (C, C, 1))
    def uv(x, z): return (int((x+2.25)/4.5*C), int(C-(z-0.25)/1.25*C))
    win = [(-1.65, 0.98), (-0.85, 1.36), (0.55, 1.33), (1.2, 0.95)]
    cv2.fillPoly(img, [np.array([uv(*p) for p in win], np.int32)], (40, 48, 55), cv2.LINE_AA)
    cv2.line(img, uv(-0.2, 0.95), uv(-0.2, 1.36), np.array(col).tolist(), 3)
    cv2.line(img, uv(-2.2, 0.62), uv(2.2, 0.62), (np.array(col)*0.75).tolist(), 1)
    for x in (-1.35, 1.35): cv2.circle(img, uv(x, 0.33), 17, (25, 25, 25), -1)      # wheel arches
    cv2.line(img, uv(-0.2, 0.45), uv(-0.2, 0.95), (np.array(col)*0.7).tolist(), 1)  # door seam
    cv2.line(img, uv(0.9, 0.45), uv(1.05, 0.95), (np.array(col)*0.7).tolist(), 1)
    return img
def car_front():
    img = np.ones((C, C, 3))*np.array([60, 60, 62], float)
    cv2.rectangle(img, (8, 30), (40, 56), (235, 235, 220), -1); cv2.rectangle(img, (88, 30), (120, 56), (235, 235, 220), -1)
    cv2.rectangle(img, (46, 36), (82, 64), (30, 30, 30), -1)
    cv2.rectangle(img, (44, 84), (84, 104), (230, 230, 230), -1)                      # plate
    return img
def car_rear():
    img = np.ones((C, C, 3))*np.array([60, 60, 62], float)
    cv2.rectangle(img, (6, 28), (42, 52), (200, 30, 30), -1); cv2.rectangle(img, (86, 28), (122, 52), (200, 30, 30), -1)
    cv2.rectangle(img, (44, 70), (84, 92), (230, 230, 230), -1)
    return img
def glass():
    img = np.ones((C, C, 3))*np.array([38, 46, 54], float)
    g = np.linspace(0, 1, C)[None, :, None]; img += g*35; return img
def tire():
    img = np.ones((C, C, 3))*25.0; cv2.circle(img, (C//2, C//2), 34, (170, 170, 175), -1); cv2.circle(img, (C//2, C//2), 12, (80, 80, 80), -1)
    return img
def scooter_side(col):
    img = np.ones((C, C, 3))*np.array(col, float)
    img[:, :] += rng.normal(0, 2, (C, C, 1))
    cv2.rectangle(img, (0, 0), (C, 30), (30, 30, 30), -1)        # seat band at top of profile
    cv2.rectangle(img, (C-30, 40), (C, 90), (225, 225, 210), -1) # headlight / front
    return img
def skin(): return base((218, 178, 145), 3)
def shirt(rgb): return base(rgb, 5)
def tank(rgb, steel=False):
    img = base(rgb, 3)
    for y in (30, 64, 98): cv2.line(img, (0, y), (C, y), (np.array(rgb)*0.7).tolist(), 3)
    if steel:
        g = (np.sin(np.linspace(0, np.pi*4, C))*25)[None, :, None]; img += g
    return img
def leaves():
    img = np.ones((C, C, 3))*np.array([62, 105, 45], float)
    for _ in range(500):
        x, y = rng.integers(0, C, 2); c = np.array([62, 105, 45])*rng.uniform(0.6, 1.4)
        cv2.circle(img, (int(x), int(y)), int(rng.integers(2, 5)), c.tolist(), -1)
    return img
def bark(): return base((95, 75, 55), 10)
def plate():
    img = base((190, 190, 190), 4); return img

def build():
    os.makedirs(OUT, exist_ok=True)
    for col in WALLS:
        for k in 'ABC': put(f'fac_{col}_{k}', facade(col, k))
        put(f'fac_{col}_X', facade(col, 'A', cracked=True))
        put(f'wall_{col}', plain_wall(col))
    for k in ('shutter_g', 'shutter_b', 'shutter_gr', 'shop', 'door'): put(f'gf_{k}', ground_floor(k))
    put('roof_a', concrete(150, 9)); put('roof_b', concrete(135, 12)); put('roof_green', base((95, 140, 105), 8))
    put('parapet', concrete(170, 6)); put('slab', concrete(160, 7))
    for nm, rgb, rust in (('blue', (70, 110, 160), 0.1), ('white', (210, 210, 205), 0.15), ('rust', (150, 140, 120), 0.75), ('green', (80, 130, 95), 0.1)):
        put(f'tin_{nm}', corrugated(rgb, rust))
    put('broken', broken_concrete()); put('broken2', broken_concrete()); put('interior', interior())
    put('wood', base((140, 100, 60), 10)); put('rebar', base((110, 62, 38), 8))
    CARS = dict(white=(225, 225, 222), silver=(175, 178, 182), black=(35, 36, 40), red=(170, 30, 30), blue=(40, 70, 140), yellow=(230, 190, 40))
    for nm, rgb in CARS.items():
        put(f'car_{nm}', base(rgb, 2)); put(f'carside_{nm}', car_side(rgb))
    put('car_front', car_front()); put('car_rear', car_rear()); put('car_glass', glass()); put('tire', tire()); put('black', base((28, 28, 30), 2))
    SC_ = dict(white=(220, 220, 215), red=(180, 40, 40), blue=(50, 90, 160), gray=(120, 125, 130))
    for nm, rgb in SC_.items(): put(f'scoot_{nm}', base(rgb, 3)); put(f'scootside_{nm}', scooter_side(rgb))
    put('pole', concrete(175, 5)); put('crossarm', base((150, 150, 150), 4)); put('transformer', base((120, 135, 125), 4)); put('insulator', base((235, 235, 230), 2))
    put('wire', base((20, 20, 20), 1))
    put('skin', skin()); put('hair', base((25, 22, 20), 2))
    for nm, rgb in dict(red=(200, 40, 40), yellow=(230, 200, 40), blue=(40, 80, 170), white=(230, 230, 228), green=(50, 140, 70), orange=(235, 120, 30),
                        jeans=(60, 80, 120), khaki=(160, 140, 100), darkp=(45, 45, 50)).items():
        put(f'cloth_{nm}', shirt(rgb))
    SIGNS = [('小吃', (200, 30, 30), (255, 240, 200)), ('機車行', (30, 70, 160), (255, 255, 255)), ('早餐店', (240, 200, 40), (180, 20, 20)),
             ('藥局', (20, 120, 70), (255, 255, 255)), ('雜貨店', (240, 240, 235), (200, 30, 30)), ('影印', (40, 40, 45), (255, 220, 60)),
             ('補習班', (255, 255, 255), (30, 60, 150)), ('冷飲', (230, 90, 140), (255, 255, 255))]
    for i, (t, bg, fg) in enumerate(SIGNS): put(f'sign_{i}', sign(t, bg, fg)); put(f'vsign_{i}', vsign(t, bg, fg))
    put('tank_steel', tank((190, 192, 196), True)); put('tank_blue', tank((50, 100, 180)))
    put('leaves', leaves()); put('bark', bark()); put('ac', base((225, 225, 220), 3))
    put('asph_tile', base((82, 82, 82), 6)); put('debris_dust', base((150, 144, 132), 10))
    Image.fromarray(atlas).save(f'{OUT}/atlas.png')
    Image.fromarray(np.clip(rubble_tex(512, 1), 0, 255).astype(np.uint8)).save(f'{OUT}/rubble.jpg', quality=90)
    Image.fromarray(np.clip(asphalt(), 0, 255).astype(np.uint8)).save(f'{OUT}/asphalt.jpg', quality=90)
    Image.fromarray(np.clip(paving(), 0, 255).astype(np.uint8)).save(f'{OUT}/paving.jpg', quality=90)
    Image.fromarray(np.clip(grass(), 0, 255).astype(np.uint8)).save(f'{OUT}/grass.jpg', quality=90)
    json.dump(dict(cell=C, n=N, cells=cells), open('/home/claude/work/dz/atlas.json', 'w'))
    print(len(cells), 'cells')

if __name__ == '__main__':
    build()
