"""Step 3: draw the disaster-zone planning map from plan.json."""
import json, math, numpy as np, cairocffi as cairo
from collections import Counter

P_ = json.load(open('/home/claude/work/plan.json'))
X0, Y0, X1, Y1 = P_['area']
PAD = 14
SC = 3.2
MW, MH = int((X1-X0)*SC) + 2*PAD, int((Y1-Y0)*SC) + 2*PAD
PANEL = 600
FONT = 'Noto Sans CJK TC'
def px(x, y): return (PAD + (x-X0)*SC, PAD + (Y1-y)*SC)

def path(cr, pts, close=True):
    cr.move_to(*px(*pts[0]))
    for p in pts[1:]: cr.line_to(*px(*p))
    if close: cr.close_path()

def text(cr, s, x, y, size, rgb=(1,1,1), halo=None, bold=False, anchor='l', hw=3.5):
    cr.select_font_face(FONT, 0, 1 if bold else 0); cr.set_font_size(size)
    xb, yb, ew, eh, xa, ya = cr.text_extents(s)
    if anchor == 'c': x -= ew/2 + xb
    elif anchor == 'r': x -= ew + xb
    cr.move_to(x, y); cr.text_path(s)
    if halo is not None:
        cr.set_source_rgba(*halo, 0.9); cr.set_line_width(hw); cr.set_line_join(1); cr.stroke_preserve()
    cr.set_source_rgb(*rgb); cr.fill()
    return ew

DMG = dict(intact=(0.93,0.89,0.80), cracked=(0.93,0.82,0.62), leaning=(0.96,0.62,0.25), partial=(0.90,0.38,0.20), collapsed=(0.42,0.20,0.16))
DEBRIS = (0.55,0.47,0.40)
C_SURV = dict(roof=(0.95,0.15,0.55), street=(0.70,0.10,0.95), trapped=(1.0,0.85,0.0))

def hatch(cr, rgba, step=7, ang=1):
    cr.save(); cr.clip()
    cr.set_source_rgba(*rgba); cr.set_line_width(1.6)
    for k in range(-MH, MW+MH, step):
        cr.move_to(k, 0); cr.line_to(k + ang*MH, MH)
    cr.stroke(); cr.restore()

def draw_map(cr):
    cr.set_source_rgb(0.78, 0.78, 0.76); cr.rectangle(0, 0, MW, MH); cr.fill()
    cr.set_source_rgb(0.86, 0.86, 0.84); cr.rectangle(PAD, PAD, MW-2*PAD, MH-2*PAD); cr.fill()
    D = json.load(open('/home/claude/work/district.json'))
    for g in D['no_fill']:
        path(cr, g); cr.set_source_rgb(0.74, 0.86, 0.70); cr.fill()
    # isolated (vehicle-unreachable) zones
    for g in P_['isolated']:
        path(cr, g); cr.set_source_rgba(0.95, 0.25, 0.25, 0.16); cr.fill_preserve()
        hatch(cr, (0.85, 0.15, 0.15, 0.18))
    # roads
    for pc in P_['pieces']:
        cr.set_line_width(pc['w']*SC); cr.set_line_cap(0)
        cr.set_source_rgb(*((0.55,0.56,0.58) if pc['veh_reach'] else (0.70,0.52,0.52)))
        cr.move_to(*px(*pc['a'])); cr.line_to(*px(*pc['b'])); cr.stroke()
    # buildings
    for b in P_['blds']:
        path(cr, b['poly']); cr.set_source_rgb(*DMG[b['dmg']]); cr.fill_preserve()
        cr.set_source_rgba(0.2,0.15,0.1,0.8); cr.set_line_width(0.7); cr.stroke()
        if b['dmg'] == 'partial' and b.get('lost'):
            path(cr, b['lost']); cr.set_source_rgb(0.35,0.17,0.12); cr.fill()
    for b in P_['blds']:
        for g in b['debris']:
            path(cr, g); cr.set_source_rgba(*DEBRIS, 0.92); cr.fill_preserve()
            cr.set_source_rgba(0.3,0.25,0.2,0.9); cr.set_line_width(0.6); cr.stroke()
        if b['dmg'] == 'collapsed':
            path(cr, b['poly']); cr.set_source_rgba(0.30,0.14,0.10,0.95); cr.fill_preserve()
            hatch(cr, (0.85,0.75,0.65,0.55), 5, -1)
        if b['dmg'] == 'leaning':
            c = np.mean(b['poly'][:-1], axis=0); v = np.array(b['to_road'])
            x, y = px(*c); ex, ey = px(*(c + v*5))
            cr.set_source_rgb(0.2,0.1,0.0); cr.set_line_width(2); cr.move_to(x, y); cr.line_to(ex, ey); cr.stroke()
            a = math.atan2(ey-y, ex-x); cr.move_to(ex, ey)
            cr.line_to(ex-7*math.cos(a-0.5), ey-7*math.sin(a-0.5)); cr.line_to(ex-7*math.cos(a+0.5), ey-7*math.sin(a+0.5)); cr.close_path(); cr.fill()
    # cars
    for o in P_['cars']:
        if o['state'] == 'buried': continue
        l, w = (4.4, 1.8) if o['kind'] == 'car' else (1.9, 0.7)
        x, y = px(o['x'], o['y'])
        cr.save(); cr.translate(x, y); cr.rotate(-o['yaw'])
        cr.rectangle(-l*SC/2, -w*SC/2, l*SC, w*SC)
        cr.set_source_rgb(*((0.15,0.35,0.75) if o['state'] == 'parked' else (0.05,0.05,0.05))); cr.fill(); cr.restore()
    # wires and poles
    poles = P_['poles']
    cr.set_line_width(1.1); cr.set_source_rgba(0.1,0.1,0.1,0.75); cr.set_dash([4, 2])
    for a, c in P_['wires']:
        cr.move_to(*px(poles[a]['x'], poles[a]['y'])); cr.line_to(*px(poles[c]['x'], poles[c]['y'])); cr.stroke()
    cr.set_dash([])
    for p in poles:
        if p['fallen']:
            cr.set_source_rgb(0.05,0.05,0.05); cr.set_line_width(3.2); cr.set_line_cap(1)
            path(cr, p['line'], False); cr.stroke()
            # dangling wire
            cr.set_source_rgba(0.9,0.75,0.0,1); cr.set_line_width(1.2); cr.set_dash([3,2])
            x, y = px(*p['line'][1]); cr.move_to(*px(p['x'], p['y'])); cr.curve_to(x+6, y+10, x-8, y+14, x-4, y+18); cr.stroke(); cr.set_dash([])
        else:
            cr.arc(*px(p['x'], p['y']), 2.4, 0, 2*math.pi); cr.set_source_rgb(0.1,0.1,0.1); cr.fill()
    # blocked marks on vehicle-blocked pieces
    prev_end = None
    for pc in P_['pieces']:
        if not pc['veh']:
            cr.set_source_rgba(0.85,0.05,0.05,0.85); cr.set_line_width(2.2)
            cr.move_to(*px(*pc['a'])); cr.line_to(*px(*pc['b'])); cr.stroke()
    marked = []
    for pc in P_['pieces']:
        if not pc['veh']:
            m = (np.array(pc['a']) + np.array(pc['b'])) / 2
            if any(math.dist(m, q) < 14 for q in marked): continue
            marked.append(m); x, y = px(*m)
            cr.set_source_rgb(0.85,0.05,0.05); cr.set_line_width(2.6)
            cr.move_to(x-5, y-5); cr.line_to(x+5, y+5); cr.move_to(x+5, y-5); cr.line_to(x-5, y+5); cr.stroke()
    # road names (one label per name, longest piece)
    seen = {}
    for r in P_['roads']:
        if not r['name']: continue
        L = sum(math.dist(a, b) for a, b in zip(r['pts'], r['pts'][1:]))
        if L > seen.get(r['name'], (0,))[0]: seen[r['name']] = (L, r)
    for name, (L, r) in seen.items():
        if L < 45: continue
        pts = np.array(r['pts']); i = len(pts)//2; a, b = pts[max(i-1, 0)], pts[min(i+1, len(pts)-1)]
        m = (a + b) / 2
        if not (X0+15 < m[0] < X1-15 and Y0+10 < m[1] < Y1-10):
            ok = [(k, p) for k, p in enumerate(pts) if X0+20 < p[0] < X1-20 and Y0+12 < p[1] < Y1-12]
            if not ok: continue
            m = ok[len(ok)//2][1]
        ang = math.atan2(-(b[1]-a[1]), b[0]-a[0])
        if ang > math.pi/2: ang -= math.pi
        if ang < -math.pi/2: ang += math.pi
        x, y = px(*m); cr.save(); cr.translate(x, y); cr.rotate(ang)
        text(cr, name, 0, 4, 12, (0.1,0.1,0.25), (1,1,1), True, 'c', 3); cr.restore()
    # drop zones
    for k, d in enumerate(P_['drops']):
        x, y = px(d['x'], d['y'])
        for rr, col in ((13, (1,1,1)), (10, (0.05,0.65,0.30)), (6, (1,1,1)), (3, (0.05,0.65,0.30))):
            cr.arc(x, y, rr, 0, 2*math.pi); cr.set_source_rgb(*col); cr.fill()
        text(cr, f'D{k+1}', x+14, y-8, 13, (0.0,0.45,0.2), (1,1,1), True)
    # survivors
    for s in P_['survivors']:
        x, y = px(s['x'], s['y']); col = C_SURV[s['type']]
        cr.arc(x, y, 7.5, 0, 2*math.pi); cr.set_source_rgb(1,1,1); cr.fill()
        cr.arc(x, y, 6, 0, 2*math.pi); cr.set_source_rgb(*col); cr.fill()
        text(cr, str(s['n']), x, y+4, 10, (1,1,1) if s['type'] != 'trapped' else (0,0,0), None, True, 'c')
        if isinstance(s.get('drop'), int):
            d = P_['drops'][s['drop']]; dx, dy = px(d['x'], d['y'])
            cr.set_source_rgba(0.05,0.55,0.25,0.75); cr.set_line_width(1.2); cr.set_dash([2,3])
            cr.move_to(x, y); cr.line_to(dx, dy); cr.stroke(); cr.set_dash([])
    # launch / command post
    L = P_['launch']; x, y = px(L['x'], L['y'])
    cr.arc(x, y, 20, 0, 2*math.pi); cr.set_source_rgb(1,1,1); cr.fill()
    cr.arc(x, y, 17, 0, 2*math.pi); cr.set_source_rgb(0.1,0.35,0.85); cr.fill()
    text(cr, 'H', x, y+8, 22, (1,1,1), None, True, 'c')
    text(cr, '指揮所／起降點', x, y+40, 15, (0.05,0.2,0.6), (1,1,1), True, 'c')
    # north + scale
    nx, ny = MW-40, 50
    cr.move_to(nx, ny-26); cr.line_to(nx-12, ny+8); cr.line_to(nx, ny); cr.line_to(nx+12, ny+8); cr.close_path()
    cr.set_source_rgb(0.1,0.1,0.1); cr.fill(); text(cr, 'N', nx, ny+28, 16, (0,0,0), (1,1,1), True, 'c')
    sx, sy = PAD+18, MH-PAD-22
    cr.set_source_rgba(1,1,1,0.85); cr.rectangle(sx-10, sy-26, 50*SC+44, 42); cr.fill()
    for i in range(5):
        cr.set_source_rgb(*((0.1,0.1,0.1) if i % 2 == 0 else (1,1,1))); cr.rectangle(sx+i*10*SC, sy, 10*SC, 7); cr.fill()
    cr.set_source_rgb(0,0,0); cr.set_line_width(1); cr.rectangle(sx, sy, 50*SC, 7); cr.stroke()
    for v in (0, 25, 50): text(cr, f'{v} m', sx+v*SC, sy-7, 12, (0,0,0), None, False, 'c')

def legend_item(cr, X, Y, kind, label):
    if kind == 'bld':
        pass
    return

def panel(cr):
    X = MW + 30; Y = 54
    cr.set_source_rgb(0.11,0.12,0.14); cr.rectangle(MW, 0, PANEL, MH); cr.fill()
    text(cr, '震後老城區災區 · 規劃圖（草案）', X, Y, 27, (1,1,1), None, True); Y += 32
    text(cr, '臺南東區 育樂街／前鋒路／民族路一段一帶 · 310 × 320 m', X, Y, 15, (0.72,0.77,0.85)); Y += 24
    text(cr, '情境：芮氏 6 級以上淺層地震，四處土壤較軟的街廓集中受損', X, Y, 15, (0.72,0.77,0.85)); Y += 36
    B = P_['blds']; cnt = Counter(b['dmg'] for b in B)
    items = [('intact', '完好', 'bld'), ('cracked', '龜裂（外觀完好）', 'bld'), ('leaning', '傾斜（箭頭＝傾倒方向）', 'bld'),
             ('partial', '局部倒塌（深色＝塌落部分）', 'bld'), ('collapsed', '完全倒塌（層狀壓毀）', 'bld')]
    text(cr, '建築損毀', X, Y, 19, (1,1,1), None, True); Y += 28
    for k, lab, _ in items:
        cr.rectangle(X, Y-13, 26, 16); cr.set_source_rgb(*DMG[k]); cr.fill()
        if k == 'collapsed':
            cr.save(); cr.rectangle(X, Y-13, 26, 16); cr.clip(); cr.set_source_rgba(0.85,0.75,0.65,0.6); cr.set_line_width(1.4)
            for t in range(-20, 40, 5): cr.move_to(X+t, Y-13); cr.line_to(X+t+16, Y+3)
            cr.stroke(); cr.restore()
        text(cr, lab, X+38, Y, 15, (0.92,0.93,0.95)); text(cr, f'{cnt.get(k,0)} 棟', X+300, Y, 15, (0.72,0.77,0.85), None, False, 'r'); Y += 25
    cr.rectangle(X, Y-13, 26, 16); cr.set_source_rgb(*DEBRIS); cr.fill(); text(cr, '瓦礫堆（倒進巷子）', X+38, Y, 15, (0.92,0.93,0.95)); Y += 36

    text(cr, '道路與交通', X, Y, 19, (1,1,1), None, True); Y += 28
    cr.set_source_rgb(0.55,0.56,0.58); cr.rectangle(X, Y-11, 26, 10); cr.fill(); text(cr, '車輛可到達', X+38, Y, 15, (0.92,0.93,0.95)); Y += 25
    cr.set_source_rgb(0.70,0.52,0.52); cr.rectangle(X, Y-11, 26, 10); cr.fill()
    cr.set_source_rgba(0.95,0.25,0.25,0.35); cr.rectangle(X, Y-15, 26, 18); cr.fill()
    text(cr, '車輛進不去的區域（紅色斜線）', X+38, Y, 15, (0.92,0.93,0.95)); Y += 25
    cr.set_source_rgb(0.85,0.05,0.05); cr.set_line_width(2.6); cr.move_to(X+8, Y-12); cr.line_to(X+18, Y-2); cr.move_to(X+18, Y-12); cr.line_to(X+8, Y-2); cr.stroke()
    text(cr, '堵塞路段（紅線；瓦礫／電線桿）', X+38, Y, 15, (0.92,0.93,0.95)); Y += 25
    cr.set_source_rgb(0.95,0.95,0.95); cr.set_line_width(3); cr.move_to(X, Y-6); cr.line_to(X+26, Y-6); cr.stroke()
    cr.set_source_rgba(0.9,0.75,0,1); cr.set_line_width(1.2); cr.set_dash([3,2]); cr.move_to(X+26, Y-6); cr.line_to(X+30, Y+2); cr.stroke(); cr.set_dash([])
    text(cr, '倒下的電線桿（黃＝垂落電線）', X+38, Y, 15, (0.92,0.93,0.95)); Y += 25
    cr.set_source_rgb(0.9,0.9,0.9); cr.set_line_width(1.1); cr.set_dash([4,2]); cr.move_to(X, Y-6); cr.line_to(X+26, Y-6); cr.stroke(); cr.set_dash([])
    cr.arc(X, Y-6, 2.5, 0, 6.3); cr.arc(X+26, Y-6, 2.5, 0, 6.3); cr.fill()
    text(cr, '架空電線（無人機低飛的危險）', X+38, Y, 15, (0.92,0.93,0.95)); Y += 36

    text(cr, '救援目標（標準答案）', X, Y, 19, (1,1,1), None, True); Y += 28
    S = P_['survivors']; sc = Counter(s['type'] for s in S); sn = Counter()
    for s in S: sn[s['type']] += s['n']
    for k, lab in (('roof', '頂樓等待救援'), ('street', '巷內受困群眾'), ('trapped', '瓦礫旁受困（不易辨識）')):
        cr.arc(X+13, Y-6, 8, 0, 6.3); cr.set_source_rgb(*C_SURV[k]); cr.fill()
        text(cr, lab, X+38, Y, 15, (0.92,0.93,0.95)); text(cr, f'{sc[k]} 處 · {sn[k]} 人', X+300, Y, 15, (0.72,0.77,0.85), None, False, 'r'); Y += 25
    cr.arc(X+13, Y-6, 9, 0, 6.3); cr.set_source_rgb(0.05,0.65,0.30); cr.fill(); cr.arc(X+13, Y-6, 4, 0, 6.3); cr.set_source_rgb(1,1,1); cr.fill()
    text(cr, '投放點', X+38, Y, 15, (0.92,0.93,0.95)); text(cr, f'{len(P_["drops"])} 處', X+300, Y, 15, (0.72,0.77,0.85), None, False, 'r'); Y += 20
    text(cr, '半徑 3 m 內全平地、離電線 ≥ 3 m', X+38, Y, 13, (0.6,0.66,0.75)); Y += 25
    cr.arc(X+13, Y-6, 10, 0, 6.3); cr.set_source_rgb(0.1,0.35,0.85); cr.fill(); text(cr, 'H', X+13, Y, 13, (1,1,1), None, True, 'c')
    text(cr, '指揮所／無人機起降點（臺南一中校園空地）', X+38, Y, 15, (0.92,0.93,0.95)); Y += 40

    nb = len(B); nfill = sum(b['src'] == 'fill' for b in B)
    pcs = P_['pieces']; Ltot = sum(math.dist(p['a'], p['b']) for p in pcs)
    Lun = sum(math.dist(p['a'], p['b']) for p in pcs if not p['veh_reach'])
    cars = Counter(o['state'] for o in P_['cars'])
    text(cr, '數字', X, Y, 19, (1,1,1), None, True); Y += 28
    rows = [('建築', f'{nb} 棟（OSM {nb-nfill}＋補的透天厝 {nfill}）'),
            ('道路', f'{Ltot/1000:.1f} km，車輛到不了 {Lun/Ltot*100:.0f}%'),
            ('電線桿', f'{len(P_["poles"])} 支，倒 {sum(p["fallen"] for p in P_["poles"])} 支'),
            ('汽機車', f'{len(P_["cars"])} 台，被埋 {cars["buried"]}、翻覆 {cars["overturned"]}'),
            ('受困者', f'{sum(s["n"] for s in S)} 人，分 {len(S)} 處')]
    for k, v in rows:
        text(cr, k, X, Y, 15, (0.6,0.66,0.75)); text(cr, v, X+80, Y, 15, (1,1,1)); Y += 25
    Y += 18
    for n in ('街道和 179 棟建築來自 OSM；沒畫到的地方用程式補 4～6 m 寬的透天厝',
              '損毀、受困者、投放點都是程式依亂數種子產生，可以重抽或手動調整',
              '© OpenStreetMap contributors (ODbL)'):
        text(cr, n, X, Y, 13, (0.55,0.6,0.68)); Y += 21

def main():
    W, H = MW + PANEL, MH
    surf = cairo.ImageSurface(cairo.FORMAT_RGB24, W, H); cr = cairo.Context(surf)
    draw_map(cr); panel(cr)
    surf.write_to_png('/home/claude/work/out/disaster_plan_v1.png')
if __name__ == '__main__':
    main()
