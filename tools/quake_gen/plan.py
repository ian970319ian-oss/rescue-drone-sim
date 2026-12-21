"""Step 2: earthquake damage scenario on top of district.json.
damage (collapsed / partial / leaning / intact), debris, fallen poles, cars, road blockage,
vehicle reachability, survivors (ground truth), drop zones, launch point.  Output: plan.json"""
import json, math, random
import numpy as np
from shapely.geometry import Polygon, LineString, Point, MultiPoint, box
from shapely.ops import unary_union, nearest_points, substring
from shapely import affinity
from district import AREA, geoms

RNG = random.Random(921)
D = json.load(open('/home/claude/work/district.json'))
roads = D['roads']
for r in roads: r['line'] = LineString(r['pts'])
road_poly = unary_union([r['line'].buffer(r['w']/2, cap_style=2) for r in roads])
blds = D['blds']
for b in blds: b['P'] = Polygon(b['poly'])
no_fill = unary_union([Polygon(g) for g in D['no_fill']])

# ---------- earthquake intensity field (two damage clusters on soft ground + background)
HOT = [((-575, -440), 70, 1.0), ((-470, -535), 65, 1.0), ((-540, -600), 50, 0.8), ((-470, -400), 45, 0.7)]
def intensity(x, y):
    v = 0.22
    for (hx, hy), r, a in HOT: v += a*math.exp(-((x-hx)**2+(y-hy)**2)/(2*r*r))
    return min(v, 1.2)

def nearest_road(P):
    best = None
    for r in roads:
        d = r['line'].distance(P)
        if best is None or d < best[0]: best = (d, r)
    return best

# ---------- damage
for b in blds:
    c = b['P'].centroid; I = intensity(c.x, c.y)
    big = b['P'].area > 500 or b['kind'] in ('school', 'university', 'dormitory')
    if big: p = dict(collapsed=0.02*I, partial=0.18*I, leaning=0.0)
    else:   p = dict(collapsed=0.24*I, partial=0.15*I, leaning=0.12*I)
    u = RNG.random(); acc = 0; b['dmg'] = 'intact'
    for k, v in p.items():
        acc += v
        if u < acc: b['dmg'] = k; break
    d, r = nearest_road(b['P'])
    q = nearest_points(b['P'], r['line'])[1]
    v = np.array([q.x - c.x, q.y - c.y]); v /= np.linalg.norm(v) + 1e-9
    b['to_road'] = v.tolist(); b['road_id'] = r['id']
    h = b['h']
    if b['dmg'] == 'collapsed':
        b['h_after'] = round(max(1.8, h*RNG.uniform(0.18, 0.32)), 2)
        spill = affinity.translate(b['P'], *(v*h*RNG.uniform(0.35, 0.6)))
        b['debris'] = unary_union([b['P'].buffer(h*0.12), spill.buffer(1.0)]).convex_hull.intersection(
                      unary_union([b['P'], spill]).buffer(h*0.18))
    elif b['dmg'] == 'partial':
        b['h_after'] = h
        # the corner facing the road falls into the street
        half = b['P'].intersection(Point(c.x + v[0]*4, c.y + v[1]*4).buffer(max(6, math.sqrt(b['P'].area)*0.55)))
        b['lost'] = [list(p) for p in half.exterior.coords] if half.geom_type == 'Polygon' else None
        b['debris'] = affinity.translate(half, *(v*h*0.3)).buffer(1.2).union(half)
    elif b['dmg'] == 'leaning':
        b['h_after'] = h
        b['lean_deg'] = round(RNG.uniform(4, 9), 1)
        top_shift = h*math.sin(math.radians(b['lean_deg']))
        b['overhang'] = affinity.translate(b['P'], *(v*top_shift))
        b['debris'] = b['P'].buffer(1.6).difference(b['P']).intersection(affinity.translate(b['P'], *(v*3)).buffer(0.5))
    else:
        b['h_after'] = h
        b['debris'] = None
        if RNG.random() < 0.25*I: b['dmg'] = 'cracked'

# ---------- utility poles & overhead wires along alleys (one side of each lane)
poles, wires = [], []
for r in roads:
    if r['w'] > 7.5 or r['line'].length < 18: continue
    side = r['line'].parallel_offset(r['w']/2 + 0.3, 'left', join_style=2)
    for seg in geoms(side):
        if seg.geom_type != 'LineString' or seg.length < 12: continue
        n = max(1, int(seg.length // 25)); pts = [seg.interpolate(i*seg.length/n) for i in range(n+1)]
        ids = []
        for p in pts:
            if not AREA.contains(p): continue
            if any(p.distance(Point(q['x'], q['y'])) < 6 for q in poles): continue
            poles.append(dict(x=p.x, y=p.y, h=9.0, road=r['id'], fallen=False)); ids.append(len(poles)-1)
        for a, b2 in zip(ids, ids[1:]): wires.append([a, b2])
# poles next to debris fall across the lane
debris_all = unary_union([b['debris'] for b in blds if b.get('debris') is not None and not b['debris'].is_empty])
for p in poles:
    P = Point(p['x'], p['y'])
    if P.distance(debris_all) < 3 and RNG.random() < 0.7:
        r = next(r for r in roads if r['id'] == p['road'])
        q = nearest_points(r['line'], P)[0]
        v = np.array([q.x-p['x'], q.y-p['y']]); v /= np.linalg.norm(v)+1e-9
        ang = math.atan2(v[1], v[0]) + RNG.uniform(-0.5, 0.5)
        p['fallen'] = True; p['fall_dir'] = ang
        p['line'] = [[p['x'], p['y']], [p['x'] + 9*math.cos(ang), p['y'] + 9*math.sin(ang)]]
fallen_lines = unary_union([LineString(p['line']).buffer(0.5) for p in poles if p['fallen']])
wires_up = [w for w in wires if not poles[w[0]]['fallen'] and not poles[w[1]]['fallen']]
wire_down = [w for w in wires if poles[w[0]]['fallen'] or poles[w[1]]['fallen']]

# ---------- vehicles (parked cars / scooters along lanes), some buried or overturned
cars = []
for r in roads:
    if r['line'].length < 15: continue
    L = r['line']
    s = RNG.uniform(3, 12)
    while s < L.length - 3:
        p = L.interpolate(s); q = L.interpolate(min(s+1, L.length))
        ang = math.atan2(q.y-p.y, q.x-p.x)
        side = RNG.choice([1, -1]); off = r['w']/2 - (1.0 if r['w'] >= 5 else 0.45)
        cx, cy = p.x - side*math.sin(ang)*off, p.y + side*math.cos(ang)*off
        kind = 'car' if r['w'] >= 5.5 and RNG.random() < 0.55 else 'scooter'
        C = Point(cx, cy)
        if AREA.contains(C) and not any(C.distance(Point(o['x'], o['y'])) < 3 for o in cars):
            state = 'parked'
            if C.distance(debris_all) < 0.5: state = 'buried'
            elif C.distance(debris_all) < 4 and RNG.random() < 0.4: state = 'overturned'
            cars.append(dict(x=cx, y=cy, yaw=ang, kind=kind, state=state, road=r['id']))
        s += RNG.uniform(8, 26) if kind == 'car' else RNG.uniform(5, 18)

def car_poly(o):
    l, w = (4.4, 1.8) if o['kind'] == 'car' else (1.9, 0.7)
    return affinity.translate(affinity.rotate(box(-l/2, -w/2, l/2, w/2), o['yaw'], origin=(0, 0), use_radians=True), o['x'], o['y'])
car_obst = unary_union([car_poly(o) for o in cars if o['state'] in ('overturned',) or o['kind'] == 'car'])

# ---------- road pieces, blockage, reachability
obst = unary_union([debris_all, fallen_lines])
pieces = []
noded = unary_union([r['line'] for r in roads])
segs = []
for g in geoms(noded):
    m = g.interpolate(0.5, normalized=True)
    r = min(roads, key=lambda r: r['line'].distance(m))
    segs.append((r, g))
for r, L in segs:
    n = max(1, int(math.ceil(L.length / 5)))
    for i in range(n):
        seg = substring(L, i*L.length/n, (i+1)*L.length/n)
        if seg.length < 0.05: continue
        strip = seg.buffer(r['w']/2, cap_style=2)
        cov = strip.intersection(obst).area / max(strip.area, 1e-6)
        cov_all = strip.intersection(unary_union([obst, car_obst])).area / max(strip.area, 1e-6)
        veh_block = cov > 0.35 or cov_all > 0.6 or (r['w'] < 4 and cov > 0.15)
        ped_block = cov > 0.8
        pieces.append(dict(road=r['id'], a=seg.coords[0], b=seg.coords[-1], cov=cov, veh=not veh_block, ped=not ped_block, w=r['w'], line=seg))
# graph by snapping endpoints (0.6 m)
key = lambda p: (round(p[0]/0.6), round(p[1]/0.6))
adj = {}
for i, pc in enumerate(pieces):
    for k in (key(pc['a']), key(pc['b'])): adj.setdefault(k, []).append(i)
def reach(mode):
    entries = [i for i, pc in enumerate(pieces) if pc[mode] and (not AREA.buffer(-1).contains(Point(pc['a'])) or not AREA.buffer(-1).contains(Point(pc['b'])))]
    seen = set(entries); stack = list(entries)
    while stack:
        i = stack.pop()
        for k in (key(pieces[i]['a']), key(pieces[i]['b'])):
            for j in adj.get(k, []):
                if j not in seen and pieces[j][mode]: seen.add(j); stack.append(j)
    return seen
veh_ok = reach('veh'); ped_ok = reach('ped')
for i, pc in enumerate(pieces): pc['veh_reach'] = i in veh_ok; pc['ped_reach'] = i in ped_ok
reach_lines = unary_union([pc['line'] for pc in pieces if pc['veh_reach']])
# a building is "cut off" if no vehicle-reachable road within 12 m of its frontage
for b in blds:
    b['cut_off'] = b['P'].distance(reach_lines) > 12
isolated = unary_union([pc['line'].buffer(pc['w']/2 + 6) for pc in pieces if not pc['veh_reach']]).intersection(AREA)

# ---------- obstacle set for drops / low flight
bld_now = unary_union([b['P'] if b['dmg'] != 'leaning' else b['P'].union(b['overhang']).convex_hull for b in blds])
wire_geom = unary_union([LineString([(poles[a]['x'], poles[a]['y']), (poles[c]['x'], poles[c]['y'])]) for a, c in wires_up])
hard = unary_union([bld_now, debris_all, fallen_lines, car_obst])

# ---------- launch / command post: largest clear spot on 臺南一中 grounds (SE of area)
cands = []
for x in np.arange(-440, -340, 2.0):
    for y in np.arange(-628, -540, 2.0):
        P = Point(x, y)
        if not no_fill.contains(P) or not AREA.contains(P): continue
        cl = min(P.distance(hard), P.distance(wire_geom) if not wire_geom.is_empty else 99)
        cands.append((cl, x, y))
cl, lx, ly = max(cands)
launch = dict(x=lx, y=ly, clearance=cl)

# ---------- survivors (ground truth)
RNG2 = random.Random(7)
surv = []
cut = [b for b in blds if b['cut_off'] and b['src'] in ('fill', 'osm') and b['P'].area < 600]
RNG2.shuffle(cut)
for b in cut:
    if len(surv) >= 22: break
    c = b['P'].representative_point()
    if b['dmg'] in ('intact', 'cracked', 'leaning', 'partial') and b['dmg'] != 'collapsed':
        n = RNG2.choice([1, 1, 2, 2, 3])
        surv.append(dict(type='roof', x=c.x, y=c.y, z=b['h_after'] + (0 if b['dmg'] != 'leaning' else 0), n=n, bld=b.get('id') or 'fill', note='頂樓等待救援'))
    elif b['dmg'] == 'collapsed':
        # trapped beside the pile, half-buried
        e = b['debris'].exterior.interpolate(RNG2.random(), normalized=True)
        surv.append(dict(type='trapped', x=e.x, y=e.y, z=0.3, n=1, bld=b.get('id') or 'fill', note='瓦礫旁受困'))
# a few people in the street inside cut-off pockets
iso_pts = [pc for pc in pieces if not pc['veh_reach'] and pc['ped']]
RNG2.shuffle(iso_pts)
for pc in iso_pts[:7]:
    p = pc['line'].interpolate(0.5, normalized=True)
    if p.distance(debris_all) > 1.5:
        surv.append(dict(type='street', x=p.x, y=p.y, z=0, n=RNG2.choice([2, 3, 4]), bld=None, note='巷內受困群眾'))

# ---------- drop zones: clear, off wires, near survivors who are cut off
grid = []
for x in np.arange(AREA.bounds[0]+3, AREA.bounds[2]-3, 2.0):
    for y in np.arange(AREA.bounds[1]+3, AREA.bounds[3]-3, 2.0):
        P = Point(x, y)
        if hard.contains(P): continue
        cl = P.distance(hard); cw = P.distance(wire_geom) if not wire_geom.is_empty else 99
        if cl >= 2.5 and cw >= 3.0: grid.append((x, y, cl, cw))
grid = np.array(grid)
drops = []
for s in surv:
    if s['type'] == 'roof':
        pass
    d = np.hypot(grid[:, 0]-s['x'], grid[:, 1]-s['y'])
    # must be in the same cut-off pocket (not vehicle reachable) or within 15 m
    score = np.minimum(grid[:, 2], 6) - d*0.08
    ok = d < 45
    if not ok.any(): s['drop'] = None; continue
    i = np.argmax(np.where(ok, score, -1e9))
    x, y = grid[i, 0], grid[i, 1]
    near = [k for k, dz in enumerate(drops) if math.hypot(dz['x']-x, dz['y']-y) < 14]
    if near: s['drop'] = near[0]; drops[near[0]]['serves'] += s['n']; continue
    drops.append(dict(x=float(x), y=float(y), clearance=float(grid[i, 2]), wire=float(grid[i, 3]), serves=s['n']))
    s['drop'] = len(drops)-1
# roof survivors without a ground spot nearby → precise roof drop
for s in surv:
    if s['drop'] is None and s['type'] == 'roof': s['drop'] = 'roof'

out = dict(area=list(AREA.bounds), launch=launch, hot=HOT,
           blds=[dict(id=b.get('id'), name=b['name'], src=b['src'], levels=b['levels'], h=b['h'], h_after=b['h_after'], dmg=b['dmg'],
                      poly=[list(c) for c in b['P'].exterior.coords], to_road=b['to_road'], cut_off=b['cut_off'],
                      lean_deg=b.get('lean_deg'), lost=b.get('lost'),
                      debris=[[list(c) for c in g.exterior.coords] for g in geoms(b['debris']) if g.geom_type == 'Polygon' and g.area > 0.5] if b.get('debris') is not None else [])
                 for b in blds],
           roads=[dict(id=r['id'], name=r['name'], w=r['w'], hw=r['hw'], pts=r['pts']) for r in roads],
           pieces=[dict(a=list(pc['a']), b=list(pc['b']), w=pc['w'], veh=pc['veh'], ped=pc['ped'], veh_reach=pc['veh_reach'], ped_reach=pc['ped_reach']) for pc in pieces],
           poles=poles, wires=wires_up, wires_down=wire_down, cars=cars, survivors=surv, drops=drops,
           isolated=[[list(c) for c in g.exterior.coords] for g in geoms(isolated) if g.geom_type == 'Polygon'])
json.dump(out, open('/home/claude/work/plan.json', 'w'), ensure_ascii=False)
from collections import Counter
print('damage', Counter(b['dmg'] for b in blds))
print('pieces', len(pieces), 'veh blocked', sum(not p['veh'] for p in pieces), 'unreachable', sum(not p['veh_reach'] for p in pieces))
print('cut-off buildings', sum(b['cut_off'] for b in blds), 'poles', len(poles), 'fallen', sum(p['fallen'] for p in poles), 'cars', Counter((c['kind'], c['state']) for c in cars))
print('survivors', len(surv), sum(s['n'] for s in surv), Counter(s['type'] for s in surv), 'drops', len(drops), 'launch', launch)
