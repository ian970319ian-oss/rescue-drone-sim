"""Build the 3D disaster district from plan.json:
houses (透天厝 / big buildings), damage (pancake, partial collapse, leaning), rubble piles,
cars, scooters, utility poles + wires, people, trees, ground. Writes chunked DAE + collision OBJ + ground truth."""
import json, math, random, os
import numpy as np
from shapely.geometry import Polygon, Point, LineString, box as sbox
from shapely.ops import unary_union, nearest_points
from shapely.strtree import STRtree
from scipy.spatial import Delaunay
from meshlib import Mesh, rot_axis, rotz, unit, write_dae, write_obj, cell_uv

R = random.Random(2026)
PL = json.load(open('/home/claude/work/plan.json'))
X0, Y0, X1, Y1 = PL['area']
OUT = '/home/claude/work/dz'
WALLC = ['white', 'beige', 'pink', 'gray', 'bluegray', 'brown']
WALLW = [3, 3, 1.5, 2, 1.2, 1.2]
GF = ['shutter_g', 'shutter_g', 'shutter_b', 'shutter_gr', 'shop', 'door']
FH = 3.3

blds = PL['blds']
for b in blds:
    b['P'] = Polygon(b['poly']).buffer(0)
    if b['P'].geom_type != 'Polygon': b['P'] = max(b['P'].geoms, key=lambda g: g.area)
    b['P'] = b['P'].simplify(0.15)
tree = STRtree([b['P'] for b in blds])
for b in blds:
    b['lostP'] = Polygon(b['lost']).buffer(0) if b.get('lost') else None
roads = PL['roads']
road_lines = [LineString(r['pts']) for r in roads]
road_by_id = {r['id']: (r, LineString(r['pts'])) for r in roads}

def neighbour_cover(pt, self_i):
    """height up to which a party wall is hidden by a standing neighbour (0 = fully exposed)"""
    best = 0.0
    for j in tree.query(pt):
        if j == self_i: continue
        nb = blds[j]
        if not nb['P'].contains(pt): continue
        d = nb['dmg']
        if d in ('intact', 'cracked'): best = max(best, nb['h'])
        elif d == 'partial' and (nb.get('lostP') is None or not nb['lostP'].buffer(0.5).contains(pt)): best = max(best, nb['h'])
        # collapsed / leaning neighbours expose the wall completely
    return best

def ccw(coords):
    c = np.array(coords[:-1] if np.allclose(coords[0], coords[-1]) else coords, float)
    a = 0.5*np.sum(c[:, 0]*np.roll(c[:, 1], -1) - np.roll(c[:, 0], -1)*c[:, 1])
    return c if a > 0 else c[::-1]

# ------------------------------------------------------------------ building pieces
def walls(m, ring, z0, z1, levels, style, to_road, bi, front_cells=None, cut_edges=None, all_facade=False):
    """ring: CCW Nx2. Each edge: bays x floors of atlas cells."""
    to_road = np.asarray(to_road)
    n = len(ring); fh = (z1-z0)/max(levels, 1)
    fronts = []
    for i in range(n):
        p, q = ring[i], ring[(i+1) % n]; e = q-p; L = np.linalg.norm(e)
        if L < 0.3: continue
        nrm = np.array([e[1], -e[0]])/L
        mid = (p+q)/2
        cover = 0.0
        if cut_edges is not None and cut_edges(mid):
            kind = 'cut'
        else:
            cover = 0.0
            if bi is not None and blds[bi]['dmg'] != 'leaning':
                cover = min(neighbour_cover(Point(p + e*t + nrm*0.5), bi) for t in (0.1, 0.5, 0.9))
            if cover >= z1 - 0.05:
                continue                 # party wall fully hidden by an equally tall standing neighbour
            d = nrm @ to_road
            kind = 'front' if (d > 0.55 and L >= 2.5) else ('back' if d < -0.55 else 'side')
            if all_facade: kind = 'front' if kind == 'front' else 'allf'
            if cover > 0: kind = 'party'
        nb = max(1, int(round(L/4.2)))
        for f in range(levels):
            za, zb = z0+f*fh, z0+(f+1)*fh
            if zb <= cover + 0.01: continue
            fv0 = 0.0
            if za < cover: fv0 = (cover-za)/(zb-za); za = cover
            for k in range(nb):
                a = p + e*k/nb; b = p + e*(k+1)/nb
                if kind == 'cut': cell = 'interior' if f % 2 == 0 else 'broken'
                elif kind == 'front':
                    cell = (front_cells or {}).get(f) or (f'gf_{style["gf"]}' if f == 0 and not all_facade else f'fac_{style["col"]}_{style["types"][f % len(style["types"])]}')
                elif kind == 'allf': cell = f'fac_{style["col"]}_{"A" if (f+k) % 3 else "C"}'
                elif kind == 'back': cell = f'fac_{style["col"]}_C' if f > 0 else f'wall_{style["col"]}'
                elif kind == 'party': cell = f'wall_{style["col"]}'
                else: cell = f'wall_{style["col"]}'
                m.quad([a[0], a[1], za], [b[0], b[1], za], [b[0], b[1], zb], [a[0], a[1], zb], cell, fv=(fv0, 1))
        if kind == 'front': fronts.append((p, q, nrm, L))
    return fronts

def parapet(m, ring, z, hgt=0.9, t=0.15):
    n = len(ring)
    for i in range(n):
        p, q = ring[i], ring[(i+1) % n]; e = q-p; L = np.linalg.norm(e)
        if L < 0.3: continue
        nrm = np.array([e[1], -e[0]])/L; pi, qi = p-nrm*t, q-nrm*t
        m.quad([p[0], p[1], z], [q[0], q[1], z], [q[0], q[1], z+hgt], [p[0], p[1], z+hgt], 'parapet', fv=(0, 0.35))
        m.quad([qi[0], qi[1], z], [pi[0], pi[1], z], [pi[0], pi[1], z+hgt], [qi[0], qi[1], z+hgt], 'parapet', fv=(0, 0.35))
        m.quad([p[0], p[1], z+hgt], [q[0], q[1], z+hgt], [qi[0], qi[1], z+hgt], [pi[0], pi[1], z+hgt], 'parapet', fv=(0, 0.1))

def roof(m, P, z, cell):
    ring = ccw(P.exterior.coords)
    m.poly([[x, y, z] for x, y in ring], cell, normal=np.array([0, 0, 1.0]))

def bottom_cap(m, P, z, cell='slab'):
    ring = ccw(P.exterior.coords)[::-1]
    m.poly([[x, y, z] for x, y in ring], cell, normal=np.array([0, 0, -1.0]))

def ledges(m, fronts, levels, fh, z0=0.0):
    for p, q, nrm, L in fronts:
        if L < 2.5: continue
        e = (q-p)/L; R_ = np.c_[np.r_[e, 0], np.r_[nrm, 0], [0, 0, 1]]
        for f in range(1, levels):
            c = (p+q)/2 + nrm*0.35
            m.box([c[0], c[1], z0+f*fh], [L-0.1, 0.7, 0.14], R_, cells={'*': 'slab', '+z': 'slab', '-z': 'slab'})

def signboard(m, fronts, fh, z0=0.0, wide_road=True):
    if not fronts or R.random() > (0.45 if wide_road else 0.2): return
    p, q, nrm, L = max(fronts, key=lambda f: f[3]); e = (q-p)/L
    k = R.randrange(8); s = R.choice([0.15, 0.85])
    if R.random() < 0.6:   # vertical projecting sign
        c = p + e*L*s + nrm*0.65; R_ = np.c_[np.r_[nrm, 0], np.r_[e, 0], [0, 0, 1]]
        m.box([c[0], c[1], z0+fh*1.1+1.6], [1.0, 0.2, 3.0], R_, cells={'+y': f'vsign_{k}', '-y': f'vsign_{k}', '*': 'black'})
    else:                  # flat sign band on 2F
        c = (p+q)/2 + nrm*0.12; R_ = np.c_[np.r_[e, 0], np.r_[nrm, 0], [0, 0, 1]]
        m.box([c[0], c[1], z0+fh*0.92], [min(L-0.3, 4.2), 0.2, 0.9], R_, cells={'+y': f'sign_{k}', '*': 'black'})

def water_tank(m, x, y, z, blue=None):
    blue = R.random() < 0.5 if blue is None else blue
    m.box([x, y, z+0.2], [1.1, 1.1, 0.4], cells='crossarm')
    m.cylinder([x, y, z+0.4], [x, y, z+1.5], 0.5, 0.5, 8, 'tank_blue' if blue else 'tank_steel')

def rooftop_shed(m, P, z, to_road):
    c = np.array(P.centroid.coords[0]); v = np.asarray(to_road)
    half = sbox(-200, -200, 200, 200)
    # keep the half away from the road
    u = np.array([-v[1], v[0]])
    far = Polygon([c + v*1.0 + u*200, c + v*1.0 - u*200, c - v*200 - u*200, c - v*200 + u*200])
    S = P.buffer(-0.5).intersection(far)
    if S.is_empty or S.area < 8: return None
    if S.geom_type != 'Polygon': S = max(S.geoms, key=lambda g: g.area)
    S = S.simplify(0.2)
    ring = ccw(S.exterior.coords); tin = R.choice(['tin_blue', 'tin_white', 'tin_rust', 'tin_green', 'tin_blue'])
    hs = 2.6
    walls(m, ring, z, z+hs, 1, None, v, None, front_cells={0: tin}, cut_edges=lambda mid: False) if False else None
    n = len(ring)
    for i in range(n):
        p, q = ring[i], ring[(i+1) % n]
        if np.linalg.norm(q-p) < 0.3: continue
        m.quad([p[0], p[1], z], [q[0], q[1], z], [q[0], q[1], z+hs], [p[0], p[1], z+hs], tin)
    # single-pitch roof rising toward the road, with overhang
    S2 = S.buffer(0.35, join_style=2); ring2 = ccw(S2.exterior.coords)
    zz = lambda pt: z + hs + 0.12 + 0.12*((pt - c) @ v)
    m.poly([[x, y, zz(np.array([x, y]))] for x, y in ring2], tin, normal=unit([v[0]*-0.1, v[1]*-0.1, 1]))
    m.poly([[x, y, zz(np.array([x, y]))-0.04] for x, y in ring2[::-1]], tin, normal=np.array([0, 0, -1.0]))
    return S, hs

def make_style(b):
    big = b['P'].area > 350 or b['src'] == 'osm' and b['levels'] >= 5
    col = R.choices(WALLC, WALLW)[0]
    t = R.choice([['A'], ['A', 'B'], ['B', 'A'], ['A', 'C'], ['C', 'A', 'B']])
    return dict(col=col, gf=R.choice(GF), types=t, big=big)

def house(b, bi, h_override=None, front_x=False):
    """intact building mesh (local world coords). returns mesh, info"""
    m = Mesh(); P = b['P']; st = b['style']; h = h_override or b['h']; lv = b['levels']
    ring = ccw(P.exterior.coords)
    fcells = {}
    if front_x:
        for f in range(1, lv):
            if R.random() < 0.7: fcells[f] = f'fac_{st["col"]}_X'
    fronts = walls(m, ring, 0.0, h, lv, st, b['to_road'], bi, front_cells=fcells, all_facade=st['big'])
    roof(m, P, h, R.choice(['roof_a', 'roof_b', 'roof_green']) if not st['big'] else 'roof_a')
    parapet(m, ring, h)
    if not st['big']:
        ledges(m, fronts, lv, h/lv)
        signboard(m, fronts, h/lv, wide_road=True)
    shed = None
    if not st['big'] and R.random() < 0.5 and P.area > 25:
        shed = rooftop_shed(m, P, h, b['to_road'])
    # water tank on roof / shed
    if R.random() < (0.6 if not st['big'] else 0.9):
        if shed:
            sp = shed[0].representative_point(); water_tank(m, sp.x, sp.y, h + shed[1] + 0.3)
        else:
            sp = P.buffer(-1.0).representative_point() if not P.buffer(-1.0).is_empty else P.representative_point()
            water_tank(m, sp.x, sp.y, h)
    return m, dict(fronts=fronts, shed=shed[0] if shed else None)

def pancake(b, bi):
    """完全倒塌: floors stacked, offset & tilted, crushed wall strips between, roof stuff on top"""
    m = Mesh(); P = b['P']; st = b['style']; lv = max(2, b['levels']); H = b['h_after']
    v = np.array(b['to_road']); c = np.array(P.centroid.coords[0])
    gap = H/lv
    drift = np.zeros(2)
    for k in range(lv):
        z = 0.25 + k*gap
        drift += v*R.uniform(0.1, 0.5) + np.array([R.uniform(-0.3, 0.3), R.uniform(-0.3, 0.3)])
        S = P.buffer(R.uniform(-0.4, 0.3), join_style=2).simplify(0.2)
        if S.is_empty: S = P
        if S.geom_type != 'Polygon': S = max(S.geoms, key=lambda g: g.area)
        ring = ccw(S.exterior.coords)
        sub = Mesh()
        # slab
        sub.poly([[x, y, 0.18] for x, y in ring], 'slab', normal=np.array([0, 0, 1.0]))
        n = len(ring)
        for i in range(n):
            p, q = ring[i], ring[(i+1) % n]
            if np.linalg.norm(q-p) < 0.3: continue
            sub.quad([p[0], p[1], -0.18], [q[0], q[1], -0.18], [q[0], q[1], 0.18], [p[0], p[1], 0.18], 'broken', fv=(0.3, 0.6))
            # crushed facade strip below the slab (squashed windows)
            if k > 0 and R.random() < 0.75:
                hh = gap*R.uniform(0.45, 0.8)
                sub.quad([p[0], p[1], -0.18-hh], [q[0], q[1], -0.18-hh], [q[0], q[1], -0.18], [p[0], p[1], -0.18],
                         f'fac_{st["col"]}_{R.choice("AXC")}', fv=(0.2, 0.75))
        tilt = rot_axis([R.uniform(-1, 1), R.uniform(-1, 1), 0], math.radians(R.uniform(2, 9)))
        cz = np.array([c[0], c[1], 0.0])
        Mrot = tilt
        sub2 = Mesh(); sub2.merge(sub, M=Mrot, t=None)
        # rotate around the slab centre: p' = R(p - c) + c + drift + z
        for mat, parts in sub2.data.items():
            for prt in parts:
                prt[:, 0:3] -= (Mrot@cz) - cz
                prt[:, 0] += drift[0]; prt[:, 1] += drift[1]; prt[:, 2] += z
        m.merge(sub2)
    # roof remains: broken parapet pieces, tilted tank, fallen tin sheets
    top = 0.25 + (lv-1)*gap + 0.2
    ring = ccw(P.exterior.coords)
    for i in range(0, len(ring), 2):
        p, q = ring[i], ring[(i+1) % len(ring)]
        if R.random() < 0.5 and np.linalg.norm(q-p) > 1:
            mid = (p+q)/2 + drift; e = unit(np.r_[q-p, 0])
            Rm = rot_axis(e, math.radians(R.uniform(-40, 40))) @ np.c_[e, np.cross([0, 0, 1], e), [0, 0, 1]]
            m.box([mid[0], mid[1], top+0.4], [np.linalg.norm(q-p)*0.7, 0.15, 0.9], Rm, cells='parapet')
    if R.random() < 0.7:
        sp = np.array(P.representative_point().coords[0]) + drift
        axis = rot_axis([R.uniform(-1, 1), R.uniform(-1, 1), 0], math.radians(R.uniform(30, 90)))
        m.cylinder([sp[0], sp[1], top+0.5], np.array([sp[0], sp[1], top+0.5]) + axis@np.array([0, 0, 1.1]), 0.5, 0.5, 8, R.choice(['tank_blue', 'tank_steel']))
    for _ in range(R.randint(1, 3)):
        sp = np.array(P.representative_point().coords[0]) + drift + np.array([R.uniform(-3, 3), R.uniform(-3, 3)])
        Rm = rot_axis([R.uniform(-1, 1), R.uniform(-1, 1), 0], math.radians(R.uniform(10, 35))) @ rotz(R.uniform(0, 3.14))
        m.box([sp[0], sp[1], top+0.6], [3.0, 2.0, 0.04], Rm, cells=R.choice(['tin_blue', 'tin_rust', 'tin_white']))
    return m

def partial(b, bi):
    """局部倒塌: front part above the ground floor falls; slabs hang from the hinge into the street."""
    P = b['P']; lost = Polygon(b['lost']).buffer(0) if b.get('lost') else None
    if lost is None or lost.is_empty or lost.area < 3:
        m, info = house(b, bi, front_x=True); return m
    remain = P.difference(lost.buffer(0.01))
    if remain.is_empty: return pancake(b, bi)
    if remain.geom_type != 'Polygon': remain = max(remain.geoms, key=lambda g: g.area)
    remain = remain.simplify(0.15)
    lost_b = lost.boundary
    cut = lambda mid: P.exterior.distance(Point(mid)) > 0.25
    st = b['style']; h = b['h']; lv = b['levels']; fh = h/lv
    m = Mesh()
    ring = ccw(remain.exterior.coords)
    walls(m, ring, 0, h, lv, st, b['to_road'], bi, cut_edges=cut,
          front_cells={f: f'fac_{st["col"]}_X' for f in range(1, lv)}, all_facade=st['big'])
    roof(m, remain, h, 'roof_a'); parapet(m, ring, h)
    # exposed floor slabs on the cut face
    for f in range(1, lv+1):
        m.poly([[x, y, f*fh+0.01] for x, y in ring], 'slab', normal=np.array([0, 0, 1.0])) if False else None
    # ground floor stub of the lost part (crushed)
    if lost.geom_type != 'Polygon': lost = max(lost.geoms, key=lambda g: g.area)
    lr = ccw(lost.exterior.coords)
    stub = fh*R.uniform(0.35, 0.7)
    walls(m, lr, 0, stub, 1, st, b['to_road'], None, front_cells={0: 'broken'}, cut_edges=lambda mid: True)
    m.poly([[x, y, stub] for x, y in lr], 'broken', normal=np.array([0, 0, 1.0]))
    # hanging slabs
    v = np.array(b['to_road']); pts = np.array(lr); dv = pts@v
    hp = pts[np.argmin(dv)]; D = max(dv.max() - dv.min(), 1.0)
    axis = np.array([-v[1], v[0], 0.0])
    for f in range(1, lv+1):
        zf = f*fh
        theta = math.asin(min(0.98, max(0.05, (zf - stub - 0.2*f)/D))) * R.uniform(0.8, 1.0)
        Rm = rot_axis(axis, theta)
        sub = Mesh()
        sub.poly([[x, y, 0.12] for x, y in lr], 'slab', normal=np.array([0, 0, 1.0]))
        sub.poly([[x, y, -0.12] for x, y in lr[::-1]], 'interior', normal=np.array([0, 0, -1.0]))
        for i in range(len(lr)):
            p, q = lr[i], lr[(i+1) % len(lr)]
            if np.linalg.norm(q-p) < 0.3: continue
            sub.quad([p[0], p[1], -0.12], [q[0], q[1], -0.12], [q[0], q[1], 0.12], [p[0], p[1], 0.12], 'broken', fv=(0.3, 0.6))
            # dangling facade piece under the front edge
            nrm = np.array([q[1]-p[1], p[0]-q[0]]); nrm /= np.linalg.norm(nrm)+1e-9
            if nrm @ v > 0.5:
                sub.quad([p[0], p[1], -fh*0.6], [q[0], q[1], -fh*0.6], [q[0], q[1], -0.12], [p[0], p[1], -0.12], f'fac_{st["col"]}_X', fv=(0.35, 1))
        piv = np.array([hp[0], hp[1], zf])
        for mat, parts in sub.data.items():
            for prt in parts:
                prt[:, 0:3] = (prt[:, 0:3] - np.array([hp[0], hp[1], 0])) @ Rm.T + piv
                prt[:, 3:6] = prt[:, 3:6] @ Rm.T
        m.merge(sub)
    return m

def leaning(b, bi):
    m, info = house(b, bi, front_x=True)
    v = np.array(b['to_road']); pts = np.array(b['P'].exterior.coords)
    piv2 = pts[np.argmin(pts@v)]
    ang = math.radians(b['lean_deg']); Rm = rot_axis([-v[1], v[0], 0], ang)
    piv = np.array([piv2[0], piv2[1], -0.35])
    for mat, parts in m.data.items():
        for prt in parts:
            prt[:, 0:3] = (prt[:, 0:3] - piv) @ Rm.T + piv
            prt[:, 3:6] = prt[:, 3:6] @ Rm.T
    b['lean_R'] = Rm; b['lean_piv'] = piv
    return m, info

# ------------------------------------------------------------------ rubble
def rubble(poly, amp, seed):
    rr = np.random.default_rng(seed)
    P = poly
    if P.area < 1.5: return None, []
    bd = [np.array(P.exterior.interpolate(t, normalized=True).coords[0]) for t in np.linspace(0, 1, max(8, int(P.length/1.8)), endpoint=False)]
    minx, miny, maxx, maxy = P.bounds
    g = [np.array([x, y]) + rr.uniform(-0.4, 0.4, 2) for x in np.arange(minx, maxx, 1.8) for y in np.arange(miny, maxy, 1.8)]
    g = [p for p in g if P.contains(Point(p)) and P.exterior.distance(Point(p)) > 0.35]
    pts = np.array(bd + g)
    if len(pts) < 4: return None, []
    d = np.array([0.0]*len(bd) + [P.exterior.distance(Point(p)) for p in g])
    k = max(0.6, amp*0.8)
    z = amp*(1-np.exp(-d/k))*(0.7 + 0.6*rr.random(len(pts))) + 0.03
    z[:len(bd)] = 0.03
    tri = Delaunay(pts).simplices
    cen = pts[tri].mean(1)
    keep = np.array([P.contains(Point(c)) for c in cen]); tri = tri[keep]
    V = np.c_[pts, z]
    # smooth normals
    N = np.zeros_like(V)
    fn = np.cross(V[tri[:, 1]]-V[tri[:, 0]], V[tri[:, 2]]-V[tri[:, 0]])
    fn[fn[:, 2] < 0] *= -1
    for i in range(3): np.add.at(N, tri[:, i], fn)
    N /= np.linalg.norm(N, axis=1, keepdims=True)+1e-9
    m = Mesh()
    T = V[tri].reshape(-1, 3); TN = N[tri].reshape(-1, 3)
    # ensure CCW from above
    t0, t1, t2 = V[tri[:, 0]], V[tri[:, 1]], V[tri[:, 2]]
    flip = np.cross(t1-t0, t2-t0)[:, 2] < 0
    tri2 = tri.copy(); tri2[flip] = tri2[flip][:, ::-1]
    T = V[tri2].reshape(-1, 3); TN = N[tri2].reshape(-1, 3)
    m.tri_raw('rubble', T, TN, T[:, :2]/3.5)
    # scattered chunks lying on the pile
    height = lambda p: amp*(1-math.exp(-P.exterior.distance(Point(p))/k))*0.95 if P.contains(Point(p)) else 0
    n = int(np.clip(P.area/6, 3, 18))
    for i in range(n):
        p = np.array(P.representative_point().coords[0]) if i == 0 else None
        for _ in range(8):
            q = np.array([rr.uniform(minx, maxx), rr.uniform(miny, maxy)])
            if P.contains(Point(q)): p = q; break
        if p is None: continue
        zc = height(p)
        t = rr.random(); Rm = rot_axis(rr.normal(0, 1, 3)*[1, 1, 0.2], rr.uniform(0.2, 1.2)) @ rotz(rr.uniform(0, 6.28))
        if t < 0.45:
            s = rr.uniform(0.3, 1.1, 3)*[1, 1, 0.7]; m.box([p[0], p[1], zc+s[2]*0.3], s, Rm, cells=rr.choice(['broken', 'broken2', 'slab']))
        elif t < 0.7:
            s = [rr.uniform(1.0, 2.6), rr.uniform(0.7, 1.6), 0.16]
            m.box([p[0], p[1], zc+0.2], s, Rm, cells={'+z': rr.choice(['fac_white_A', 'fac_beige_C', 'wall_gray', 'slab', 'roof_a']), '*': 'broken'})
        elif t < 0.85:
            for _ in range(3):
                Rr = rot_axis(rr.normal(0, 1, 3), 1.2)
                m.box([p[0]+rr.uniform(-.3, .3), p[1]+rr.uniform(-.3, .3), zc+0.5], [0.035, 0.035, rr.uniform(1.0, 2.2)], Rr, cells='rebar')
        elif t < 0.93:
            m.box([p[0], p[1], zc+0.1], [rr.uniform(1.5, 2.6), 0.25, 0.06], Rm, cells='wood')
        else:
            m.box([p[0], p[1], zc+0.15], [rr.uniform(1.5, 2.8), rr.uniform(0.8, 1.0), 0.03], Rm, cells=rr.choice(['tin_blue', 'tin_rust', 'tin_white']))
    return m, (V, tri2)

# ------------------------------------------------------------------ vehicles
CAR_PROFILE = [(-2.2, 0.32), (2.2, 0.32), (2.22, 0.72), (1.25, 0.92), (0.6, 1.40), (-0.85, 1.42), (-1.7, 0.98), (-2.22, 0.92)]
CAR_SEG = ['black', 'car_front', None, 'car_glass', None, 'car_glass', None, 'car_rear']
def car_mesh(colour):
    m = Mesh(); W = 0.87
    prof = np.array(CAR_PROFILE)
    side_uv = lambda T: np.c_[cell_uv(f'carside_{colour}', (T[:, 0]+2.25)/4.5, (T[:, 2]-0.25)/1.25)]
    m.poly([[x, W, z] for x, z in prof[::-1]], f'carside_{colour}', normal=np.array([0, 1.0, 0]), uvfun=lambda T: np.c_[cell_uv(f'carside_{colour}', (2.25-T[:, 0])/4.5, (T[:, 2]-0.25)/1.25)])
    m.poly([[x, -W, z] for x, z in prof], f'carside_{colour}', normal=np.array([0, -1.0, 0]), uvfun=lambda T: np.c_[cell_uv(f'carside_{colour}', (T[:, 0]+2.25)/4.5, (T[:, 2]-0.25)/1.25)])
    n = len(prof)
    for i in range(n):
        a, b = prof[i], prof[(i+1) % n]; cell = CAR_SEG[i] or f'car_{colour}'
        m.quad([b[0], -W, b[1]], [a[0], -W, a[1]], [a[0], W, a[1]], [b[0], W, b[1]], cell)
    for x in (-1.35, 1.35):
        for y in (-0.8, 0.8):
            m.cylinder([x, y-0.11, 0.33], [x, y+0.11, 0.33], 0.32, 0.32, 8, 'black', cap_cell='tire')
    return m

SC_PROFILE = [(-0.85, 0.32), (0.55, 0.32), (0.62, 0.62), (0.72, 1.08), (0.55, 1.12), (0.38, 0.62), (-0.05, 0.55), (-0.15, 0.78), (-0.85, 0.8)]
def scooter_mesh(colour):
    m = Mesh(); W = 0.17; prof = np.array(SC_PROFILE)
    uvf = lambda flip: (lambda T: np.c_[cell_uv(f'scootside_{colour}', ((T[:, 0]+0.9)/1.7 if not flip else (T[:, 0]+0.9)/1.7), (T[:, 2]-0.3)/0.85)])
    m.poly([[x, W, z] for x, z in prof[::-1]], f'scootside_{colour}', normal=np.array([0, 1.0, 0]), uvfun=uvf(True))
    m.poly([[x, -W, z] for x, z in prof], f'scootside_{colour}', normal=np.array([0, -1.0, 0]), uvfun=uvf(False))
    for i in range(len(prof)):
        a, b = prof[i], prof[(i+1) % len(prof)]
        m.quad([b[0], -W, b[1]], [a[0], -W, a[1]], [a[0], W, a[1]], [b[0], W, b[1]], f'scoot_{colour}')
    m.box([-0.45, 0, 0.86], [0.75, 0.32, 0.12], cells='black')            # seat
    m.box([0.66, 0, 1.12], [0.06, 0.68, 0.05], cells='black')             # handlebar
    m.box([0.72, 0, 1.0], [0.08, 0.2, 0.12], cells='insulator')           # headlight
    for x in (-0.6, 0.62):
        m.cylinder([x, -0.06, 0.25], [x, 0.06, 0.25], 0.25, 0.25, 6, 'black', cap_cell='tire')
    return m

CAR_COLS = ['white', 'white', 'silver', 'silver', 'black', 'red', 'blue', 'yellow']
SC_COLS = ['white', 'red', 'blue', 'gray', 'gray', 'white']
def vehicle(o, rub_height):
    m = car_mesh(R.choice(CAR_COLS)) if o['kind'] == 'car' else scooter_mesh(R.choice(SC_COLS))
    yaw = o['yaw'] + (math.pi/2 if o['kind'] == 'scooter' else 0) + R.uniform(-0.15, 0.15)
    M = rotz(yaw); z = 0.0
    if o['state'] == 'overturned':
        M = rotz(yaw) @ rot_axis([1, 0, 0], math.pi if o['kind'] == 'car' else math.radians(88)); z = 1.45 if o['kind'] == 'car' else 0.18
    elif o['state'] == 'buried':
        M = rotz(yaw) @ rot_axis([R.uniform(-1, 1), R.uniform(-1, 1), 0], math.radians(R.uniform(12, 30)))
        z = rub_height(o['x'], o['y'])*0.55 - (0.3 if o['kind'] == 'car' else 0.1)
    elif o['kind'] == 'scooter' and R.random() < 0.25:   # knocked over by the shaking
        M = rotz(yaw) @ rot_axis([1, 0, 0], math.radians(84)); z = 0.17
    out = Mesh(); out.merge(m, M=M, t=np.array([o['x'], o['y'], z]))
    col = None
    if o['kind'] == 'car':
        col = (o['x'], o['y'], z, yaw, o['state'])
    return out, col

# ------------------------------------------------------------------ utility poles & wires
def road_dir_at(pole):
    r, L = road_by_id[pole['road']]
    s = L.project(Point(pole['x'], pole['y'])); a = np.array(L.interpolate(max(0, s-1)).coords[0]); b = np.array(L.interpolate(min(L.length, s+1)).coords[0])
    return unit(b-a)

def pole_mesh(transformer):
    m = Mesh()
    m.cylinder([0, 0, 0], [0, 0, 9.6], 0.17, 0.10, 8, 'pole', cap_cell='pole')
    m.box([0, 0, 8.7], [0.1, 1.9, 0.1], cells='crossarm')
    for y in (-0.8, 0.0, 0.8): m.box([0, y, 8.83], [0.08, 0.08, 0.16], cells='insulator')
    m.box([0, 0, 6.05], [0.12, 0.5, 0.08], cells='crossarm')                       # cable bracket
    m.box([0.13, 0, 2.2], [0.02, 0.22, 0.32], cells='insulator')                   # ID plate
    if transformer:
        m.cylinder([0.45, 0, 6.6], [0.45, 0, 7.6], 0.3, 0.3, 8, 'transformer')
        m.box([0.22, 0, 7.0], [0.3, 0.12, 0.08], cells='crossarm')
    return m

ATTACH = [(0, -0.8, 8.93), (0, 0.0, 8.93), (0, 0.8, 8.93), (0, -0.25, 6.0), (0, 0.25, 6.0)]
WIRE_W = [0.035, 0.035, 0.035, 0.06, 0.06]
def wire(m, a, b, w, sag, n=10, to_ground=False):
    a, b = np.asarray(a, float), np.asarray(b, float)
    pts = []
    for i in range(n+1):
        t = i/n; p = a + (b-a)*t; p[2] -= sag*4*t*(1-t); pts.append(p)
    for p, q in zip(pts, pts[1:]):
        d = unit(q-p); s1 = unit(np.cross(d, [0, 0, 1])) * w/2; s2 = np.array([0, 0, w/2])
        for s in (s1, s2):
            m.quad(p-s, q-s, q+s, p+s, 'wire'); m.quad(q-s, p-s, p+s, q+s, 'wire')

# ------------------------------------------------------------------ people
SHIRTS = ['red', 'yellow', 'blue', 'white', 'green', 'orange', 'white', 'blue']
PANTS = ['jeans', 'jeans', 'khaki', 'darkp']
def person(pose='stand', wave=False):
    m = Mesh(); sh = f'cloth_{R.choice(SHIRTS)}'; pa = f'cloth_{R.choice(PANTS)}'
    if pose in ('stand', 'wave'):
        for y in (-0.1, 0.1): m.box([0, y, 0.42], [0.15, 0.14, 0.84], cells=pa)
        m.box([0, 0, 0.9], [0.2, 0.36, 0.16], cells=pa)
        m.box([0, 0, 1.24], [0.22, 0.42, 0.56], cells=sh)
        m.box([0, 0, 1.64], [0.2, 0.18, 0.24], cells='skin'); m.box([-0.01, 0, 1.79], [0.22, 0.2, 0.07], cells='hair')
        m.box([0, -0.27, 1.2], [0.1, 0.1, 0.56], cells=sh)
        if wave or pose == 'wave':
            m.box([0, 0.33, 1.78], [0.1, 0.1, 0.62], rot_axis([1, 0, 0], math.radians(-18)), cells=sh)
            m.box([0, 0.42, 2.12], [0.09, 0.09, 0.14], cells='skin')
        else:
            m.box([0, 0.27, 1.2], [0.1, 0.1, 0.56], cells=sh)
    elif pose == 'sit':
        for y in (-0.1, 0.1): m.box([0.3, y, 0.1], [0.6, 0.14, 0.15], cells=pa)
        m.box([0, 0, 0.45], [0.22, 0.42, 0.56], cells=sh)
        m.box([0, 0, 0.86], [0.2, 0.18, 0.24], cells='skin'); m.box([-0.01, 0, 1.0], [0.22, 0.2, 0.07], cells='hair')
        for y in (-0.27, 0.27): m.box([0.12, y, 0.45], [0.1, 0.1, 0.5], rot_axis([0, 1, 0], 0.5), cells=sh)
    elif pose == 'lie':
        for y in (-0.1, 0.1): m.box([-0.6, y, 0.08], [0.84, 0.14, 0.15], cells=pa)
        m.box([0.1, 0, 0.12], [0.6, 0.42, 0.22], cells=sh)
        m.box([0.55, 0, 0.12], [0.24, 0.18, 0.2], cells='skin')
        m.box([0.15, 0.32, 0.1], [0.5, 0.1, 0.1], rot_axis([0, 0, 1], 0.4), cells=sh)
        m.box([0.4, -0.35, 0.25], [0.5, 0.1, 0.1], rot_axis([0, 1, 0], -0.8), cells=sh)   # arm raised
    return m

# ------------------------------------------------------------------ trees
def tree_mesh(h, r):
    m = Mesh()
    m.cylinder([0, 0, 0], [0, 0, h*0.55], 0.18, 0.13, 6, 'bark')
    # low-poly crown (two stacked rings)
    zc = h*0.62; rings = [(zc - r*0.6, r*0.75), (zc + r*0.1, r), (zc + r*0.7, r*0.6)]
    k = 8; ang = np.linspace(0, 2*np.pi, k+1)
    pts = [[np.array([rr*math.cos(a), rr*math.sin(a), z]) for a in ang] for z, rr in rings]
    bot = np.array([0, 0, zc - r*0.85]); top = np.array([0, 0, zc + r*1.0])
    for i in range(k):
        m.quad(pts[0][i], pts[0][i+1], pts[1][i+1], pts[1][i], 'leaves'); m.quad(pts[1][i], pts[1][i+1], pts[2][i+1], pts[2][i], 'leaves')
        m.tri_raw('atlas', [pts[2][i], pts[2][i+1], top], np.tile(unit(np.cross(pts[2][i+1]-pts[2][i], top-pts[2][i])), (3, 1)), np.array([cell_uv('leaves', 0, 0), cell_uv('leaves', 1, 0), cell_uv('leaves', 0.5, 1)]))
        m.tri_raw('atlas', [pts[0][i+1], pts[0][i], bot], np.tile(unit(np.cross(pts[0][i]-pts[0][i+1], bot-pts[0][i+1])), (3, 1)), np.array([cell_uv('leaves', 0, 0), cell_uv('leaves', 1, 0), cell_uv('leaves', 0.5, 1)]))
    return m

# ================================================================== main
def main():
    os.makedirs(f'{OUT}/meshes', exist_ok=True)
    LX, LY = PL['launch']['x'], PL['launch']['y']
    GX = np.linspace(X0, X1, 4); GY = np.linspace(Y0, Y1, 4)
    def chunk_of(x, y):
        i = int(np.clip(np.searchsorted(GX, x)-1, 0, 2)); j = int(np.clip(np.searchsorted(GY, y)-1, 0, 2)); return (i, j)
    chunks = {(i, j): Mesh() for i in range(3) for j in range(3)}
    coll = []      # collision triangles (world coords)
    gt = dict(people=[], cars=[], buildings=[], poles=[], drop_zones=[], blocked_roads=[])
    stats = {}

    def coll_prism(poly, z0, z1, M=None, piv=None):
        ring = ccw(poly.exterior.coords) if hasattr(poly, 'exterior') else poly
        cm = Mesh()
        for i in range(len(ring)):
            p, q = ring[i], ring[(i+1) % len(ring)]
            cm.quad([p[0], p[1], z0], [q[0], q[1], z0], [q[0], q[1], z1], [p[0], p[1], z1], 'slab')
        cm.poly([[x, y, z1] for x, y in ring], 'slab', normal=np.array([0, 0, 1.0]))
        T = np.vstack(list(cm.arrays().values()))[:, 0:3]
        if M is not None: T = (T - piv)@M.T + piv
        coll.append(T)

    # rubble height lookup (for vehicles / people)
    rubble_polys = []
    # ---- buildings
    for bi, b in enumerate(blds):
        b['style'] = make_style(b)
    for bi, b in enumerate(blds):
        c = b['P'].centroid; ch = chunk_of(c.x, c.y)
        d = b['dmg']
        if d in ('intact', 'cracked'):
            m, info = house(b, bi, front_x=(d == 'cracked'))
            coll_prism(b['P'].simplify(0.4), 0, b['h']+0.9)
        elif d == 'leaning':
            m, info = leaning(b, bi)
            coll_prism(b['P'].simplify(0.4), -0.35, b['h']+0.9, b['lean_R'], b['lean_piv'])
        elif d == 'partial':
            m = partial(b, bi)
            rem = b['P'].difference(Polygon(b['lost']).buffer(0.01)) if b.get('lost') else b['P']
            if not rem.is_empty:
                if rem.geom_type != 'Polygon': rem = max(rem.geoms, key=lambda g: g.area)
                coll_prism(rem.simplify(0.4), 0, b['h']+0.9)
        else:
            m = pancake(b, bi)
            coll_prism(b['P'].simplify(0.4), 0, b['h_after']+0.3)
        chunks[ch].merge(m)
        stats[d] = stats.get(d, 0) + m.ntri()
        # debris piles
        amp = dict(collapsed=min(3.0, 0.9 + b['h']*0.11), partial=1.7, leaning=0.6).get(d, 0)
        for k, dp in enumerate(b['debris']):
            DP = Polygon(dp).buffer(0)
            if DP.is_empty: continue
            if DP.geom_type != 'Polygon': DP = max(DP.geoms, key=lambda g: g.area)
            DP = DP.simplify(0.3)
            rm, (V, tri) = rubble(DP, amp, bi*10+k)
            if rm is None: continue
            chunks[ch].merge(rm); stats['rubble'] = stats.get('rubble', 0) + rm.ntri()
            coll.append(V[tri].reshape(-1, 3)); rubble_polys.append((DP, amp))
        gt['buildings'].append(dict(id=b['id'], src=b['src'], name=b['name'], damage=d, levels=b['levels'], height=b['h'], height_now=b['h_after'],
                                    footprint=[[round(x-LX, 2), round(y-LY, 2)] for x, y in b['P'].exterior.coords], cut_off=b['cut_off']))
    rub_tree = STRtree([p for p, a in rubble_polys])
    def rub_height(x, y):
        P = Point(x, y); best = 0.0
        for j in rub_tree.query(P):
            poly, amp = rubble_polys[j]
            if poly.contains(P): best = max(best, amp*(1-math.exp(-poly.exterior.distance(P)/max(0.6, amp*0.8))))
        return best

    # ---- vehicles
    for o in PL['cars']:
        if not (X0+1 < o['x'] < X1-1 and Y0+1 < o['y'] < Y1-1): continue
        m, col = vehicle(o, rub_height)
        chunks[chunk_of(o['x'], o['y'])].merge(m); stats['vehicles'] = stats.get('vehicles', 0) + m.ntri()
        if col:
            x, y, z, yaw, state = col
            cm = Mesh(); cm.box([x, y, z + (0.75 if state != 'overturned' else -0.7)], [4.4, 1.8, 1.1], rotz(yaw)); coll.append(np.vstack(list(cm.arrays().values()))[:, 0:3])
        gt['cars'].append(dict(kind=o['kind'], state=o['state'], x=round(o['x']-LX, 2), y=round(o['y']-LY, 2)))

    # ---- poles & wires
    poles = PL['poles']
    for k, p in enumerate(poles):
        if not (X0 < p['x'] < X1 and Y0 < p['y'] < Y1): continue
        d = road_dir_at(p); yaw = math.atan2(d[1], d[0])        # crossarm perpendicular to the lane
        pm = pole_mesh(k % 3 == 0)
        if p['fallen']:
            fd = p['fall_dir']; fall = np.array([math.cos(fd), math.sin(fd), 0])
            Rm = rot_axis(np.cross([0, 0, 1], fall), math.radians(R.uniform(74, 84))) @ rotz(yaw)
            t = np.array([p['x'], p['y'], 0.0])
            p['R'] = Rm
            cm = Mesh(); cm.merge(pm, M=Rm, t=t); chunks[chunk_of(p['x'], p['y'])].merge(cm)
            cb = Mesh(); cb.box(t + Rm@np.array([0, 0, 4.8]), [0.35, 0.35, 9.6], Rm); coll.append(np.vstack(list(cb.arrays().values()))[:, 0:3])
        else:
            Rm = rotz(yaw); p['R'] = Rm
            cm = Mesh(); cm.merge(pm, M=Rm, t=np.array([p['x'], p['y'], 0])); chunks[chunk_of(p['x'], p['y'])].merge(cm)
            cb = Mesh(); cb.box([p['x'], p['y'], 4.8], [0.35, 0.35, 9.6]); coll.append(np.vstack(list(cb.arrays().values()))[:, 0:3])
        gt['poles'].append(dict(x=round(p['x']-LX, 2), y=round(p['y']-LY, 2), fallen=p['fallen']))
        stats['poles'] = stats.get('poles', 0) + pm.ntri()
    def attach(p, k):
        return np.array([p['x'], p['y'], 0]) + p['R']@np.array(ATTACH[k])
    wm_count = 0
    for a, c in PL['wires'] + PL['wires_down']:
        pa, pc = poles[a], poles[c]
        L = math.hypot(pa['x']-pc['x'], pa['y']-pc['y'])
        down = pa['fallen'] or pc['fallen']
        m = Mesh()
        for k in range(5):
            A = attach(pa, k); B0 = attach(pc, k)
            # pair crossarm ends without crossing
            if k < 3:
                alt = attach(pc, 2-k)
                B = B0 if np.linalg.norm(A-B0) <= np.linalg.norm(A-alt) else alt
            else:
                alt = attach(pc, 7-k); B = B0 if np.linalg.norm(A-B0) <= np.linalg.norm(A-alt) else alt
            sag = 0.25 + 0.012*L + (0.0 if not down else 0.0)
            if down:
                # the end on the fallen pole lies near the ground: let it droop
                if pa['fallen']: A[2] = max(0.3, A[2])
                if pc['fallen']: B[2] = max(0.3, B[2])
                sag = 0.6 + 0.02*L
            wire(m, A, B, WIRE_W[k], sag)
        mid = ((pa['x']+pc['x'])/2, (pa['y']+pc['y'])/2)
        chunks[chunk_of(*mid)].merge(m); wm_count += m.ntri()
    stats['wires'] = wm_count

    # ---- people (ground truth)
    def bld_at(x, y):
        P = Point(x, y)
        for j in tree.query(P):
            if blds[j]['P'].contains(P): return blds[j]
        return None
    for si, s in enumerate(PL['survivors']):
        x, y = s['x'], s['y']
        group = []
        if s['type'] == 'roof':
            b = bld_at(x, y)
            base_z = b['h'] if b else s['z']
            for k in range(s['n']):
                ox, oy = R.uniform(-1.2, 1.2), R.uniform(-1.2, 1.2)
                px_, py_ = x+ox, y+oy
                if b is not None and not b['P'].buffer(-0.4).contains(Point(px_, py_)): px_, py_ = x, y
                pm = person('wave' if k == 0 or R.random() < 0.5 else 'stand')
                M = rotz(R.uniform(0, 6.28)); t = np.array([px_, py_, base_z])
                if b is not None and b['dmg'] == 'leaning':
                    Rl, piv = b['lean_R'], b['lean_piv']; t = (t - piv)@Rl.T + piv; M = Rl@M
                mm = Mesh(); mm.merge(pm, M=M, t=t); chunks[chunk_of(x, y)].merge(mm)
                group.append(dict(x=round(float(t[0]-LX), 2), y=round(float(t[1]-LY), 2), z=round(float(t[2]), 2), pose='wave' if k == 0 else 'stand'))
        elif s['type'] == 'street':
            for k in range(s['n']):
                pose = R.choice(['stand', 'stand', 'sit', 'wave', 'lie']) if k else 'wave'
                px_, py_ = x+R.uniform(-1.5, 1.5), y+R.uniform(-1.5, 1.5)
                z = rub_height(px_, py_)
                mm = Mesh(); mm.merge(person(pose), M=rotz(R.uniform(0, 6.28)), t=np.array([px_, py_, z])); chunks[chunk_of(x, y)].merge(mm)
                group.append(dict(x=round(px_-LX, 2), y=round(py_-LY, 2), z=round(z, 2), pose=pose))
        else:   # trapped beside / under debris
            z = rub_height(x, y)*0.6
            yaw = R.uniform(0, 6.28)
            mm = Mesh(); mm.merge(person('lie'), M=rotz(yaw), t=np.array([x, y, z])); chunks[chunk_of(x, y)].merge(mm)
            # slab over the legs
            leg = np.array([x, y]) + np.array([math.cos(yaw), math.sin(yaw)])*-0.6
            sl = Mesh(); sl.box([leg[0], leg[1], z+0.35], [1.6, 1.3, 0.18], rotz(yaw+0.4)@rot_axis([1, 0, 0], 0.25), cells={'+z': 'slab', '*': 'broken'})
            chunks[chunk_of(x, y)].merge(sl)
            group.append(dict(x=round(x-LX, 2), y=round(y-LY, 2), z=round(z, 2), pose='lie_trapped'))
        gt['people'].append(dict(id=si+1, type=s['type'], note=s['note'], count=len(group), persons=group,
                                 drop_zone=(s['drop']+1 if isinstance(s.get('drop'), int) else s.get('drop'))))
    for k, d in enumerate(PL['drops']):
        gt['drop_zones'].append(dict(id=k+1, x=round(d['x']-LX, 2), y=round(d['y']-LY, 2), clearance_m=round(d['clearance'], 2), wire_clearance_m=round(d['wire'], 2), serves=d['serves']))
    for pc in PL['pieces']:
        if not pc['veh']: gt['blocked_roads'].append([[round(pc['a'][0]-LX, 2), round(pc['a'][1]-LY, 2)], [round(pc['b'][0]-LX, 2), round(pc['b'][1]-LY, 2)]])

    # ---- trees in green areas
    D = json.load(open('/home/claude/work/district.json'))
    green = unary_union([Polygon(g).buffer(0) for g in D['no_fill']])
    occ = unary_union([b['P'] for b in blds]).buffer(3).union(unary_union(road_lines).buffer(4))
    rr = np.random.default_rng(3); ntree = 0
    for _ in range(4000):
        if ntree >= 60: break
        x, y = rr.uniform(X0+3, X1-3), rr.uniform(Y0+3, Y1-3)
        P = Point(x, y)
        if green.contains(P) and not occ.contains(P):
            h = rr.uniform(6, 10); r = rr.uniform(2.0, 3.4)
            tm = tree_mesh(h, r); mm = Mesh(); mm.merge(tm, M=rotz(rr.uniform(0, 6.28)), t=np.array([x, y, 0])); chunks[chunk_of(x, y)].merge(mm)
            occ = occ.union(P.buffer(r+1)); ntree += 1
    stats['trees'] = ntree

    # ---- ground
    gm = Mesh()
    ext = sbox(X0-25, Y0-25, X1+25, Y1+25)
    def flat(geom, z, mat, scale):
        geoms = list(geom.geoms) if hasattr(geom, 'geoms') else [geom]
        for g in geoms:
            if g.geom_type != 'Polygon' or g.area < 0.5: continue
            ring = ccw(g.exterior.coords); holes = [ccw(h.coords)[::-1] for h in g.interiors]
            gm.poly([[x, y, z] for x, y in ring], None, mat=mat, normal=np.array([0, 0, 1.0]),
                    uvfun=lambda T: T[:, :2]/scale, holes=[[[x, y, z] for x, y in h] for h in holes])
    road_poly = unary_union([LineString(r['pts']).buffer(r['w']/2, cap_style=2) for r in roads]).intersection(ext)
    flat(ext.difference(road_poly).difference(green), 0.0, 'paving', 6.0)
    flat(green.intersection(ext).difference(road_poly), 0.01, 'grass', 8.0)
    flat(road_poly, 0.02, 'asphalt', 8.0)

    # ---- export (world origin = launch point H)
    off = (-LX, -LY, 0)
    total = 0
    for (i, j), m in chunks.items():
        arr = m.arrays()
        nv, nt = write_dae(f'{OUT}/meshes/zone_{i}_{j}.dae', arr, off); total += nt
        print(f'zone_{i}_{j}: {nt} tris')
    nv, nt = write_dae(f'{OUT}/meshes/ground.dae', gm.arrays(), off); print('ground', nt)
    cv, ct = write_obj(f'{OUT}/meshes/collision.obj', np.vstack(coll), off); print('collision', ct, 'tris')
    gt['frame'] = 'world ENU, metres; origin = launch point H (指揮所／起降點)'
    json.dump(gt, open(f'{OUT}/ground_truth.json', 'w'), ensure_ascii=False, indent=1)
    print('visual tris', total, stats)

if __name__ == '__main__':
    main()
