"""Step 1: street-block model of the 育樂街 neighbourhood (west of 臺南一中) from OSM,
with row houses (透天厝) filled in where OSM has no buildings.  Output: district.json
Coordinates: same local ENU frame as the campus world (origin 22.999109, 120.219838)."""
import json, math, random
import numpy as np
from shapely.geometry import Polygon, LineString, Point, box, MultiPolygon
from shapely.ops import unary_union, linemerge, polygonize
from shapely import affinity
from osmload import load

OSM = '/mnt/user-data/uploads/Downloads/ncku_osm.osm'
AREA = box(-648, -650, -338, -330)          # 310 x 320 m
RNG = random.Random(20261215)

ROAD_W = {'primary': 18, 'secondary': 16, 'tertiary': 12, 'unclassified': 7, 'residential': 7,
          'living_street': 5, 'service': 4.5, 'pedestrian': 4}
def road_width(t):
    w = ROAD_W.get(t.get('highway'))
    if w is None: return None
    n = t.get('name', '')
    if n.endswith('弄'): w = 3.5
    elif n.endswith('巷') and w > 5: w = 5.5
    return w

def geoms(g):
    if g.is_empty: return []
    return list(g.geoms) if hasattr(g, 'geoms') else [g]

def build():
    nodes, ways, rels = load(OSM); W = {w[0]: w for w in ways}
    roads = []
    for id, t, pts in ways:
        if 'highway' not in t or len(pts) < 2: continue
        L = LineString(pts)
        if not L.intersects(AREA.buffer(30)): continue
        w = road_width(t)
        if w is None: continue
        roads.append(dict(id=id, name=t.get('name', ''), hw=t['highway'], w=w,
                          pts=[list(map(float, p)) for p in L.intersection(AREA.buffer(30)).coords] if L.intersection(AREA.buffer(30)).geom_type == 'LineString' else [list(p) for p in pts]))
    road_poly = unary_union([LineString(r['pts']).buffer(r['w']/2, cap_style=2) for r in roads])

    # existing OSM buildings (ways + multipolygon relations)
    blds = []
    def add_osm(P, t, oid):
        P = P.buffer(0)
        for g in geoms(P):
            if g.area < 15 or not AREA.contains(g.centroid): continue
            lv = t.get('building:levels')
            try: lv = int(float(lv))
            except: lv = None
            blds.append(dict(src='osm', id=oid, name=t.get('name', ''), kind=t.get('building', 'yes'), levels=lv, poly=g))
    for id, t, pts in ways:
        if 'building' in t and len(pts) > 2: add_osm(Polygon(pts), t, id)
    for id, t, mem in rels:
        if 'building' in t:
            outs = [LineString(W[r][2]) for ty, r, role in mem if ty == 'way' and role == 'outer' and r in W and len(W[r][2]) > 1]
            if outs: add_osm(unary_union(list(polygonize(linemerge(outs)))), t, 'r' + id)

    # areas where we must NOT add houses: schools, parks, parking, pitches, open grass, plazas
    no_fill = []
    for id, t, pts in ways:
        k = t.get('amenity') or t.get('landuse') or t.get('leisure')
        if len(pts) > 2 and k in ('parking', 'school', 'university', 'park', 'grass', 'pitch', 'garden', 'playground', 'motorcycle_parking', 'construction', 'fountain'):
            no_fill.append(Polygon(pts).buffer(0))
    for id, t, mem in rels:
        if t.get('amenity') in ('school', 'university') or t.get('leisure'):
            outs = [LineString(W[r][2]) for ty, r, role in mem if ty == 'way' and role == 'outer' and r in W and len(W[r][2]) > 1]
            if outs: no_fill += list(polygonize(linemerge(outs)))
    # 臺南一中 grounds: everything east of the 民族路一段18巷 / 17巷 line holds school buildings already mapped
    no_fill_u = unary_union(no_fill).intersection(AREA)

    occupied = unary_union([b['poly'] for b in blds]).buffer(1.2)
    free = AREA.buffer(-2).difference(road_poly.buffer(0.6)).difference(occupied).difference(no_fill_u)

    # row houses along every road frontage
    houses = []
    placed = unary_union([])
    for r in sorted(roads, key=lambda r: -r['w']):
        L = LineString(r['pts'])
        if L.length < 8: continue
        for side in (1, -1):
            off = L.parallel_offset(r['w']/2 + 0.8, 'left' if side == 1 else 'right', join_style=2)
            for seg in geoms(off):
                if seg.geom_type != 'LineString' or seg.length < 6: continue
                s = 0.0
                while s < seg.length - 4:
                    wlot = RNG.choice([4.2, 4.5, 4.8, 5.0, 5.5, 6.0])
                    depth = RNG.choice([11, 12, 13, 14, 15, 16])
                    p0 = np.array(seg.interpolate(s).coords[0]); p1 = np.array(seg.interpolate(min(s + wlot, seg.length)).coords[0])
                    d = p1 - p0; n = np.linalg.norm(d)
                    if n < 3.5: break
                    d /= n
                    # inward normal = away from the road centreline
                    nrm = np.array([-d[1], d[0]])
                    if L.distance(Point(p0 + nrm*2)) < L.distance(Point(p0)): nrm = -nrm
                    lot = Polygon([p0, p0 + d*n, p0 + d*n + nrm*depth, p0 + nrm*depth])
                    if free.contains(lot) and not placed.intersects(lot.buffer(-0.15)):
                        houses.append(lot); placed = placed.union(lot)
                        s += wlot
                    else:
                        s += 1.0
    # group adjacent lots into terraces later for meshing; levels: mostly 3-4 storeys, some 2 / 5
    for h in houses:
        lv = RNG.choices([2, 3, 4, 5], [1, 5, 4, 1.2])[0]
        blds.append(dict(src='fill', id=None, name='', kind='house', levels=lv, poly=h))
    for b in blds:
        if b['levels'] is None:
            b['levels'] = 4 if b['poly'].area < 250 else (3 if b['kind'] in ('school', 'university') else 4)
        b['h'] = round(b['levels']*3.3 + RNG.uniform(-0.3, 0.6), 2)
    return roads, blds, road_poly, no_fill_u

if __name__ == '__main__':
    roads, blds, road_poly, no_fill = build()
    print('roads', len(roads), 'osm bldgs', sum(b['src'] == 'osm' for b in blds), 'fill houses', sum(b['src'] == 'fill' for b in blds))
    json.dump(dict(roads=roads, blds=[dict({k: v for k, v in b.items() if k != 'poly'}, poly=[list(c) for c in b['poly'].exterior.coords]) for b in blds],
                   no_fill=[[list(c) for c in g.exterior.coords] for g in geoms(no_fill) if g.geom_type == 'Polygon']),
              open('/home/claude/work/district.json', 'w'), ensure_ascii=False)
