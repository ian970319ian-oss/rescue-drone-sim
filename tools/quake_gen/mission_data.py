"""Mission table for the quake district: drop zones in visiting order, with NED / lat-lon and safe cruise altitude per leg.
Writes data/quake_drop_zones.csv (for quake_drop_mission.py and QGroundControl)."""
import json, math, csv
import numpy as np
from fly_dz import heightmap, hm_at

GT = json.load(open('/home/claude/work/dz/ground_truth.json'))
LAT0, LON0 = 22.99406046810325, 120.21579782496585      # world origin = H (from tainan_quake_yule.sdf)
R = 6378137.0
MIN_CRUISE, MARGIN, DROP_ALT = 30, 12, 12

def latlon(n, e):
    return LAT0 + math.degrees(n / R), LON0 + math.degrees(e / (R*math.cos(math.radians(LAT0))))

def corridor_max(hm, a, b, half=8):
    a, b = np.array(a, float), np.array(b, float); d = b - a; L = np.linalg.norm(d)
    if L < 1e-6: return float(hm_at(hm, a[0], a[1]))
    u = d / L; nrm = np.array([-u[1], u[0]])
    best = 0.0
    for s in np.linspace(0, 1, max(20, int(L/1.0))):
        for k in np.linspace(-half, half, 9):
            p = a + d*s + nrm*k; best = max(best, float(hm_at(hm, p[0], p[1])))
    return best

def column_max(hm, p, r=2.5):
    best = 0.0
    for dx in np.linspace(-r, r, 7):
        for dy in np.linspace(-r, r, 7):
            if dx*dx + dy*dy <= r*r: best = max(best, float(hm_at(hm, p[0]+dx, p[1]+dy)))
    return best

def main():
    hm = heightmap()
    print('origin column max height', column_max(hm, (0, 0), 4))
    drops = {d['id']: d for d in GT['drop_zones']}
    who = {}
    for g in GT['people']:
        if isinstance(g['drop_zone'], int): who.setdefault(g['drop_zone'], []).append(g['id'])
    # nearest-neighbour order from H (same as the demo video)
    order, cur, left = [], np.zeros(2), list(drops)
    while left:
        k = min(left, key=lambda i: math.hypot(drops[i]['x']-cur[0], drops[i]['y']-cur[1]))
        left.remove(k); order.append(k); cur = np.array([drops[k]['x'], drops[k]['y']])
    rows, prev = [], (0.0, 0.0)
    for step, k in enumerate(order + ['H'], 1):
        if k == 'H': x, y = 0.0, 0.0
        else: x, y = drops[k]['x'], drops[k]['y']
        c = corridor_max(hm, prev, (x, y))
        cruise = int(math.ceil(max(MIN_CRUISE, c + MARGIN)))
        col = column_max(hm, (x, y))
        lat, lon = latlon(y, x)
        rows.append(dict(order=step, drop_zone=('H' if k == 'H' else f'D{k}'), x_east_m=round(x, 2), y_north_m=round(y, 2),
                         north_m=round(y, 2), east_m=round(x, 2), lat=f'{lat:.7f}', lon=f'{lon:.7f}',
                         cruise_alt_m=cruise, highest_obstacle_on_leg_m=round(c, 1),
                         drop_alt_m=('' if k == 'H' else DROP_ALT), max_height_within_2_5m=round(col, 2),
                         serves_people=('' if k == 'H' else drops[k]['serves']),
                         clearance_m=('' if k == 'H' else drops[k]['clearance_m']),
                         wire_clearance_m=('' if k == 'H' else drops[k]['wire_clearance_m']),
                         survivor_groups=('' if k == 'H' else ' '.join(map(str, who.get(k, []))))))
        prev = (x, y)
    with open('/home/claude/work/repo_add/data/quake_drop_zones.csv', 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
    for r in rows: print(r['order'], r['drop_zone'], r['east_m'], r['north_m'], 'cruise', r['cruise_alt_m'], 'leg max', r['highest_obstacle_on_leg_m'], 'within2.5', r['max_height_within_2_5m'])
    tot = sum(math.hypot(a['x_east_m']-b['x_east_m'], a['y_north_m']-b['y_north_m']) for a, b in zip([dict(x_east_m=0, y_north_m=0)]+rows, rows))
    print('horizontal route', round(tot), 'm')

if __name__ == '__main__':
    main()
