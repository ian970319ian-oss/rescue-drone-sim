"""Small mesh toolkit: triangle soup per material, atlas UVs, primitives, DAE/OBJ export."""
import numpy as np, json
import mapbox_earcut as earcut

AT = json.load(open('/home/claude/work/dz/atlas.json'))
CELL, NA = AT['cell'], AT['n']; SIZE = CELL*NA; INSET = 3.0

def cell_uv(name, fu, fv):
    """fu, fv in [0,1] inside cell (fv=0 bottom of the cell image) -> atlas uv (OpenGL, v up)"""
    k = AT['cells'][name]; r, c = divmod(k, NA)
    u = (c*CELL + INSET + np.asarray(fu)*(CELL-2*INSET)) / SIZE
    v = 1 - (r*CELL + INSET + (1-np.asarray(fv))*(CELL-2*INSET)) / SIZE
    return u, v

def unit(v):
    v = np.asarray(v, float); n = np.linalg.norm(v); return v/n if n > 1e-12 else v

class Mesh:
    def __init__(self):
        self.data = {}          # material -> list of (9 floats per vertex rows)
    def _add(self, mat, P, N, UV):
        self.data.setdefault(mat, []).append(np.hstack([P, N, UV]).astype(np.float64))
    def tri_raw(self, mat, P, N, UV):
        self._add(mat, np.asarray(P, float).reshape(-1, 3), np.asarray(N, float).reshape(-1, 3), np.asarray(UV, float).reshape(-1, 2))
    def quad(self, a, b, c, d, cell, fu=(0, 1), fv=(0, 1), mat='atlas'):
        """a b c d counter-clockwise seen from the front; a=bottom-left d=top-left"""
        a, b, c, d = map(lambda x: np.asarray(x, float), (a, b, c, d))
        n = unit(np.cross(b-a, d-a))
        if not np.any(n): n = unit(np.cross(c-b, a-b))
        uvs = [cell_uv(cell, fu[0], fv[0]), cell_uv(cell, fu[1], fv[0]), cell_uv(cell, fu[1], fv[1]), cell_uv(cell, fu[0], fv[1])]
        P = np.array([a, b, c, a, c, d]); UV = np.array([uvs[0], uvs[1], uvs[2], uvs[0], uvs[2], uvs[3]])
        self._add(mat, P, np.tile(n, (6, 1)), UV)
    def poly(self, pts3, cell, mat='atlas', normal=None, uvfun=None, holes=()):
        """planar polygon (list of 3D points, CCW seen from the normal side) via earcut on its best 2D projection"""
        P = np.asarray(pts3, float)
        allp = [P] + [np.asarray(h, float) for h in holes]
        A = np.vstack(allp)
        n = normal if normal is not None else unit(np.cross(P[1]-P[0], P[2]-P[0]))
        k = int(np.argmax(np.abs(n))); ax = [i for i in range(3) if i != k]
        rings = np.cumsum([len(x) for x in allp]).astype(np.uint32)
        idx = earcut.triangulate_float64(A[:, ax], rings)
        if len(idx) == 0: return
        T = A[idx]
        # fix winding to match normal
        t0 = T[0::3]; t1 = T[1::3]; t2 = T[2::3]
        cr = np.cross(t1-t0, t2-t0); flip = (cr @ np.asarray(n)) < 0
        T = T.reshape(-1, 3, 3); T[flip] = T[flip][:, ::-1]; T = T.reshape(-1, 3)
        if uvfun is None:
            lo, hi = A[:, ax].min(0), A[:, ax].max(0); f = (T[:, ax]-lo)/np.maximum(hi-lo, 1e-6)
            u, v = cell_uv(cell, f[:, 0], f[:, 1]); UV = np.c_[u, v]
        else:
            UV = uvfun(T)
        self._add(mat, T, np.tile(unit(n), (len(T), 1)), UV)
    def box(self, c, size, R=np.eye(3), cells='slab', fu=(0, 1), fv=(0, 1)):
        """cells: str or dict with keys +x -x +y -y +z -z"""
        c = np.asarray(c, float); hx, hy, hz = np.asarray(size, float)/2
        def corner(sx, sy, sz): return c + R@np.array([sx*hx, sy*hy, sz*hz])
        faces = {'+x': [(1,-1,-1),(1,1,-1),(1,1,1),(1,-1,1)], '-x': [(-1,1,-1),(-1,-1,-1),(-1,-1,1),(-1,1,1)],
                 '+y': [(1,1,-1),(-1,1,-1),(-1,1,1),(1,1,1)], '-y': [(-1,-1,-1),(1,-1,-1),(1,-1,1),(-1,-1,1)],
                 '+z': [(-1,-1,1),(1,-1,1),(1,1,1),(-1,1,1)], '-z': [(-1,1,-1),(1,1,-1),(1,-1,-1),(-1,-1,-1)]}
        mirror = np.linalg.det(R) < 0
        for f, cs in faces.items():
            if mirror: cs = cs[::-1]
            cl = cells if isinstance(cells, str) else cells.get(f, cells.get('*', 'slab'))
            if cl is None: continue
            self.quad(*[corner(*x) for x in cs], cl, fu, fv)
    def cylinder(self, p0, p1, r0, r1, sides, cell, cap_cell=None, cap=True):
        p0, p1 = np.asarray(p0, float), np.asarray(p1, float); ax = unit(p1-p0)
        t = unit(np.cross(ax, [0, 0, 1] if abs(ax[2]) < 0.9 else [1, 0, 0])); b = np.cross(ax, t)
        ang = np.linspace(0, 2*np.pi, sides+1)
        ring0 = [p0 + r0*(np.cos(a)*t + np.sin(a)*b) for a in ang]; ring1 = [p1 + r1*(np.cos(a)*t + np.sin(a)*b) for a in ang]
        for i in range(sides):
            self.quad(ring0[i], ring0[i+1], ring1[i+1], ring1[i], cell, (i/sides, (i+1)/sides), (0, 1))
        if cap:
            cc = cap_cell or cell
            self.poly(ring1[:-1], cc, normal=ax); self.poly(ring0[:-1][::-1], cc, normal=-ax)
    def merge(self, other, M=None, t=None):
        for mat, parts in other.data.items():
            for p in parts:
                q = p.copy()
                if M is not None:
                    q[:, 0:3] = q[:, 0:3]@M.T; q[:, 3:6] = q[:, 3:6]@M.T
                if t is not None: q[:, 0:3] += t
                self.data.setdefault(mat, []).append(q)
    def arrays(self):
        return {m: np.vstack(p) for m, p in self.data.items() if p}
    def ntri(self):
        return sum(len(np.vstack(p))//3 for p in self.data.values() if p)

def rot_axis(axis, ang):
    a = unit(axis); x, y, z = a; c, s = np.cos(ang), np.sin(ang); C1 = 1-c
    return np.array([[c+x*x*C1, x*y*C1-z*s, x*z*C1+y*s], [y*x*C1+z*s, c+y*y*C1, y*z*C1-x*s], [z*x*C1-y*s, z*y*C1+x*s, c+z*z*C1]])
def rotz(a): return rot_axis([0, 0, 1], a)

MATS = dict(atlas='textures/atlas.png', rubble='textures/rubble.jpg', asphalt='textures/asphalt.jpg', paving='textures/paving.jpg', grass='textures/grass.jpg')

def write_dae(path, arrays, offset=(0, 0, 0)):
    off = np.array([offset[0], offset[1], offset[2]])
    allv = np.vstack(list(arrays.values()))
    P = np.round(allv[:, 0:3] + off, 3); N = np.round(allv[:, 3:6], 3); UV = np.round(allv[:, 6:8], 5)
    up, ip = np.unique(P, axis=0, return_inverse=True); un, inn = np.unique(N, axis=0, return_inverse=True); uu, iu = np.unique(UV, axis=0, return_inverse=True)
    ip, inn, iu = ip.ravel(), inn.ravel(), iu.ravel()
    fl = lambda a, fmt: ' '.join(fmt % v for v in a.ravel())
    out = ['<?xml version="1.0" encoding="utf-8"?>',
           '<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">',
           '<asset><contributor><authoring_tool>rescue-drone-sim disaster_yule build3d.py</authoring_tool><copyright>Street and building data (c) OpenStreetMap contributors (ODbL)</copyright></contributor><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>',
           '<library_images>']
    mats = list(arrays.keys())
    for m in mats: out.append(f'<image id="img_{m}"><init_from>{MATS[m]}</init_from></image>')
    out.append('</library_images><library_effects>')
    for m in mats:
        out.append(f'<effect id="fx_{m}"><profile_COMMON><newparam sid="surf_{m}"><surface type="2D"><init_from>img_{m}</init_from></surface></newparam>'
                   f'<newparam sid="samp_{m}"><sampler2D><source>surf_{m}</source></sampler2D></newparam>'
                   f'<technique sid="common"><lambert><ambient><color>1 1 1 1</color></ambient><diffuse><texture texture="samp_{m}" texcoord="UVSET0"/></diffuse></lambert></technique></profile_COMMON></effect>')
    out.append('</library_effects><library_materials>')
    for m in mats: out.append(f'<material id="mat_{m}" name="{m}"><instance_effect url="#fx_{m}"/></material>')
    out.append('</library_materials><library_geometries><geometry id="geom"><mesh>')
    out.append(f'<source id="pos"><float_array id="pos-a" count="{up.size}">{fl(up, "%.3f")}</float_array><technique_common><accessor source="#pos-a" count="{len(up)}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>')
    out.append(f'<source id="nrm"><float_array id="nrm-a" count="{un.size}">{fl(un, "%.3f")}</float_array><technique_common><accessor source="#nrm-a" count="{len(un)}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>')
    out.append(f'<source id="uv"><float_array id="uv-a" count="{uu.size}">{fl(uu, "%.5f")}</float_array><technique_common><accessor source="#uv-a" count="{len(uu)}" stride="2"><param name="S" type="float"/><param name="T" type="float"/></accessor></technique_common></source>')
    out.append('<vertices id="verts"><input semantic="POSITION" source="#pos"/></vertices>')
    start = 0
    for m in mats:
        n = len(arrays[m]); sl = slice(start, start+n); start += n
        idx = np.c_[ip[sl], inn[sl], iu[sl]].ravel()
        out.append(f'<triangles material="{m}" count="{n//3}"><input semantic="VERTEX" source="#verts" offset="0"/><input semantic="NORMAL" source="#nrm" offset="1"/><input semantic="TEXCOORD" source="#uv" offset="2" set="0"/><p>{" ".join(map(str, idx))}</p></triangles>')
    out.append('</mesh></geometry></library_geometries>')
    out.append('<library_visual_scenes><visual_scene id="scene"><node id="node" name="node"><instance_geometry url="#geom"><bind_material><technique_common>')
    for m in mats: out.append(f'<instance_material symbol="{m}" target="#mat_{m}"><bind_vertex_input semantic="UVSET0" input_semantic="TEXCOORD" input_set="0"/></instance_material>')
    out.append('</technique_common></bind_material></instance_geometry></node></visual_scene></library_visual_scenes><scene><instance_visual_scene url="#scene"/></scene></COLLADA>')
    open(path, 'w').write('\n'.join(out))
    return len(up), len(ip)//3

def write_obj(path, tris, offset=(0, 0, 0)):
    """碰撞網格：每個三角形各自帶頂點、貼圖座標、法向量。
    Gazebo 的 dartsim 物理引擎要求法向量數量 = 頂點數量，少了法向量整個網格會被丟掉並讓 Gazebo 當掉。"""
    T = np.asarray(tris, float).reshape(-1, 3, 3) + np.array(offset)
    N = np.cross(T[:, 1]-T[:, 0], T[:, 2]-T[:, 0]); L = np.linalg.norm(N, axis=1)
    keep = L > 1e-9; T = T[keep]; N = N[keep]/L[keep, None]
    with open(path, 'w') as f:
        f.write('# collision mesh, disaster_yule\nmtllib collision.mtl\no col\nusemtl col\n')
        for t in T:
            for v in t: f.write(f'v {v[0]:.3f} {v[1]:.3f} {v[2]:.3f}\n')
        f.write('vt 0 0\n')
        for n in N: f.write(f'vn {n[0]:.4f} {n[1]:.4f} {n[2]:.4f}\n')
        for i in range(len(T)):
            a = 3*i + 1; f.write(f'f {a}/1/{i+1} {a+1}/1/{i+1} {a+2}/1/{i+1}\n')
    with open(str(path).rsplit('/', 1)[0] + '/collision.mtl', 'w') as f:
        f.write('newmtl col\nKa 1 1 1\nKd 0.500 0.500 0.500\nKs 0.05 0.05 0.05\nNs 10\nd 1\nillum 2\n')
    return len(T)*3, len(T)
