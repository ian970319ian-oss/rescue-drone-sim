"""Load ncku_campus DAE meshes and render them with moderngl (EGL, headless).
Lighting mirrors ncku_chengkung_real.sdf: ambient 0.62, sun diffuse (1,.97,.9) dir (-0.45,0.35,-0.82)."""
import os, re, numpy as np, moderngl
import xml.etree.ElementTree as ET
from PIL import Image

MESH = '/home/claude/work/src/ncku_real/models/ncku_campus/meshes'
NS = '{http://www.collada.org/2005/11/COLLADASchema}'

def load_dae(path):
    r = ET.parse(path).getroot()
    # material symbol -> texture file
    imgs = {i.get('id'): i.find(NS+'init_from').text for i in r.iter(NS+'image')}
    fx = {}
    for e in r.iter(NS+'effect'):
        src = {}
        for p in e.iter(NS+'newparam'):
            s = p.find('.//'+NS+'init_from')
            if s is not None: src[p.get('sid')] = s.text
            s2 = p.find('.//'+NS+'source')
            if s2 is not None: src[p.get('sid')] = src.get(s2.text)
        t = e.find('.//'+NS+'texture')
        fx[e.get('id')] = imgs[src[t.get('texture')]] if t is not None else None
    mats = {m.get('id'): fx[m.find(NS+'instance_effect').get('url')[1:]] for m in r.iter(NS+'material')}
    sym = {im.get('symbol'): mats[im.get('target')[1:]] for im in r.iter(NS+'instance_material')}
    arr = {}
    for s in r.iter(NS+'source'):
        fa = s.find(NS+'float_array')
        if fa is not None:
            stride = int(s.find('.//'+NS+'accessor').get('stride'))
            arr[s.get('id')] = np.array(fa.text.split(), np.float32).reshape(-1, stride)
    out = []
    for tr in r.iter(NS+'triangles'):
        ins = {i.get('semantic'): (i.get('source')[1:], int(i.get('offset'))) for i in tr.findall(NS+'input')}
        n_in = max(o for _, o in ins.values()) + 1
        p = np.array(tr.find(NS+'p').text.split(), np.int64).reshape(-1, n_in)
        pos = arr['pos'][p[:, ins['VERTEX'][1]]]
        nrm = arr[ins['NORMAL'][0]][p[:, ins['NORMAL'][1]]]
        uv = arr[ins['TEXCOORD'][0]][p[:, ins['TEXCOORD'][1]]]
        out.append((sym[tr.get('material')], np.hstack([pos, nrm, uv]).astype(np.float32)))
    return out

VS = '''#version 330
uniform mat4 mvp; in vec3 in_pos; in vec3 in_nrm; in vec2 in_uv;
out vec3 n; out vec2 uv; out vec3 wp;
void main(){ gl_Position = mvp*vec4(in_pos,1); n=in_nrm; uv=in_uv; wp=in_pos; }'''
FS = '''#version 330
uniform sampler2D tex; uniform vec3 sun; uniform vec4 tint; uniform int use_tex;
uniform vec3 campos; uniform vec3 fogc; uniform float fogd;
in vec3 n; in vec2 uv; in vec3 wp; out vec4 f;
void main(){
  vec3 base = use_tex==1 ? texture(tex, uv).rgb : tint.rgb;
  vec3 nn = normalize(n);
  float d = abs(dot(nn, -sun));            // DAE faces are not always wound consistently
  vec3 c = base*(vec3(0.62) + vec3(1.0,0.97,0.9)*d*0.55);
  float dist = length(wp-campos);
  float k = fogd>0. ? 1.0-exp(-pow(dist/fogd,2.0)) : 0.0;
  f = vec4(mix(clamp(c,0.,1.), fogc, k*0.6), 1);
}'''

_CTX = None
def shared_ctx():
    global _CTX
    if _CTX is None: _CTX = moderngl.create_standalone_context(backend='egl')
    return _CTX

class Scene:
    def __init__(self, W, H, samples=4, mesh_dir=None, files=None, outer=(0.45, 0.45, 0.43), cull=False):
        self.cull = cull
        self.mesh_dir = mesh_dir or MESH
        self.ctx = shared_ctx()
        self.ctx.enable(moderngl.DEPTH_TEST)
        self.W, self.H = W, H
        self.fbo = self.ctx.simple_framebuffer((W, H), samples=samples)
        self.rfbo = self.ctx.simple_framebuffer((W, H)) if samples else self.fbo
        self.prog = self.ctx.program(vertex_shader=VS, fragment_shader=FS)
        self.prog['sun'].value = tuple(np.array([-0.45, 0.35, -0.82]) / np.linalg.norm([-0.45, 0.35, -0.82]))
        self.prog['fogd'].value = 0.0
        self.prog['fogc'].value = (0.66, 0.79, 0.94)
        self.texcache = {}; self.items = []
        groups = {}
        files = files or (['ground.dae'] + [f'campus_{i}_{j}.dae' for i in range(2) for j in range(3)])
        for f in files:
            for tex, data in load_dae(os.path.join(self.mesh_dir, f)):
                groups.setdefault(tex, []).append(data)
        self.ntri = 0
        for tex, ds in groups.items():
            d = np.vstack(ds); self.ntri += len(d) // 3
            self._add(d, tex=tex)
        # outer gray ground plane (z=-0.5, 2000x2000)
        g = np.array([[-1000,-1000],[1000,-1000],[1000,1000],[-1000,-1000],[1000,1000],[-1000,1000]], np.float32)
        d = np.hstack([g, np.full((6,1),-0.5,np.float32), np.tile([0,0,1],(6,1)).astype(np.float32), np.zeros((6,2),np.float32)])
        self._add(d, color=outer)
        self.extra = []

    def _tex(self, rel):
        if rel not in self.texcache:
            im = Image.open(os.path.join(self.mesh_dir, rel)).convert('RGB').transpose(Image.FLIP_TOP_BOTTOM)
            t = self.ctx.texture(im.size, 3, im.tobytes())
            t.build_mipmaps(); t.filter = (moderngl.LINEAR_MIPMAP_LINEAR, moderngl.LINEAR)
            t.repeat_x = t.repeat_y = True; t.anisotropy = 8.0
            self.texcache[rel] = t
        return self.texcache[rel]

    def _add(self, d, tex=None, color=(1,1,1), dynamic=False):
        vbo = self.ctx.buffer(np.ascontiguousarray(d, np.float32).tobytes())
        vao = self.ctx.vertex_array(self.prog, [(vbo, '3f 3f 2f', 'in_pos', 'in_nrm', 'in_uv')])
        item = dict(vao=vao, vbo=vbo, tex=self._tex(tex) if tex else None, color=color)
        (self.extra if dynamic else self.items).append(item)
        return item

    def render(self, mvp, campos=(0,0,0), extras=(), clear=(0.66, 0.79, 0.94)):
        self.fbo.use(); self.fbo.clear(*clear, 1.0)
        (self.ctx.enable if self.cull else self.ctx.disable)(moderngl.CULL_FACE)
        self.prog['mvp'].write(np.ascontiguousarray(mvp.T, np.float32).tobytes())
        self.prog['campos'].value = tuple(map(float, campos))
        for it in list(self.items) + list(extras):
            if it['tex'] is not None:
                it['tex'].use(0); self.prog['use_tex'].value = 1
            else:
                self.prog['use_tex'].value = 0; self.prog['tint'].value = (*it['color'], 1.0)
            if 'mvp' in it:  # per-object model matrix already baked into vbo each frame
                pass
            it['vao'].render()
        if self.rfbo is not self.fbo:
            self.ctx.copy_framebuffer(self.rfbo, self.fbo)
        buf = self.rfbo.read(components=3)
        return np.frombuffer(buf, np.uint8).reshape(self.H, self.W, 3)[::-1]

def perspective(fovy_deg, aspect, near, far):
    f = 1 / np.tan(np.radians(fovy_deg) / 2)
    return np.array([[f/aspect,0,0,0],[0,f,0,0],[0,0,(far+near)/(near-far),2*far*near/(near-far)],[0,0,-1,0]])

def ortho(l, r, b, t, n, f):
    return np.array([[2/(r-l),0,0,-(r+l)/(r-l)],[0,2/(t-b),0,-(t+b)/(t-b)],[0,0,-2/(f-n),-(f+n)/(f-n)],[0,0,0,1]])

def look_at(eye, target, up=(0,0,1)):
    eye, target, up = map(lambda v: np.asarray(v, float), (eye, target, up))
    fwd = target - eye; fwd /= np.linalg.norm(fwd)
    s = np.cross(fwd, up)
    if np.linalg.norm(s) < 1e-6: s = np.cross(fwd, (0,1,0))
    s /= np.linalg.norm(s); u = np.cross(s, fwd)
    M = np.eye(4); M[0,:3], M[1,:3], M[2,:3] = s, u, -fwd
    M[:3, 3] = -M[:3, :3] @ eye
    return M
