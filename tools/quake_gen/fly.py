"""Fly a camera drone along every campus road in ncku_chengkung_real and record:
  A) 1280x720 chase view + downward-camera PIP + minimap  (30 fps)
  B) clean downward rgb_camera view 640x480, 60 deg HFOV (15 fps, like x500_rescue) + pose CSV
usage: fly.py [first_chapter last_chapter] [--test N]"""
import sys, json, subprocess, numpy as np, csv
from PIL import Image, ImageDraw, ImageFont
from scene import Scene, perspective, look_at, ortho
from routes import hm_at
from scipy_free import gauss1d

OUT = '/home/claude/work/out'
FPS, V, ACC = 30, 12.0, 3.0
MW, MH = 1280, 720
DW, DH = 640, 480
HFOV = 60.0
VFOV_D = np.degrees(2*np.arctan(np.tan(np.radians(HFOV/2))*DH/DW))
FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Medium.ttc'
FONTB = '/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc'
F = lambda s, b=False: ImageFont.truetype(FONTB if b else FONT, s, index=3)
CH_COL = [(245,115,25),(25,140,242),(217,38,140),(25,178,115),(153,89,230),(242,191,25),(38,191,217),(230,76,64),(140,140,38),(89,115,242),(217,128,178),(76,166,76)]

# ---------------- drone mesh (x500-like, ~0.65 m motor-to-motor)
def box(c, size, R=np.eye(3)):
    sx, sy, sz = np.array(size)/2
    v = np.array([[x,y,z] for x in (-sx,sx) for y in (-sy,sy) for z in (-sz,sz)])
    faces = [((0,1,3,2),(-1,0,0)),((4,6,7,5),(1,0,0)),((0,4,5,1),(0,-1,0)),((2,3,7,6),(0,1,0)),((0,2,6,4),(0,0,-1)),((1,5,7,3),(0,0,1))]
    tris = []
    for (a,b,c2,d), n in faces:
        for t in ((a,b,c2),(a,c2,d)):
            for i in t: tris.append(np.r_[R@v[i]+c, R@np.array(n,float), 0, 0])
    return np.array(tris, np.float32)
def rotz(a): c, s = np.cos(a), np.sin(a); return np.array([[c,-s,0],[s,c,0],[0,0,1]])
def drone_parts(prop_angle):
    body = [box((0,0,0),(0.22,0.16,0.09)), box((0,0,0.06),(0.14,0.12,0.04)),
            box((0,0,-0.07),(0.08,0.08,0.05)),                   # gimbal / camera pod
            box((0.0,0.11,-0.15),(0.02,0.02,0.22)), box((0.0,-0.11,-0.15),(0.02,0.02,0.22)),
            box((0.0,0.11,-0.26),(0.26,0.02,0.02)), box((0.0,-0.11,-0.26),(0.26,0.02,0.02))]
    arms, motors, props = [], [], []
    for k, a in enumerate(np.radians([45,135,225,315])):
        R = rotz(a); m = R@np.array([0.23,0,0])
        arms.append(box(R@np.array([0.12,0,0]), (0.24,0.025,0.02), R))
        motors.append(box(m+[0,0,0.025], (0.045,0.045,0.04)))
        pa = prop_angle*(1 if k % 2 else -1) + k
        props.append(box(m+[0,0,0.05], (0.26,0.025,0.004), rotz(pa)))
    return dict(body=np.vstack(body+arms), motors=np.vstack(motors), props=np.vstack(props))
def transform(tris, R, t):
    o = tris.copy(); o[:, :3] = tris[:, :3]@R.T + t; o[:, 3:6] = tris[:, 3:6]@R.T; return o

# ---------------- trajectory
def plan(ch):
    xy = np.array(ch['xy']); alt = np.array(ch['alt'])
    s = np.r_[0, np.cumsum(np.hypot(*np.diff(xy, axis=0).T))]; L = s[-1]
    ta = V/ACC; da = 0.5*ACC*ta**2
    if 2*da > L: ta = np.sqrt(L/ACC); vmax = ACC*ta; da = L/2
    else: vmax = V
    tc = (L-2*da)/vmax; T = 2*ta+tc
    hold0, hold1 = int(1.3*FPS), int(0.6*FPS)
    ts = np.arange(int(T*FPS)+1)/FPS
    def sd(t):
        if t < ta: return 0.5*ACC*t*t, ACC*t
        if t < ta+tc: return da+vmax*(t-ta), vmax
        u = min(t-ta-tc, ta); return da+vmax*tc+vmax*u-0.5*ACC*u*u, max(vmax-ACC*u, 0)
    sv = np.array([sd(t) for t in ts]); sv = np.r_[np.repeat(sv[:1], hold0, 0), sv, np.repeat(sv[-1:], hold1, 0)]
    S, Vs = np.clip(sv[:, 0], 0, L), sv[:, 1]
    x, y, z = np.interp(S, s, xy[:, 0]), np.interp(S, s, xy[:, 1]), np.interp(S, s, alt)
    # heading from a 4 m look-ahead chord, unwrapped and smoothed
    sa, sb = np.clip(S-2, 0, L), np.clip(S+2, 0, L)
    if ch['closed']: sa, sb = (S-2) % L, (S+2) % L
    hx = np.interp(sb, s, xy[:, 0]) - np.interp(sa, s, xy[:, 0]); hy = np.interp(sb, s, xy[:, 1]) - np.interp(sa, s, xy[:, 1])
    yaw = np.unwrap(np.arctan2(hy, hx))
    yaw = gauss1d(yaw, 6); camyaw = gauss1d(yaw, 20)
    acc = np.gradient(Vs)*FPS; yawrate = np.gradient(yaw)*FPS
    pitch = np.radians(-11)*Vs/V - np.radians(1.2)*acc     # nose down while cruising
    roll = np.clip(yawrate*Vs*0.06, -0.35, 0.35)
    return dict(x=x, y=y, z=z, yaw=yaw, camyaw=camyaw, pitch=pitch, roll=roll, v=Vs, S=S, L=L, n=len(S), hold0=hold0, hold1=hold1)

def rot_ypr(yaw, pitch, roll):
    cy, sy, cp, sp, cr, sr = np.cos(yaw), np.sin(yaw), np.cos(pitch), np.sin(pitch), np.cos(roll), np.sin(roll)
    Rz = np.array([[cy,-sy,0],[sy,cy,0],[0,0,1]]); Ry = np.array([[cp,0,-sp],[0,1,0],[sp,0,cp]]); Rx = np.array([[1,0,0],[0,cr,-sr],[0,sr,cr]])
    return Rz@Ry@Rx

# ---------------- overlay helpers
GX0, GX1, GY0, GY1 = -190, 272, -365, 218
MMH = 250; MMW = int(MMH*(GX1-GX0)/(GY1-GY0))
def mm(x, y): return ((x-GX0)/(GX1-GX0)*MMW, (GY1-y)/(GY1-GY0)*MMH)

def rounded(d, box, r, fill): d.rounded_rectangle(box, r, fill=fill)

def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    test = int(sys.argv[sys.argv.index('--test')+1]) if '--test' in sys.argv else 0
    routes = json.load(open('/home/claude/work/routes.json'))
    hm = np.load('/home/claude/work/heightmap.npy')
    a0, a1 = (int(args[0]), int(args[1])) if len(args) >= 2 else (0, len(routes))
    tag = f'_{a0}_{a1}' if args else ''
    Sm = Scene(MW, MH, samples=4); Sd = Scene(DW, DH, samples=4)
    # dynamic drone items in main scene
    parts0 = drone_parts(0)
    cols = dict(body=(0.18,0.19,0.21), motors=(0.85,0.45,0.12), props=(0.05,0.05,0.05))
    ditems = {k: Sm._add(np.zeros_like(v), color=cols[k], dynamic=True) for k, v in parts0.items()}
    # minimap base
    Smm = Scene(MMW*2, MMH*2, samples=0)
    mmbase = Image.fromarray(Smm.render(ortho(GX0, GX1, GY0, GY1, 1, 500)@look_at((0,0,300),(0,0,0),(0,1,0)))).resize((MMW, MMH), Image.LANCZOS)
    mmbase = Image.blend(mmbase, Image.new('RGB', mmbase.size, (20,22,26)), 0.35)
    fT, fTb, fS, fM, fBig, fBig2 = F(26, True), F(22, True), F(16), F(19), F(56, True), F(30)
    enc = lambda w, h, fps, path: subprocess.Popen(['ffmpeg','-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24','-s',f'{w}x{h}','-r',str(fps),'-i','-',
                                                    '-c:v','libx264','-preset','veryfast','-crf','20','-pix_fmt','yuv420p','-movflags','+faststart',path], stdin=subprocess.PIPE)
    ffA = enc(MW, MH, FPS, f'{OUT}/ncku_flyover_chase{tag}.mp4')
    ffB = enc(DW, DH, 15, f'{OUT}/ncku_downcam_640x480{tag}.mp4')
    csvf = open(f'{OUT}/ncku_downcam_poses{tag}.csv', 'w', newline=''); cw = csv.writer(csvf)
    cw.writerow(['frame','time_s','chapter','road','x_m','y_m','z_m','yaw_deg','speed_mps'])
    Pm = perspective(52, MW/MH, 0.2, 3000); Pd = perspective(VFOV_D, DW/DH, 0.3, 3000)
    gframe, bframe = 0, 0
    for ci in range(a0, a1):
        ch = routes[ci]; tr = plan(ch); col = CH_COL[ci % len(CH_COL)]
        # minimap for this chapter
        mmc = mmbase.copy(); d = ImageDraw.Draw(mmc)
        for k, r in enumerate(routes):
            pts = [mm(*p) for p in r['raw']]
            d.line(pts, fill=(CH_COL[k % 12] if k == ci else ((150,150,150) if k > ci else (95,95,95))), width=4 if k == ci else 2, joint='curve')
        nfr = tr['n'] if not test else min(test, tr['n'])
        for f in range(nfr):
            p = np.array([tr['x'][f], tr['y'][f], tr['z'][f]])
            yaw = tr['yaw'][f]; fwd = np.array([np.cos(yaw), np.sin(yaw), 0])
            R = rot_ypr(yaw, tr['pitch'][f], tr['roll'][f])
            parts = drone_parts(gframe*1.9)   # prop spin (aliased on purpose, looks like a real camera)
            for k, it in ditems.items():
                it['vbo'].orphan(parts[k].nbytes); it['vbo'].write(transform(parts[k], R, p).tobytes())
            # chase camera
            cy = tr['camyaw'][f]; cf = np.array([np.cos(cy), np.sin(cy), 0])
            eye = p - 5.2*cf + [0, 0, 2.0]
            gnd = float(hm_at(hm, np.array([eye[0]]), np.array([eye[1]]))[0])
            if eye[2] < gnd + 3: eye[2] = gnd + 3
            tgt = p + 14*cf + [0, 0, -5.5]
            imgA = Sm.render(Pm@look_at(eye, tgt), eye, extras=list(ditems.values()))
            # downward camera (on the drone; image top = drone forward)
            deye = p + [0, 0, -0.2]
            imgD = Sd.render(Pd@look_at(deye, deye + [0, 0, -10], up=fwd), deye)
            if f % 2 == 0:
                ffB.stdin.write(np.ascontiguousarray(imgD).tobytes())
                cw.writerow([bframe, f'{bframe/15:.3f}', ci+1, ch['name'], f'{p[0]:.2f}', f'{p[1]:.2f}', f'{p[2]:.2f}', f'{np.degrees(yaw)%360:.1f}', f'{tr["v"][f]:.2f}'])
                bframe += 1
            # ---- overlay
            im = Image.fromarray(imgA); d = ImageDraw.Draw(im, 'RGBA')
            # chapter box
            rounded(d, (20, 18, 20+16+d.textlength(f'{ch["name"]}', font=fT)+92, 98), 10, (15,17,20,200))
            d.rounded_rectangle((32, 30, 32+56, 30+40), 8, fill=col)
            d.text((60, 50), f'{ci+1}', font=fTb, fill='white', anchor='mm')
            d.text((100, 30), ch['name'], font=fT, fill='white')
            d.text((100, 66), f'{tr["S"][f]:4.0f} / {tr["L"]:.0f} m', font=fS, fill=(200,205,215))
            # progress bar
            d.rectangle((20, 102, 20+260, 106), fill=(255,255,255,60)); d.rectangle((20, 102, 20+260*tr['S'][f]/tr['L'], 106), fill=col)
            # telemetry
            tel = f'高度 {p[2]:4.1f} m   速度 {tr["v"][f]:4.1f} m/s   航向 {np.degrees(-yaw+np.pi/2)%360:03.0f}°   X {p[0]:6.1f}  Y {p[1]:6.1f}'
            tw = d.textlength(tel, font=fM)
            rounded(d, (20, MH-58, 20+tw+28, MH-20), 8, (15,17,20,190)); d.text((34, MH-53), tel, font=fM, fill='white')
            # minimap
            mx, my = MW-MMW-20, 20
            im.paste(mmc, (mx, my)); d.rectangle((mx-1, my-1, mx+MMW, my+MMH), outline=(255,255,255,200), width=2)
            qx, qy = mm(p[0], p[1]); qx += mx; qy += my; a = -yaw
            tri = [(qx+9*np.cos(a), qy+9*np.sin(a)), (qx+6*np.cos(a+2.5), qy+6*np.sin(a+2.5)), (qx+6*np.cos(a-2.5), qy+6*np.sin(a-2.5))]
            d.polygon(tri, fill=(255,255,255), outline=(0,0,0))
            d.text((mx+6, my+MMH-24), '成功校區', font=fS, fill=(230,230,230))
            # PIP downward camera
            pw, ph = 352, 264; px_, py_ = MW-pw-20, MH-ph-20
            im.paste(Image.fromarray(imgD).resize((pw, ph), Image.BILINEAR), (px_, py_))
            d.rectangle((px_-2, py_-2, px_+pw+1, py_+ph+1), outline=(255,255,255,230), width=2)
            rounded(d, (px_, py_-30, px_+pw, py_-4), 6, (15,17,20,200))
            d.text((px_+10, py_-28), '下視相機 rgb_camera · 640×480 · 60°', font=fS, fill='white')
            # crosshair
            cx_, cy_ = px_+pw/2, py_+ph/2
            d.line((cx_-10, cy_, cx_+10, cy_), fill=(255,255,255,150)); d.line((cx_, cy_-10, cx_, cy_+10), fill=(255,255,255,150))
            d.text((MW-20, MH-4), '© OpenStreetMap contributors · 航照：國土測繪中心', font=F(12), fill=(255,255,255,170), anchor='rd')
            # title card
            if f < tr['hold0'] + 15:
                al = min(1, f/8) * min(1, (tr['hold0']+15-f)/12)
                ov = Image.new('RGBA', im.size, (0,0,0,0)); od = ImageDraw.Draw(ov)
                od.rectangle((0, MH//2-80, MW, MH//2+70), fill=(10,12,15,int(170*al)))
                od.text((MW//2, MH//2-28), f'道路 {ci+1} / {len(routes)}', font=fBig2, fill=(*col, int(255*al)), anchor='mm')
                od.text((MW//2, MH//2+22), ch['name'], font=fBig, fill=(255,255,255,int(255*al)), anchor='mm')
                im = Image.alpha_composite(im.convert('RGBA'), ov).convert('RGB')
            ffA.stdin.write(im.tobytes())
            gframe += 1
        print(f'chapter {ci+1} {ch["name"]}: {nfr} frames', flush=True)
    for ff in (ffA, ffB): ff.stdin.close(); ff.wait()
    csvf.close()

if __name__ == '__main__':
    main()
