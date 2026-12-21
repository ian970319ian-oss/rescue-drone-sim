"""Supply-drop mission flyover of the quake district: H -> every drop zone (nearest-neighbour order) -> H.
Video A: chase view + downward camera PIP + plan minimap. Video B: clean 640x480 downward camera + pose CSV."""
import sys, json, math, subprocess, csv
import numpy as np, moderngl
from PIL import Image, ImageDraw, ImageFont
from scene import perspective, look_at, ortho
from dzview import scene
from fly import drone_parts, transform, rot_ypr, F, FPS, MW, MH, DW, DH, VFOV_D
from scipy_free import gauss1d

OUT = '/home/claude/work/out'
PL = json.load(open('/home/claude/work/plan.json')); LX, LY = PL['launch']['x'], PL['launch']['y']
GT = json.load(open('/home/claude/work/dz/ground_truth.json'))
X0, Y0, X1, Y1 = [PL['area'][0]-LX, PL['area'][1]-LY, PL['area'][2]-LX, PL['area'][3]-LY]
RES = 0.5
VH, VZ, ACC = 12.0, 4.0, 4.0
DROP_ALT = 12.0

def heightmap():
    S = scene(int((X1-X0)/RES), int((Y1-Y0)/RES), samples=0); ctx = S.ctx; W, H = S.W, S.H
    fbo = ctx.framebuffer(color_attachments=[ctx.renderbuffer((W, H))], depth_attachment=ctx.depth_texture((W, H)))
    S.fbo = S.rfbo = fbo; n, f = 1.0, 400.0
    S.render(ortho(X0, X1, Y0, Y1, n, f) @ look_at((0, 0, 300), (0, 0, 0), (0, 1, 0)))
    d = np.frombuffer(fbo.depth_attachment.read(), np.float32).reshape(H, W)[::-1]
    return np.maximum(300 - (n + d*(f-n)), 0)
def hm_at(hm, x, y):
    i = np.clip(((Y1-np.asarray(y))/RES).astype(int), 0, hm.shape[0]-1); j = np.clip(((np.asarray(x)-X0)/RES).astype(int), 0, hm.shape[1]-1)
    return hm[i, j]

def plan_traj(hm):
    drops = [(d['x'], d['y'], d['id'], d['serves']) for d in GT['drop_zones']]
    order = []; cur = np.zeros(2); left = drops[:]
    while left:
        k = min(range(len(left)), key=lambda i: math.hypot(left[i][0]-cur[0], left[i][1]-cur[1]))
        order.append(left.pop(k)); cur = np.array(order[-1][:2])
    legs = [(0.0, 0.0, 0, 0)] + order + [(0.0, 0.0, -1, 0)]
    frames = []   # x y z yaw phase target_id leg_index served drop_flag
    pos = np.array([0.0, 0.0, 0.3]); yaw = math.pi/2
    def add(p, yaw_, phase, tid, li, served, flag=0):
        frames.append([p[0], p[1], p[2], yaw_, phase, tid, li, served, flag])
    # take-off hold
    for _ in range(int(1.2*FPS)): add(pos, yaw, 0, legs[1][2], 1, 0)
    served = 0
    for li in range(1, len(legs)):
        a = np.array(legs[li-1][:2]); b = np.array(legs[li][:2]); tid = legs[li][2]
        L = np.linalg.norm(b-a); d = (b-a)/max(L, 1e-6)
        ss = np.linspace(0, 1, 60)
        corridor = max(float(hm_at(hm, a[0]+(b-a)[0]*s + d[1]*k, a[1]+(b-a)[1]*s - d[0]*k)) for s in ss for k in (-8, 0, 8))
        cruise = max(30.0, corridor + 12)
        # climb
        while pos[2] < cruise - 1e-3:
            pos[2] = min(cruise, pos[2] + VZ/FPS); add(pos, yaw, 1, tid, li, served)
        # turn toward target
        ty = math.atan2(d[1], d[0]); dy = (ty - yaw + math.pi) % (2*math.pi) - math.pi
        nt = int(abs(dy)/math.radians(90)*FPS)+1
        for k in range(nt): add(pos, yaw + dy*(k+1)/nt, 2, tid, li, served)
        yaw = ty
        # cruise with trapezoid speed
        ta = VH/ACC; da = 0.5*ACC*ta*ta
        vmax = VH if L > 2*da else math.sqrt(L*ACC); ta = vmax/ACC; da = 0.5*ACC*ta*ta; tc = max(0, (L-2*da)/vmax)
        T = 2*ta + tc; n = max(1, int(T*FPS))
        for k in range(1, n+1):
            t = k/FPS
            if t < ta: s = 0.5*ACC*t*t
            elif t < ta+tc: s = da + vmax*(t-ta)
            else: u = min(t-ta-tc, ta); s = da + vmax*tc + vmax*u - 0.5*ACC*u*u
            p = a + d*min(s, L); add([p[0], p[1], pos[2]], yaw, 3, tid, li, served)
        pos[:2] = b
        if tid == -1:
            while pos[2] > 0.3: pos[2] = max(0.3, pos[2] - VZ/FPS); add(pos, yaw, 6, tid, li, served)
            for _ in range(FPS): add(pos, yaw, 6, tid, li, served)
            break
        # descend to drop altitude, drop, hold
        while pos[2] > DROP_ALT: pos[2] = max(DROP_ALT, pos[2] - VZ/FPS); add(pos, yaw, 4, tid, li, served)
        served += legs[li][3]
        for k in range(int(1.4*FPS)): add(pos, yaw, 5, tid, li, served, 1 if k == 0 else 0)
    return np.array(frames), legs

PHASE = ['起飛準備', '爬升', '轉向', '巡航', '下降', '投放物資', '返航降落']

def main():
    test = int(sys.argv[sys.argv.index('--test')+1]) if '--test' in sys.argv else 0
    hm = heightmap()
    fr, legs = plan_traj(hm)
    # smooth yaw and xy a little for nicer motion
    fr[:, 3] = gauss1d(np.unwrap(fr[:, 3]), 4)
    camyaw = gauss1d(fr[:, 3], 14)
    vel = np.r_[0, np.hypot(np.diff(fr[:, 0]), np.diff(fr[:, 1]))*FPS]
    vel = gauss1d(vel, 3); acc = np.gradient(vel)*FPS
    N = len(fr) if not test else min(test, len(fr))
    print('frames', len(fr), 'seconds', len(fr)/FPS)
    Sm = scene(MW, MH); Sd = scene(DW, DH)
    cols = dict(body=(0.18, 0.19, 0.21), motors=(0.85, 0.45, 0.12), props=(0.05, 0.05, 0.05))
    parts0 = drone_parts(0)
    ditems = {k: Sm._add(np.zeros_like(v), color=cols[k], dynamic=True) for k, v in parts0.items()}
    # supply packages (orange boxes) – one dynamic buffer per scene
    pk_m = Sm._add(np.zeros((36*25, 8), np.float32), color=(1.0, 0.5, 0.05), dynamic=True)
    pk_d = Sd._add(np.zeros((36*25, 8), np.float32), color=(1.0, 0.5, 0.05), dynamic=True)
    from meshlib import Mesh
    def box_tris(c, s):
        m = Mesh(); m.box(c, s, cells='slab'); a = list(m.arrays().values())[0]
        out = np.zeros((len(a), 8), np.float32); out[:, :6] = a[:, :6]; return out
    packages = []   # [x,y,z0,t0]
    # minimap from plan image
    plan = Image.open('/home/claude/work/out/disaster_plan_v1.png')
    PAD, SC = 14, 3.2
    mapw = int((PL['area'][2]-PL['area'][0])*SC)+2*PAD; maph = int((PL['area'][3]-PL['area'][1])*SC)+2*PAD
    MM = 270; mmimg = plan.crop((0, 0, mapw, maph)).resize((int(MM*mapw/maph), MM), Image.LANCZOS); MMW_ = mmimg.size[0]
    def mm(x, y):  # world (H-origin) -> minimap px
        wx, wy = x+LX, y+LY
        return ((PAD + (wx-PL['area'][0])*SC)*MM/maph, (PAD + (PL['area'][3]-wy)*SC)*MM/maph)
    fT, fS, fM, fB = F(24, True), F(16), F(19), F(40, True)
    enc = lambda w, h, fps, path: subprocess.Popen(['ffmpeg', '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{w}x{h}', '-r', str(fps), '-i', '-',
                                                    '-c:v', 'libx264', '-preset', 'veryfast', '-crf', '20', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', path], stdin=subprocess.PIPE)
    tag = '_test' if test else ''
    ffA = enc(MW, MH, FPS, f'{OUT}/quake_mission{tag}.mp4'); ffB = enc(DW, DH, 15, f'{OUT}/quake_downcam_640x480{tag}.mp4')
    cf = open(f'{OUT}/quake_downcam_poses{tag}.csv', 'w', newline=''); cw = csv.writer(cf)
    cw.writerow(['frame', 'time_s', 'x_m', 'y_m', 'z_m', 'yaw_deg', 'phase', 'target_drop_zone'])
    Pm = perspective(55, MW/MH, 0.2, 3000); Pd = perspective(VFOV_D, DW/DH, 0.3, 3000)
    total_people = sum(p['count'] for p in GT['people'])
    bframe = 0
    for f in range(0, N, 2):
        x, y, z, yaw, ph, tid, li, served, flag = fr[f]; ph = int(ph); tid = int(tid)
        p = np.array([x, y, z]); fwd = np.array([math.cos(yaw), math.sin(yaw), 0])
        if flag or (f % 2 == 0 and f+1 < len(fr) and fr[f+1, 8]): packages.append([x, y, z-0.4, f])
        # packages fall 1.6 s
        pts = []
        for px_, py_, z0, t0 in packages:
            t = (f - t0)/FPS; zz = max(0.2, z0 - 0.5*9.8*min(t, 2.0)**2*0.35)
            pts.append(box_tris([px_, py_, zz], [0.45, 0.45, 0.4]))
        arr = np.vstack(pts) if pts else np.zeros((36, 8), np.float32)
        for it in (pk_m, pk_d): it['vbo'].orphan(arr.nbytes); it['vbo'].write(arr.astype(np.float32).tobytes())
        pitch = -math.radians(12)*vel[f]/VH - math.radians(1.0)*acc[f]
        Rm = rot_ypr(yaw, pitch, 0)
        parts = drone_parts(f*1.9 if ph != 0 else 0)
        for k, it in ditems.items():
            it['vbo'].orphan(parts[k].nbytes); it['vbo'].write(transform(parts[k], Rm, p).astype(np.float32).tobytes())
        cy = camyaw[f]; cfw = np.array([math.cos(cy), math.sin(cy), 0])
        eye = p - 7*cfw + [0, 0, 3.2]
        g = float(hm_at(hm, eye[0], eye[1]))
        if eye[2] < g + 2.5: eye[2] = g + 2.5
        tgt = p + 14*cfw + [0, 0, -5.5]
        imgA = Sm.render(Pm @ look_at(eye, tgt), eye, extras=list(ditems.values()) + [pk_m], clear=(0.70, 0.74, 0.78))
        deye = p + [0, 0, -0.2]
        imgD = Sd.render(Pd @ look_at(deye, deye + [0, 0, -10], up=fwd), deye, extras=[pk_d], clear=(0.70, 0.74, 0.78))
        if True:
            ffB.stdin.write(np.ascontiguousarray(imgD).tobytes())
            cw.writerow([bframe, f'{f/FPS:.3f}', f'{x:.2f}', f'{y:.2f}', f'{z:.2f}', f'{math.degrees(yaw)%360:.1f}', PHASE[ph], tid if tid > 0 else '']); bframe += 1
        im = Image.fromarray(imgA); d = ImageDraw.Draw(im, 'RGBA')
        title = f'投放點 D{tid}' if tid > 0 else ('返航' if tid == -1 else '起飛')
        nd = len(GT['drop_zones'])
        line1 = f'物資投放任務 · 第 {min(int(li), nd)} / {nd} 站 → {title}'
        w1 = d.textlength(line1, font=fT)
        d.rounded_rectangle((20, 18, 20+max(w1, 300)+28, 108), 10, fill=(15, 17, 20, 205))
        d.text((34, 26), line1, font=fT, fill='white')
        col = (255, 150, 40) if ph == 5 else (120, 200, 255)
        d.text((34, 64), f'{PHASE[ph]}', font=fM, fill=col)
        d.text((150, 66), f'已送達 {int(served)} / {total_people} 人份 · 影片 2 倍速', font=fS, fill=(210, 215, 222))
        tel = f'高度 {z:4.1f} m   水平速度 {vel[f]:4.1f} m/s   航向 {math.degrees(-yaw+math.pi/2)%360:03.0f}°   X {x:6.1f}  Y {y:6.1f}'
        tw = d.textlength(tel, font=fM)
        d.rounded_rectangle((20, MH-58, 20+tw+28, MH-20), 8, fill=(15, 17, 20, 190)); d.text((34, MH-53), tel, font=fM, fill='white')
        mx, my = MW-MMW_-20, 20
        im.paste(mmimg, (mx, my)); d.rectangle((mx-1, my-1, mx+MMW_, my+MM), outline=(255, 255, 255, 220), width=2)
        # flown track
        tr = [mm(fr[k, 0], fr[k, 1]) for k in range(0, f+1, 6)]
        if len(tr) > 1: d.line([(a+mx, b+my) for a, b in tr], fill=(20, 110, 255, 230), width=3)
        qx, qy = mm(x, y); qx += mx; qy += my; a = -yaw
        d.polygon([(qx+10*math.cos(a), qy+10*math.sin(a)), (qx+7*math.cos(a+2.5), qy+7*math.sin(a+2.5)), (qx+7*math.cos(a-2.5), qy+7*math.sin(a-2.5))], fill=(255, 255, 255), outline=(0, 0, 0))
        pw, ph_ = 352, 264; px0, py0 = MW-pw-20, MH-ph_-20
        im.paste(Image.fromarray(imgD).resize((pw, ph_), Image.BILINEAR), (px0, py0))
        d.rectangle((px0-2, py0-2, px0+pw+1, py0+ph_+1), outline=(255, 255, 255, 230), width=2)
        d.rounded_rectangle((px0, py0-30, px0+pw, py0-4), 6, fill=(15, 17, 20, 200))
        d.text((px0+10, py0-28), '下視相機 rgb_camera · 640×480 · 60°', font=fS, fill='white')
        cx_, cy_ = px0+pw/2, py0+ph_/2
        d.line((cx_-10, cy_, cx_+10, cy_), fill=(255, 255, 255, 160)); d.line((cx_, cy_-10, cx_, cy_+10), fill=(255, 255, 255, 160))
        if ph == 5:
            d.text((MW//2, 150), '投放！', font=fB, fill=(255, 160, 40), anchor='mm', stroke_width=3, stroke_fill=(0, 0, 0))
        d.text((MW-20, MH-4), '虛構地震情境 · 街道 © OpenStreetMap contributors', font=F(12), fill=(255, 255, 255, 170), anchor='rd')
        ffA.stdin.write(im.tobytes())
        if f % 1200 == 0: print(f, flush=True)
    for ff in (ffA, ffB): ff.stdin.close(); ff.wait()
    cf.close()

if __name__ == '__main__':
    main()
