import numpy as np, cv2, sys, json
from scene import Scene, perspective, look_at
FILES=['ground.dae']+[f'zone_{i}_{j}.dae' for i in range(3) for j in range(3)]
def scene(W,H,samples=4,cull=True): return Scene(W,H,samples,mesh_dir='/home/claude/work/dz/meshes',files=FILES,outer=(0.50,0.50,0.48),cull=cull)
if __name__=='__main__':
    S=scene(1600,900)
    PL=json.load(open('/home/claude/work/plan.json')); LX,LY=PL['launch']['x'],PL['launch']['y']
    views=[('bird',(-560-LX,-760-LY,170),(-500-LX,-470-LY,0),45),
           ('street',(-575-LX,-470-LY,9),(-560-LX,-430-LY,3),60),
           ('low',(-480-LX,-575-LY,35),(-470-LX,-520-LY,0),55)]
    for name,eye,tgt,fov in views:
        img=S.render(perspective(fov,16/9,0.3,3000)@look_at(eye,tgt),eye)
        cv2.imwrite(f'/home/claude/work/dz_{name}.jpg',img[:,:,::-1],[cv2.IMWRITE_JPEG_QUALITY,90])
