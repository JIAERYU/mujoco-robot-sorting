"""固定俯视相机。拍照前隐藏支架、夹爪和框（group 1），只看桌面与工件。"""
from pathlib import Path
import math
import numpy as np
import mujoco as mj
from build_scene import PARTS, color

def components(mask):
    # 小图块的 4 连通区域，不需要额外安装 OpenCV
    remaining=set(zip(*np.where(mask)))
    while remaining:
        todo=[remaining.pop()]
        region=[]
        while todo:
            i,j=todo.pop()
            region.append((i,j))
            for p in ((i-1,j),(i+1,j),(i,j-1),(i,j+1)):
                if p in remaining:
                    remaining.remove(p)
                    todo.append(p)
        if len(region)>45:
            yield np.mean(region,axis=0)

def detect(m,d,save_to=None):
    opt=mj.MjvOption()
    opt.geomgroup[1]=0
    h,w=720,960
    with mj.Renderer(m,height=h,width=w) as r:
        r.update_scene(d,camera='top',scene_option=opt)
        rgb=r.render().copy()
        r.enable_depth_rendering()
        r.update_scene(d,camera='top',scene_option=opt)
        z=r.render().copy()
    if save_to:
        # 标准 PPM 格式，便于检查相机输入
        Path(save_to).write_bytes(f'P6\n{w} {h}\n255\n'.encode()+rgb.tobytes())
    cam=m.camera('top')
    ox,oy,oz=cam.pos
    depth=oz-.012
    scale=2*depth*math.tan(math.radians(float(cam.fovy[0]))/2)/h
    top=np.abs(z-depth)<.00045
    R,G,B=rgb.astype(float).transpose(2,0,1)
    masks={'red':(R>G*1.5)&(R>B*1.5),'blue':(B>R*1.5)&(B>G*1.3)}
    found={}
    for col,mask in masks.items():
        for v,u in components(mask&top):
            pos=(ox+(u+.5-w/2)*scale,oy-(v+.5-h/2)*scale)
            # A–E 为实验工位名，固定工位只用来关联 ID，不作为抓取坐标
            name=min(PARTS,key=lambda k:math.dist(PARTS[k],pos))
            if math.dist(PARTS[name],pos)>.009 or name in found:
                raise ValueError(f'工位关联失败 {pos}')
            found[name]=(pos,col)
    if set(found)!=set(PARTS):
        raise ValueError(f'期望检测五个工件，实际为 {list(found)}')
    return found
