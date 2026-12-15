"""二维 IK + Z 轴 + 腕部定向 + 双指接触。不直接改动物体位姿。"""
from math import hypot,atan2,acos,sin,cos,pi,dist
from pathlib import Path
import numpy as np
import mujoco as mj
from build_scene import LENGTHS, BINS, PARTS, color, ROOT

def inverse(x,y,lengths):
    a,b=lengths
    r=hypot(x,y)
    if r> a+b+1e-10 or r<abs(a-b)-1e-10 or not r:
        return None
    angle=acos(np.clip((r*r-a*a-b*b)/(2*a*b),-1,1))
    solutions=[]
    for q2 in (-angle,angle):
        q1=atan2(y,x)-atan2(b*sin(q2),a+b*cos(q2))
        solutions.append((a*sin(q1),q1,q2))
    return max(solutions)[1:]  # 沿用 arm.py 的高肘解

def wrap(a):
    return (a+pi)%(2*pi)-pi

class Lab:
    def __init__(self,mode='standard',vision=True,photo=None):
        self.mode=mode
        self.lengths=LENGTHS[mode]
        self.model=mj.MjModel.from_xml_string((ROOT/(mode+'.xml')).read_text(encoding='utf8'))
        self.data=mj.MjData(self.model)
        self.m,self.d=self.model,self.data
        self.step_count=round(.01/self.m.opt.timestep)
        mj.mj_step(self.m,self.d,nstep=300)
        if vision:
            from vision import detect
            self.targets=detect(self.m,self.d,photo)
        else:
            self.targets={k:(p,color(k)) for k,p in PARTS.items()}
        self.restart()

    def restart(self):
        # 复位时回到同一批固定工位，复用首次拍照的定位。
        mj.mj_resetData(self.m,self.d)
        mj.mj_step(self.m,self.d,nstep=300)
        self.state='ready'
        self.name=''
        self.lifted={}
        self.history={}
        self.events=[]
        self.done=False
        self.start_time=self.d.time
        self.job=self.plan()

    def pos(self,name):
        return self.d.body('part_'+name).xpos.copy()

    def contact(self,name):
        block=self.m.geom('block_'+name).id
        pads={self.m.geom(s+'_pad').id for s in ('north','south')}
        touching=set()
        for c in self.d.contact:
            if block in c.geom:
                touching.update(set(c.geom)&pads)
        return len(touching)

    def motion(self,state,seconds,xy=None,z=None,grip=None):
        start=self.d.ctrl.copy()
        end=start.copy()
        if xy is not None:
            sol=inverse(*xy,self.lengths)
            if sol is None:
                raise ValueError(f'不可达目标 {xy}')
            q1,q2=sol
            end[0]+=wrap(q1-pi/2-end[0])
            end[1]+=wrap(q2-end[1])
            end[3]=-end[0]-end[1]
        if z is not None:end[2]=z-.050
        if grip is not None:end[4:]=grip
        self.state=state
        self.events.append([round(self.d.time-self.start_time,3),self.name,state])
        n=round(seconds*100)
        for i in range(1,n+1):
            t=i/n
            u=.5-.5*cos(pi*t)
            self.d.ctrl[:]=start+u*(end-start)
            mj.mj_step(self.m,self.d,nstep=self.step_count)
            if not np.isfinite(self.d.qpos).all():raise RuntimeError('仿真数值异常')
            yield

    def plan(self):
        go=self.motion
        counts={'red':0,'blue':0}
        yield from go('ready',.45)
        for key in PARTS:
            self.name=key
            xy,col=self.targets[key]
            if inverse(*xy,self.lengths) is None:
                self.history[key]='unreachable'
                yield from go('too_far' if hypot(*xy)>sum(self.lengths) else 'too_close',.85)
                continue
            X,Y=BINS[col]
            # 三个红色件保持 14 mm 间隔，重新居中，避免第三个越过框壁。
            slots=[-.014,0,.014] if col=='red' else [0]
            if counts[col]>=len(slots):raise ValueError('料框已满')
            goal=(X+slots[counts[col]],Y)
            if inverse(*goal,self.lengths) is None:raise ValueError('料框超出工作空间')
            yield from go('approach',.84,xy=xy)
            yield from go('align',.10)
            yield from go('lower',.34,z=.0063)
            yield from go('close',.18,grip=.00385)
            yield from go('hold',.08)
            contacts=self.contact(key)
            yield from go('lift',.32,z=.05)
            height=self.pos(key)[2]
            self.lifted[key]=(contacts,float(height))
            if height<.038 or contacts!=2:
                self.history[key]='miss'
                yield from go('miss',.32,grip=0)
                continue
            yield from go('transfer',1.02,xy=goal)
            yield from go('align_bin',.10)
            yield from go('place',.33,z=.007)
            yield from go('release',.14,grip=0)
            yield from go('settle',.09)
            yield from go('retract',.30,z=.050)
            self.history[key]='sorted' if self.inside(key,col) else 'miss'
            counts[col]+=1
        self.name=''
        yield from go('home',.78,xy=(0,sum(self.lengths)))
        yield from go('done',.60)
        for key,state in self.history.items():
            if state=='sorted' and not self.inside(key,self.targets[key][1]):
                self.history[key]='miss'
        self.done=True

    def inside(self,key,col):
        # 根据旋转后的包围盒检查整个工件是否落到目标框内并停在桌面。
        x,y,z=self.pos(key)
        X,Y=BINS[col]
        rot=self.d.body('part_'+key).xmat.reshape(3,3)
        dx,dy,dz=np.abs(rot)@np.full(3,.006)
        return bool(abs(x-X)+dx<=.0231 and abs(y-Y)+dy<=.0151 and abs(z-dz)<.0005)

    def tick(self):
        if not self.done:next(self.job,None)

    def report(self):
        return dict(mode=self.mode,history=self.history,contacts_height_m=self.lifted,
                    positions_m={k:self.pos(k).round(7).tolist() for k in PARTS},
                    detected_xy_m={k:list(p) for k,(p,c) in self.targets.items()},
                    seconds=round(self.d.time-self.start_time,2),events=self.events)
