"""Windows: python run.py [--long] [--xy] [--headless]"""
import argparse
import time
import queue
from pathlib import Path
import mujoco as mj
from controller import Lab

def run_viewer(lab):
    import mujoco.viewer as viewer
    import glfw
    # 离屏拍照会把新建窗口的默认可见性设为 false，打开主窗口前恢复。
    if not glfw.init():raise RuntimeError("GLFW initialization failed")
    glfw.default_window_hints()
    keys=queue.SimpleQueue()
    paused=False
    slow=False
    top=False
    with viewer.launch_passive(lab.m,lab.d,key_callback=keys.put,
                              show_left_ui=False,show_right_ui=False) as win:
        def camera():
            with win.lock():
                win.cam.type=mj.mjtCamera.mjCAMERA_FREE
                win.cam.lookat[:]=[.022,.090,.029]
                win.cam.distance=.64 if top else .68
                win.cam.azimuth=90 if top else 104
                win.cam.elevation=-89.9 if top else -48
        camera()
        deadline=time.perf_counter()
        last_info=''
        while win.is_running():
            while not keys.empty():
                key=keys.get()
                if key==ord('P'):paused=not paused
                elif key==ord('R'):
                    lab.restart()
                    paused=False
                elif key==ord('T'):
                    top=not top
                    camera()
                elif key==ord('S'):slow=not slow
            if not paused and not lab.done:
                lab.tick()
                if not slow:lab.tick()
            info=f"{lab.mode.upper()}    {lab.name}  {lab.state.upper()}    IN {list(lab.history.values()).count('sorted')}/5"
            if paused: info+='   PAUSED'
            if slow:info+='   0.5x'
            if info!=last_info:
                print(info,flush=True)
                win.set_texts((None,None,info+'\nP Pause   R Replay   T View   S Slow',None))
                last_info=info
            win.sync()
            deadline+=.020
            now=time.perf_counter()
            if now>deadline:deadline=now
            else:time.sleep(deadline-now)

def main():
    p=argparse.ArgumentParser()
    p.add_argument('--long',action='store_true',help='14 + 10 cm')
    p.add_argument('--xy',action='store_true',help='use known XY instead of RGB-D')
    p.add_argument('--headless',action='store_true',help='run without the interactive viewer')
    p.add_argument('--photo',action='store_true',help='write camera.ppm')
    args=p.parse_args()
    lab=Lab('long' if args.long else 'standard',not args.xy,'camera.ppm' if args.photo else None)
    for k,((x,y),c) in lab.targets.items():
        print(f'{k} {c:4}  ({x*100:.2f}, {y*100:.2f}) cm')
    if args.headless:
        while not lab.done:lab.tick()
    else:run_viewer(lab)
    print(lab.history)
if __name__=='__main__':main()
