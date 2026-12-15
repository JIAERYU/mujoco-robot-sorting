"""运行两组对照，确认位置、触点和升高量。加 --vision 启用相机。"""
import sys,json
from controller import Lab
from build_scene import PARTS
from math import dist
def test(mode,vision):
    lab=Lab(mode,vision)
    while not lab.done: lab.tick()
    print(mode,lab.history,lab.lifted)
    print(lab.report()['positions_m'])
    expected='ABE' if mode=='standard' else 'ABCE'
    for key in PARTS:
        p,c=lab.targets[key]
        assert dist(p,PARTS[key])<.0007,(key,p)
        if key in expected:
            assert lab.history[key]=='sorted' and lab.lifted[key][0]==2 and lab.lifted[key][1]>.038
        else:
            assert lab.history[key]=='unreachable' and dist(lab.pos(key)[:2],PARTS[key])<.0001
    return lab.report()
if __name__=='__main__':
    results=[test(k,'--vision' in sys.argv) for k in ('standard','long')]
    if '--save' in sys.argv:
        with open('results_vision.json' if '--vision' in sys.argv else 'results_xy.json','w') as f:
            json.dump(results,f,indent=2)
    print('PASS')
