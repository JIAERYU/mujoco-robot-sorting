"""生成独立的 MJCF。尺寸为米，角度为弧度。只需 Python 标准库。"""
from pathlib import Path
import math
from xml.dom.minidom import parseString

ROOT=Path(__file__).resolve().parent
LENGTHS={'standard':(.10,.08),'long':(.14,.10)}
PARTS={'A':(.07,.12),'B':(.12,.06),'C':(.22,.05),'D':(.005,.005),'E':(.08,.10)}
BINS={'red':(-.12,.08),'blue':(-.08,.12)}
COLORS=dict(red='.96 .083 .057',blue='.028 .32 .98',snow='.88 .94 .99',
            navy='.075 .13 .21',steel='.35 .44 .54',mint='.02 .73 .66',
            black='.024 .05 .085',table='.41 .51 .59',ink='.23 .33 .42',
            light='.69 .81 .87',orange='1 .55 .06')
def color(name):
    return 'red' if name in 'ACE' else 'blue'

def scene(mode):
    a,b=LENGTHS[mode]
    xml=[]
    put=xml.append
    put('''<mujoco model="Robot Arm Lab">
    <compiler angle="radian" autolimits="true"/>
    <option timestep="0.0005" integrator="implicitfast" cone="elliptic" impratio="30" gravity="0 0 -9.81" iterations="60" tolerance="1e-10"/>
    <size memory="24M"/>
    <statistic center=".02 .09 .035" extent=".43"/>
    <visual><global azimuth="90" elevation="-36" offwidth="1280" offheight="960" fovy="38"/>
    <quality shadowsize="2048" offsamples="2"/><map znear=".005" zfar="10" shadowscale="1.5"/>
    <headlight ambient=".46 .46 .46" diffuse=".42 .42 .42" specular=".12 .12 .12"/></visual>
    <default>
    <geom contype="0" conaffinity="0" group="1" density="360"/>
    <default class="solid"><geom contype="1" conaffinity="1" friction="1.2 .001 .0001" solref=".003 1" solimp=".97 .995 .0005"/></default>
    </default><asset>''')
    for name,rgb in COLORS.items():
        put(f'<material name="{name}" rgba="{rgb} 1" specular=".24" shininess=".35"/>')
    put('''</asset><worldbody>
    <light pos="-.23 -.2 .56" dir=".36 .42 -1" directional="true" diffuse=".57 .56 .54" specular=".18 .18 .18"/>
    <light pos=".3 .28 .48" dir="-.4 -.2 -1" directional="true" castshadow="false" diffuse=".26 .29 .33"/>
    <camera name="overview" pos=".30 -.48 .438" xyaxes=".9 .43 0 -.235 .49 .84" fovy="36"/>
    <camera name="top" pos=".03 .09 .50" fovy="42"/>
    <geom type="plane" size="2 2 .1" pos="0 0 -.026" material="navy" group="0"/>
    ''')
    def coords(v):return ' '.join(f'{x:.8g}' for x in v)
    def geom(kind,pos,size,mat,opts=''):
        put(f'<geom type="{kind}" pos="{coords(pos)}" size="{coords(size)}" material="{mat}" {opts}/>')
    def box(pos,half,mat,opts=''):geom('box',pos,half,mat,opts)
    def cyl(pos,r,h,mat,opts=''):geom('cylinder',pos,(r,h),mat,opts)
    def rod(x0,x1,z,r,mat):
        put(f'<geom type="capsule" fromto="{x0} 0 {z} {x1} 0 {z}" size="{r}" material="{mat}"/>')
    box((.03,.09,-.015),(.244,.183,.010),'black')
    box((.03,.09,-.007),(.241,.18,.002),'mint')
    box((.03,.09,-.0025),(.24,.179,.0025),'table','name="bench" class="solid" group="0"')
    for ix in range(-10,14):
        box((ix*.02,.09,0),(.00013,.178,.000015),'ink' if ix==0 else 'steel')
    for iy in range(-4,14):
        box((.03,iy*.02,0),(.239,.00013,.000015),'ink' if iy==0 else 'steel')
    for X in [-.198,.258]:
        for Y in [-.077,.257]:
            cyl((X,Y,0),.004,.00025,'navy')
            cyl((X,Y,.00025),.002,.0001,'light')
    for col,(X,Y) in BINS.items():
        for s in [-1,1]:
            box((X+.024*s,Y,.005),(.001,.017,.005),col,'class="solid"')
            box((X,Y+.016*s,.005),(.023,.001,.005),col,'class="solid"')
        box((X,Y,0),(.0229,.0149,.00005),'light')
    # 悬挑支座留出原点下的 D 工件。支架外观和水平臂不参与碰撞。
    box((0,-.056,.005),(.033,.023,.005),'navy')
    box((0,-.056,.046),(.016,.014,.040),'snow')
    box((0,-.070,.046),(.010,.001,.034),'steel')
    box((0,-.028,.088),(.016,.042,.008),'navy')
    for x in [-.025,.025]:
        for y in [-.067,-.045]:cyl((x,y,.010),.0025,.001,'steel')
    cyl((0,0,.096),.017,.006,'steel')
    cyl((0,0,.102),.017,.002,'mint')
    put(f'<body name="upper" pos="0 0 .116" euler="0 0 {math.pi/2}"><joint name="shoulder" axis="0 0 1" armature=".003" damping=".03"/>')
    cyl((0,0,0),.019,.012,'snow')
    cyl((0,0,.012),.015,.002,'navy')
    cyl((0,0,.014),.008,.0008,'mint')
    box((a/2,0,0),(a/2,.013,.009),'snow')
    box((a/2,0,.009),(a*.31,.003,.0007),'navy')
    for j in range(3):box((a*.27+j*.007,0,.010),(.001,.003,.0003),'mint')
    cyl((a,0,0),.015,.011,'snow')
    cyl((a,0,.011),.011,.002,'steel')
    cyl((a,0,.013),.007,.001,'navy')
    put(f'<body name="forearm" pos="{a} 0 -.025"><joint name="elbow" axis="0 0 1" armature=".0012" damping=".012"/>')
    cyl((0,0,0),.014,.013,'navy')
    cyl((0,0,.009),.0145,.001,'mint')
    box((b/2,0,0),(b/2,.010,.007),'mint')
    box((b/2,0,.007),(b*.29,.004,.0005),'navy')
    cyl((b,0,0),.012,.012,'navy')
    cyl((b,0,.011),.0124,.001,'mint')
    put(f'<body name="carriage" pos="{b} 0 -.041" gravcomp="1"><joint name="lift" type="slide" axis="0 0 1" range="-.046 .003" armature=".025"/>')
    cyl((0,0,.063),.0048,.046,'steel')
    cyl((0,0,.109),.006,.002,'navy')
    put('<body name="wrist" gravcomp="1" euler="0 0 -1.5707963267948966"><joint name="yaw" axis="0 0 1" armature=".00025"/>')
    cyl((0,0,.021),.008,.004,'snow')
    box((0,0,.0155),(.006,.013,.004),'navy')
    box((0,-.013,.0155),(.004,.0004,.0013),'orange')
    put('<site name="tcp" pos="0 0 0" size=".0007" rgba="0 0 0 0"/>')
    for label,s in [('north',1),('south',-1)]:
        put(f'<body name="{label}" pos="0 {s*.01025} 0" gravcomp="1"><joint name="{label}_slide" type="slide" axis="0 {-s} 0" range="-.0005 .006" armature=".003"/>')
        box((0,0,.008),(.003,.00125,.004),'steel')
        box((0,0,0),(.003,.00125,.0048),'black',f'name="{label}_pad" class="solid" mass=".002" friction="1.8 .003 .0002" condim="4" solref=".002 1"')
        put('</body>')
    put('</body></body></body></body>')
    for name,(x,y) in PARTS.items():
        put(f'<body name="part_{name}" pos="{x} {y} .0061"><freejoint/>')
        box((0,0,0),(.006,.006,.006),color(name),f'name="block_{name}" group="2" class="solid" mass=".0015"')
        put('</body>')
    put('</worldbody><actuator>')
    for name,kp,kv in [('shoulder',145,1.7),('elbow',85,.78),('lift',4200,28),('yaw',26,.17),('north_slide',340,2.6),('south_slide',340,2.6)]:
        put(f'<position name="drive_{name}" joint="{name}" kp="{kp}" kv="{kv}"/>')
    put('</actuator></mujoco>')
    return parseString(''.join(xml)).toprettyxml(indent='  ')
if __name__=='__main__':
    for mode in LENGTHS:
        (ROOT/f'{mode}.xml').write_text(scene(mode),encoding='utf8')
