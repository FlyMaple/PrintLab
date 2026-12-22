"""P013 v001。x 左右，y 入口往後，z 底部往桌面。全部長度為 mm。"""
import json, math, hashlib, shutil
from pathlib import Path
import build123d as b
import trimesh as tm
import numpy as np

root=Path(__file__).resolve().parents[2]
out=root/'Exports/v001'
(out/'parts').mkdir(parents=True,exist_ok=True)
R,pad,t,p=50,45,8,1
wall,lip,rail,window,depth=3,2,46.5,64,102
inside=R+1
outer=inside+wall
pitch=lip+t+p+2
height=2*pitch+lip

def block(x,y,z,w,d,h):
    return b.Pos(x,y,z)*b.Box(w,d,h,align=(b.Align.MIN,)*3)

# 背板與左右兩組獨立支承面。上槽側後開窗，讓手指從杯墊後半圈推向入口。
back=block(-outer,depth,0,2*outer,wall,height)
side=block(inside,0,0,wall,depth,pitch)
side+=block(inside,0,pitch,wall,window,height-pitch)
for z,length in [(0,depth),(pitch,window)]:
    side+=block(rail,0,z,inside-rail,length,lip)
side+=block(34,0,height-lip,inside-34,window,lip)
# 入口與膠面四角倒圓，避免卡住墊緣。
def round_edges(s,r,points):
    edges=[e for e in s.edges() if any((e.center()-b.Vector(*pt)).length<.001 for pt in points)]
    assert len(edges)==len(points)
    return b.fillet(edges,r)
side=round_edges(side,3,[(34,0,27),(34,64,27)])
side=round_edges(side,1.5,[(rail,0,1),(rail,0,14),(rail,window,14),(outer,0,14)])
body=back+side+b.mirror(side,about=b.Plane.YZ)
body=round_edges(body,1.4,[(outer,105,14),(-outer,105,14)])
assert body.is_valid and len(body.solids())==1
b.export_step(body,out/'model.step')
b.export_stl(body,out/'model.stl',tolerance=.01)
shutil.copyfile(out/'model.stl',out/'parts/rack.stl')
mesh=tm.load_mesh(out/'model.stl')
assert mesh.is_volume and mesh.body_count==1 and np.allclose(mesh.extents,[108,105,28])
# 每片從入口到後擋的掃掠包絡，含向左、右各偏移 1 mm 的最差位置。
def sweep(radius,z,h):
    return block(-radius-1,-100,z,2*(radius+1),depth+100,h)
for z in [lip,lip+pitch]:
    for part in [sweep(R,z,t),sweep(pad,z-p,p)]:
        assert (body & part).volume<1e-6
assert pitch-t-p>0 and rail-pad-1>0
# 直徑 14 mm 的球形指腹，接觸圓周後向前推 20 mm。
y=depth-R+math.sqrt((R+7)**2-39**2)
for x in [-39,39]:
    path=b.Pos(x,y,20.5)*b.Rot(90,0,0)*b.Cylinder(7,20,align=(b.Align.CENTER,b.Align.CENTER,b.Align.MIN))
    for solid in [path,b.Pos(x,y,20.5)*b.Sphere(7),b.Pos(x,y-20,20.5)*b.Sphere(7)]:
        assert (body & solid).volume<1e-6
mesh.visual.face_colors=[42,108,113,255]
mesh.apply_scale(.001)
mesh.apply_transform(tm.transformations.rotation_matrix(-math.pi/2,[1,0,0]))
mesh.export(out/'model.glb')
info=dict(revision='v001',verified=True,watertight=True,dimensions_mm=dict(x=108,y=105,z=28),volume_mm3=body.volume,source='Design/v001/build.py',build123d=b.__version__,pad_diameter_mm=2*pad,pad_thickness_mm=p,centered_pad_clearance_mm=rail-pad,vertical_separation_mm=pitch-t-p,sha256={a.name:hashlib.sha256(a.read_bytes()).hexdigest() for a in out.glob('*') if a.is_file() and a.suffix in ('.step','.stl','.glb')})
(out/'build.json').write_text(json.dumps(info,indent=2))
print(info)
