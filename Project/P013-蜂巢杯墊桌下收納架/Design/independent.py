"""雙槽配置與抽取路徑尺寸檢核，單位 mm，左槽在分層款上方。"""
from PIL import Image, ImageDraw, ImageFont
from math import hypot
from pathlib import Path
out=Path(__file__).resolve().parents[1]/'Preview'
ink='#193449'
rail='#216969'
paper='#f7f9fa'
colors=['#f3c58a','#96c9e0']
im=Image.new('RGB',(1800,1120),paper)
d=ImageDraw.Draw(im)
def label(x,y,s,size,color=ink):
 d.text((x,y),s,font=ImageFont.truetype('/mnt/c/Windows/Fonts/msjhbd.ttc',size),fill=color,anchor='mm')
label(900,60,'雙槽杯墊架   /   兩片可各自抽取',48)
label(900,128,'由桌下往上看，箭頭指向桌緣    ·    每槽淨寬 102 mm、淨高 9 mm',28)
d.line((900,190,900,1060),'#ced9df',3)
for idx,spacing in enumerate((106,60)):
 cx=450+900*idx
 label(cx,221,['D   左右並排','E   上下分層，左右錯開'][idx],38)
 label(cx,285,f'寬 {106+spacing} × 深 102 × 高 {13+11*idx} mm',31,rail)
 for side in (-1,1):
  x=cx+spacing*side*1.75
  y=524
  def box(a,b,c,e,col):
   d.rectangle((x+a*3.5,y+b*3.5,x+c*3.5,y+e*3.5),col)
  box(-53,-52,53,-50,rail)
  d.ellipse((x-175,y-175,x+175,y+175),colors[(side+1)//2],outline=ink,width=3)
  for s in [-1,1]:
   a,b=sorted([s*53,s*36])
   box(a,-52,b,36,rail)
  # 指腹以直徑 24 mm 圓形表示，沿底面向桌緣直推。
  u=x+side*20*3.5
  d.ellipse((u-42,y+35,u+42,y+119),outline=ink,width=4)
  d.line((u,y+77,u,y+213),ink,7)
  d.polygon([(u-15,y+205),(u,y+230),(u+15,y+205)],ink)
  label(u,y-44,('上槽' if side<0 else '下槽') if idx else ('左槽' if side<0 else '右槽'),28)
  # 兩杯墊沿深度方向直線移動，橫向或高度間隙保持不變。
  clearance=spacing-100 if not idx else 11-8
  finger=min(36-20-12,spacing+20-53-12)
  assert clearance>0 and finger>0 and hypot(20,22)+12<48
  print(idx,side,'disc clearance',clearance,'finger lateral clearance',finger)
  y0=888+(side+1)*11*1.75*idx
  def front(a,b,c,e,col):
   d.rectangle((x+a*3.5,y0+b*3.5,x+c*3.5,y0+e*3.5),col)
  if side==-1:front(-53,-4,53+spacing,0,'#b8c5cd')
  if idx and side==1:front(51,-11,53,0,rail)
  for s in [-1,1]:
   a,b=sorted([s*53,s*36])
   front(a,0,b,2,rail)
   front(a,11,b,13,rail)
   a,b=sorted([s*53,s*51])
   front(a,0,b,13,rail)
  d.rounded_rectangle((x-175,y0+10.5,x+175,y0+38.5),9,colors[(side+1)//2])
 d.line((cx-386,772,cx+386,772),'#a4b4be',4)
 label(cx,827,'從桌緣看入口',26)
 label(cx,1039,['兩槽同高，單手就能推取任一片','左上、右下各有一處露出的底面'][idx],29)
 im.crop((cx-440,175,cx+440,1080)).save(out/('DE'[idx]+'.png'))
im.save(out/'independent.png')
