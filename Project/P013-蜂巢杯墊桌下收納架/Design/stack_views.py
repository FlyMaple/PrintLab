"""P013 配置圖。原點在前緣中央，y 往桌內、z 向上，毫米。"""
from pathlib import Path
from math import sqrt
from PIL import Image,ImageDraw,ImageFont
out=Path(__file__).resolve().parents[1]/'Preview'
ink='#183244'; rail='#216969'; upper='#f2bf80'; lower='#a1cee4'; pad='#38434e'; bg='#f7fafb'
sheet=Image.new('RGB',(2160,1660),bg)
def text(x,y,s,size,c=ink):
 d.text((x,y),s,fill=c,font=ImageFont.truetype('/mnt/c/Windows/Fonts/msjhbd.ttc',size),anchor='mm')
for i,(sides,start,title) in enumerate([('LR',64,'雙側長缺口'),('R',64,'右側長缺口'),('L',64,'左側長缺口'),('LR',74,'雙側短缺口')]):
 im=Image.new('RGB',(1080,830),bg); d=ImageDraw.Draw(im)
 def rect(a,b,c,e,color):
  d.rectangle((min(a,c),min(b,e),max(a,c),max(b,e)),color)
 text(540,58,f'{i+1}    {title}',40)
 text(540,119,'寬 108 × 深 105 × 高 28 mm   /   背膠另計',25)
 scale=4
 def top(a,b,c,e,col):rect(276+4*a,606-b*4,276+4*c,606-e*4,col)
 def front(a,b,c,e,col):rect(276+4*a,775-b*4,276+4*c,775-e*4,col)
 def right(a,b,c,e,col):rect(604+4*a,775-b*4,604+4*c,775-e*4,col)
 text(276,156,'俯視   ·   下方為桌緣',22)
 d.ellipse((76,198,476,598),upper,outline=ink,width=2)
 for z,color in [(2,lower),(15,upper)]:
  front(-45,z-1,45,z,pad); right(7,z-1,97,z,pad)
  d.rounded_rectangle((76,775-4*(z+8),476,775-4*z),8,color)
  d.rounded_rectangle((612,775-4*(z+8),1012,775-4*z),8,color)
 for sign,name in [(-1,'L'),(1,'R')]:
  limit=start if name in sides else 102
  top(34*sign,0,54*sign,limit,rail)
  front(51*sign,0,54*sign,28,rail)
  front(34*sign,26,54*sign,28,rail)
  for z in (0,13):front(46.5*sign,z,54*sign,z+2,rail)
  if name in sides:
   # 半徑 7 的指腹沿 x = ±39 進入，沿 -y 推移。
   y=52+sqrt(57**2-39**2)
   travel=20 if start==64 else 10
   assert y+7<102 and y-travel-7>start and 39-7>30
   x=276+156*sign; v=606-y*4
   d.ellipse((x-28,v-28,x+28,v+28),outline=ink,width=4)
   d.line((x,v,x,v+4*travel),ink,6)
   a=v+4*travel
   d.polygon([(x,a+9),(x-12,a-8),(x+12,a-8)],ink)
 top(-54,102,54,105,rail)
 right(0,0,105,13,rail); right(0,13,start if 'R' in sides else 102,28,rail); right(102,13,105,28,rail)
 text(276,636,'正視   ·   兩槽入口',23);text(814,636,'右視   ·   左方為桌緣',23)
 text(810,211,'上層側推行程估算',27)
 text(810,277,f'{travel} mm',53,rail)
 text(810,360,'上層   偶爾收納，從側後方推',25)
 text(810,413,'下層   日常取用，從底面推',25)
 text(810,480,'每槽淨高 11 mm',24)
 text(810,525,'杯墊 Ø100 × 8 mm',24)
 text(810,570,'止滑墊 Ø90 × 1 mm',24)
 im.save(out/f'stack-{i+1}.png')
 sheet.paste(im,(1080*(i%2),830*(i//2)))
d=ImageDraw.Draw(sheet)
d.line((1080,20,1080,1640),'#c6d2d7',3);d.line((20,830,2140,830),'#c6d2d7',3)
sheet.save(out/'stack.png')
