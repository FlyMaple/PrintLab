"""由桌下往上看的配置草圖，單位為 mm。"""
from PIL import Image,ImageDraw,ImageFont
im=Image.new('RGB',(1560,910),'#f6f8f9')
d=ImageDraw.Draw(im)
ink='#1c3443'; rail='#246b70'; disk='#efc18b'; edge='#a4622e'
def label(x,y,s,size,c=ink):
 d.text((x,y),s,font=ImageFont.truetype('/mnt/c/Windows/Fonts/msjhbd.ttc',size),fill=c,anchor='mm')
label(780,58,'桌下杯墊架   /   從下往上看',40)
label(780,115,'杯墊 Ø100 × 8 mm     ·     下方為桌緣，沿箭頭抽出     ·     高度未含背膠',25)
for j,title in enumerate(['A   單片開放滑軌','B   單片包覆托盤','C   雙片堆疊滑軌']):
 x=270+510*j
 label(x,188,title,31)
 def box(a,b,c,e,col,r=0):
  d.rounded_rectangle((x+3*a,410+b*3,x+3*c,410+e*3),r,fill=col)
 box(-53,-53,53,-46,rail,7)
 d.ellipse((x-150,260,x+150,560),fill=disk,outline=edge,width=4)
 for s in [-1,1]:
  a,b=sorted([s*53,s*36])
  box(a,-51,b,36,rail,9)
 if j==1:
  box(-51,-50,51,42,rail,14)
  box(-18,19,18,45,disk,24)
 d.line((x,515,x,603),ink,6)
 d.polygon([(x-13,591),(x,612),(x+13,591)],ink)
 d.line((x-202,619,x+202,619),'#9aaab3',3)
 label(x,655,'入口剖面',21)
 y=698
 d.rectangle((x-193,y-15,x+193,y),'#b5bfc5')
 h=[39,39,63][j]
 for s in [-1,1]:
  a,b=sorted([s*159,s*108])
  d.rectangle((x+a,y,x+b,y+5),rail)
  d.rectangle((x+a,y+h-6,x+b,y+h),rail)
  d.rectangle((x+a if s<0 else x+b-6,y,x+a+6 if s<0 else x+b,y+h),rail)
 if j==1:d.rectangle((x-118,y+h-6,x+118,y+h),rail)
 for k in range(1+(j==2)):
  v=y+h-7-24*k
  d.rounded_rectangle((x-150,v-23,x+150,v),9,disk,outline=edge,width=2)
 label(x,804,['約 13 mm 高','約 13 mm 高','約 21 mm 高'][j],27)
 label(x,856,['指腹直接推底面，最省料','底部遮蔽，從前方缺口抽取','可收兩片，取上片需先移開下片'][j],23,rail)
 im.crop((x-250,149,x+250,890)).save('Preview/'+chr(65+j)+'.png')
im.save('Preview/options.png')
