from dd import *
d=D('fig_sil')
G='#E6E6E6'
Tg=76; GX=40; GW=545
d.box(0+51,0,170,40,'Path generation model',fill=G,dashed=True)
d.arrow([(105,40),(105,Tg+26)]); d.text(113,40,100,Tg-40,'Target path',align='left')
d.box(GX,Tg,GW,192,'',fill='none',stroke='#666666',sw=1)
d.text(GX+GW-260,Tg+3,254,20,'Implemented software (unchanged)',align='right',bold=True)
y1=Tg+26; xs=[51,189,327,465]
for x,l in zip(xs,['Path<br>smoothing','Local path<br>planning','Velocity<br>planning','Path<br>following']): d.box(x,y1,108,52,l)
for a,b in zip(xs[:-1],xs[1:]): d.arrow([(a+108,y1+26),(b,y1+26)])
y2=y1+52+30
d.box(327,y2,108,52,'Stop point<br>generation')
d.arrow([(381,y2),(381,y1+52)])
# bottom row
yb=Tg+192+36; hb=46
d.box(244,yb,112,hb,'Detection<br>model',fill=G,dashed=True); d.box(372,yb,130,hb,'Odometry<br>(true pose)',fill=G,dashed=True); d.box(520,yb,65,hb,'Vehicle<br>model',fill=G,dashed=True)
Jy=Tg+192+18
# detections
d.arrow([(300,yb),(300,Jy)],end=False); d.text(306,Jy+2,90,yb-Jy-4,'Detections',align='left')
d.arrow([(300,Jy),(243,Jy),(243,y1+52)]); d.arrow([(300,Jy),(381,Jy),(381,y2+52)])
d.v(297,Jy-3,6,6,'','ellipse;html=1;fillColor=#000000;strokeColor=none;')
# odometry
d.arrow([(437,yb),(437,Tg+192)]); d.text(443,Jy+2,80,yb-Jy-4,'Odometry',align='left')
# commands
d.arrow([(550,y1+52),(550,yb)]); d.text(Jy and 440,y1+52+14,104,60,'Velocity and<br>steering<br>commands',align='right')
# true pose bus
Bus=yb+hb+30
d.arrow([(552,yb+hb),(552,Bus),(22,Bus),(22,20),(51,20)])
d.arrow([(300,Bus),(300,yb+hb)]); d.arrow([(437,Bus),(437,yb+hb)])
for x in (300,437): d.v(x-3,Bus-3,6,6,'','ellipse;html=1;fillColor=#000000;strokeColor=none;')
d.text(-62+0,150,140,18,'True pose',rot=270)
# legend
d.box(330,2,30,18,'',fill='#FFFFFF')
d.text(368,0,220,22,'Implemented software',align='left')
d.box(330,30,30,18,'',fill=G,dashed=True)
d.text(368,28,220,22,'Simulated model',align='left')
d.save()
