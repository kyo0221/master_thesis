from dd import *
d=D('fig_system')
X0=24; W=360; GX=X0+W      # main column
LW=98; LX=585-LW           # localization col
BX=X0+84
def row(y,h,title,boxes,gap=6,tw=80):
    d.group(X0,y,W,h,title,tw=tw)
    x=BX
    for lab,w in boxes:
        d.box(x,y+5,w,h-10,lab); x+=w+gap
sens=(0,66); perc=(104,50); plan=(192,50); ctrl=(280,50); veh=(368,50)
row(*sens,'Sensing',[('Camera',70),('Wheel and<br>caster<br>encoders',90),('Inertial<br>navigation<br>system',96)])
row(*perc,'Perception',[('Path generation<br>(CNN)',132),('Signal and<br>obstacle detection',132)])
row(*plan,'Planning',[('Path<br>smoothing',80),('Local path<br>planning',80),('Velocity<br>planning',80)],gap=14)
row(*ctrl,'Control',[('Path following',118),('Chassis control',118)],gap=34)
d.group(X0,veh[0],W,veh[1],'Vehicle')
d.box(BX,veh[0]+5,118,40,'In-wheel motors')
y=plan[0]+25
for i in range(2):
    x=BX+80*(i+1)+14*i; d.arrow([(x,y),(x+14,y)])
d.arrow([(BX+118,ctrl[0]+25),(BX+118+34,ctrl[0]+25)])
AX=BX+20
def va(a,b,lab,lw):
    d.arrow([(AX,a),(AX,b)]); d.text(AX+8,a+(b-a)/2-9,lw,18,lab,align='left')
va(sens[0]+sens[1],perc[0],'Camera image',110)
va(perc[0]+perc[1],plan[0],'Target path, obstacles, signal stop point',300)
va(plan[0]+plan[1],ctrl[0],'Local path with velocity profile',240)
va(ctrl[0]+ctrl[1],veh[0],'Wheel speed commands',200)
d.group(LX,0,LW,ctrl[0]+ctrl[1],'Localization',tw=96)
d.box(LX+8,38,LW-16,32,'Odometry')
d.box(LX+8,112,LW-16,40,'Route<br>command')
d.arrow([(LX+LW/2,70),(LX+LW/2,112)])
def la(y,lab,lines=2,fwd=False):
    d.arrow([(GX,y),(LX,y)] if fwd else [(LX,y),(GX,y)])
    d.text(GX+2,y-5-17*lines,LX-GX-4,17*lines,lab,valign='bottom')
la(sens[0]+48,'Wheel speed,<br>attitude',fwd=True)
la(perc[0]+25,'Route<br>command')
la(plan[0]+25,'Odometry,<br>route command')
la(ctrl[0]+25,'Odometry',1)
d.box(LX,veh[0],LW,veh[1],'Topological<br>map',fill='#F0F0F0')
d.arrow([(LX+22,veh[0]),(LX+22,ctrl[0]+ctrl[1])]); d.text(LX+30,ctrl[0]+ctrl[1]+10,70,18,'Map data',align='left')
d.arrow([(X0,sens[0]+40),(19,sens[0]+40),(19,ctrl[0]+36),(X0,ctrl[0]+36)])
d.text(-66,175,140,18,'Caster angle feedback',rot=270)
d.save()
