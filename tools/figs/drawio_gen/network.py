from dd import *
d=D('fig_network')
img=open('img.txt').read()
def cube(x,y,fw,fh,dep,fill='#F0F0F0'):
    d.v(x,y,fw+dep,fh+dep,'',f'shape=cube;whiteSpace=wrap;html=1;boundedLbl=1;backgroundOutline=1;size={dep};darkOpacity=0.05;darkOpacity2=0.12;fillColor={fill};strokeColor=#000000;strokeWidth=1.3;flipH=1;')
def lab(cx,y,w,h,t,top=False): d.text(cx-w/2,y,w,h,t)
cy=65
# row1
cs=[(32,'640 × 384<br>3 ch',60,36,4),(108,'320 × 192<br>16 ch',48,30,8),(184,'160 × 96<br>64 ch',40,25,12),(272,'80 × 48<br>128 ch',34,21,14),(360,'40 × 24<br>128 ch',30,18,14),(448,'20 × 12<br>256 ch',26,16,18)]
prev=None
for i,(cx,t,fw,fh,dep) in enumerate(cs):
    x=cx-(fw+dep)/2; y=cy-(fh+dep)/2
    cube(x,y,fw,fh,dep)
    if i==0:
        d.v(x,y+dep,fw,fh,'',f'shape=image;imageAspect=0;image={img};html=1;strokeColor=#000000;strokeWidth=1.3;')
    d.text(cx-40,0,80,34,t)
    if prev is not None: d.arrow([(prev,cy),(x,cy)])
    prev=x+fw+dep
# rules
d.arrow([(0,104),(66,104)],end=False,color='#666666',sw=1); d.arrow([(84,104),(480,104)],end=False,color='#666666',sw=1)
d.text(-4,108,76,34,'Input image<br>(letterboxed)')
d.text(226,108,274,34,'Backbone<br>(convolution, stride 2 at each stage)')
# loop and skip
LY=158
d.arrow([(prev,cy),(498,cy),(498,LY),(40,LY),(40,202)])
d.arrow([(184,cy+ (25+12)/2),(184,208)])
# row2
c2=223
cube(11,c2-(27+14)/2,44,27,14); d.text(-5+0,248,90,34,'80 × 48<br>64 ch')
cube(100,c2-(16+14)/2,80,16,14); d.text(96,248,98,34,'160 × 23<br>64 ch')
cube(222,c2-(14+4)/2,56,14,4); d.text(214,248,72,34,'160 × 23<br>3 ch')
d.arrow([(prev:=69,c2),(100,c2)]); d.arrow([(194,c2),(222,c2)])
def slab(y): d.v(304,y,15,40,'',f'shape=cube;whiteSpace=wrap;html=1;boundedLbl=1;backgroundOutline=1;size=4;darkOpacity=0.05;darkOpacity2=0.12;fillColor=#FFFFFF;strokeColor=#000000;strokeWidth=1.3;flipH=1;')
slab(176); slab(230)
d.arrow([(278,c2),(304,196)]); d.arrow([(278,c2),(304,250)])
d.text(324,178,76,36,'position<br>23 × 3',align='left'); d.text(324,232,76,36,'existence<br>23 × 3',align='left')
# rules row2
RY=288
d.arrow([(0,RY),(82,RY)],end=False,color='#666666',sw=1); d.arrow([(96,RY),(284,RY)],end=False,color='#666666',sw=1)
d.arrow([(300,RY),(400,RY)],end=False,color='#666666',sw=1); d.arrow([(410,RY),(531,RY)],end=False,color='#666666',sw=1)
d.text(-4,292,90,54,'Neck<br>(upsampling<br>and fusion)')
d.text(96,292,188,54,'Head<br>(row anchors; softmax over 160 columns in each row)')
d.text(300,292,100,54,'Output<br>(3 paths ×<br>23 rows)')
d.text(410,292,121,70,'Row anchors and the horizontal position of each path')
# plot
fx,fy,fw,fh=401,170,130,104
d.box(fx,fy,fw,fh,'',sw=1.3)
d.arrow([(fx,fy+17),(fx+fw,fy+17)],end=False,color='#000000',sw=1)
d.text(fx+3,fy+1,60,16,'horizon',align='left')
YK=lambda k: fy+98-8.7*k
cx=fx+65
for k in range(8): d.arrow([(fx+3,YK(k)),(fx+fw-3,YK(k))],end=False,color='#B3B3B3',sw=0.5,dashed=True)
B='#0000CC'; Gc='#008C00'; R='#CC0000'
d.arrow([(cx,YK(0)),(cx,YK(7))],end=False,color=B,sw=1.3)
def dot(x,y,c): d.v(x-2.2,y-2.2,4.4,4.4,'',f'ellipse;html=1;fillColor={c};strokeColor={c};')
for k in range(8): dot(cx,YK(k),B)
off=lambda k:2.25*k*k
import numpy as np
for sgn,c in ((-1,Gc),(1,R)):
    pts=[(cx+sgn*off(k),YK(k)) for k in np.linspace(0,5.4,14)]
    d.arrow(pts,end=False,color=c,sw=1.5)
    for k in range(6): dot(cx+sgn*off(k),YK(k),c)
d.text(fx+3,fy+19,30,16,'left',align='left',color=Gc)
d.text(fx+fw/2-30,fy+19,60,16,'straight',color=B)
d.text(fx+fw-34,fy+19,31,16,'right',align='right',color=R)
d.save()
