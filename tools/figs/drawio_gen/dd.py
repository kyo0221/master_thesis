import re
from xml.sax.saxutils import quoteattr
OUT='/home/kyo/master_thesis/images/drawio/'
FONT='Helvetica'
class D:
    def __init__(s,name): s.name=name; s.cells=[]; s.n=1
    def _i(s): s.n+=1; return f'c{s.n}'
    def v(s,x,y,w,h,value,style):
        s.cells.append(f'<mxCell id="{s._i()}" value={quoteattr(value)} style={quoteattr(style)} vertex="1" parent="1"><mxGeometry x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" as="geometry"/></mxCell>')
    def box(s,x,y,w,h,label,fill='#FFFFFF',stroke='#000000',sw=1.3,fs=14,bold=False,dashed=False,color='#000000',extra=''):
        st=(f'rounded=0;whiteSpace=wrap;html=1;fontFamily={FONT};fontSize={fs};fillColor={fill};strokeColor={stroke};strokeWidth={sw};'
            f'align=center;verticalAlign=middle;fontColor={color};spacing=2;'+('fontStyle=1;' if bold else '')+('dashed=1;dashPattern=6 3;' if dashed else '')+extra)
        s.v(x,y,w,h,label,st)
    def group(s,x,y,w,h,title,tw=80,fs=14):
        s.box(x,y,w,h,'',fill='none',stroke='#666666',sw=1,dashed=True)
        s.text(x+6,y+4,tw,18,title,align='left',bold=True,fs=fs)
    def text(s,x,y,w,h,label,align='center',fs=14,bold=False,color='#000000',rot=0,valign='middle',extra=''):
        st=(f'text;html=1;whiteSpace=wrap;fontFamily={FONT};fontSize={fs};align={align};verticalAlign={valign};fillColor=none;strokeColor=none;fontColor={color};'
            'spacing=0;spacingLeft=0;spacingRight=0;'+('fontStyle=1;' if bold else '')+(f'rotation={rot};' if rot else '')+extra)
        s.v(x,y,w,h,label,st)
    def arrow(s,pts,color='#000000',sw=1.3,dashed=False,end=True,start=False,endsize=6):
        st=(f'html=1;rounded=0;strokeColor={color};strokeWidth={sw};endArrow={"classic" if end else "none"};startArrow={"classic" if start else "none"};endFill=1;startFill=1;endSize={endsize};startSize={endsize};'
            +('dashed=1;dashPattern=3 3;' if dashed else ''))
        mid=''.join(f'<mxPoint x="{x:.1f}" y="{y:.1f}"/>' for x,y in pts[1:-1])
        arr=f'<Array as="points">{mid}</Array>' if mid else ''
        s.cells.append(f'<mxCell id="{s._i()}" style={quoteattr(st)} edge="1" parent="1"><mxGeometry relative="1" as="geometry"><mxPoint x="{pts[0][0]:.1f}" y="{pts[0][1]:.1f}" as="sourcePoint"/><mxPoint x="{pts[-1][0]:.1f}" y="{pts[-1][1]:.1f}" as="targetPoint"/>{arr}</mxGeometry></mxCell>')
    def save(s):
        xml=(f'<mxfile host="drawio"><diagram id="{s.name}" name="{s.name}"><mxGraphModel dx="1000" dy="800" grid="0" gridSize="10" guides="1" tooltips="1" connect="1" arrows="1" fold="1" page="1" pageScale="1" pageWidth="1600" pageHeight="1200" background="#FFFFFF" math="0" shadow="0"><root><mxCell id="0"/><mxCell id="1" parent="0"/>'
             +''.join(s.cells)+'</root></mxGraphModel></diagram></mxfile>')
        open(OUT+s.name+'.drawio','w').write(xml)
