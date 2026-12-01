"""draw.io 版の図 3 点 (fig_smooth, fig_frenet, decomp_concept) を生成する。
実行: python3 tools/figs/decomp_concept_drawio.py -> images/drawio/<name>.drawio (PDF 化は drawio CLI)"""
import base64, math, re, zlib
import urllib.parse
from xml.sax.saxutils import escape, quoteattr
import numpy as np

OUT = '/home/kyo/master_thesis/images/drawio/'
FONT = 'Helvetica'


class Fig:
    def __init__(self, name, size=14):
        self.name, self.size, self.cells, self.n = name, size, [], 1

    def _id(self):
        self.n += 1
        return f'c{self.n}'

    def add(self, s):
        self.cells.append(s)

    def vertex(self, x, y, w, h, style, value=''):
        self.add(f'<mxCell id="{self._id()}" value={quoteattr(value)} style={quoteattr(style)} vertex="1" parent="1">'
                 f'<mxGeometry x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" as="geometry"/></mxCell>')

    def line(self, pts, color='#000000', w=1.0, dash=None, start=None, end=None, size=6):
        st = f'html=1;rounded=0;strokeColor={color};strokeWidth={w};endArrow={end or "none"};startArrow={start or "none"};endFill=1;startFill=1;endSize={size};startSize={size};'
        if dash:
            st += f'dashed=1;dashPattern={dash};'
        mid = ''.join(f'<mxPoint x="{px:.1f}" y="{py:.1f}"/>' for px, py in pts[1:-1])
        arr = f'<Array as="points">{mid}</Array>' if mid else ''
        self.add(f'<mxCell id="{self._id()}" style={quoteattr(st)} edge="1" parent="1"><mxGeometry relative="1" as="geometry">'
                 f'<mxPoint x="{pts[0][0]:.1f}" y="{pts[0][1]:.1f}" as="sourcePoint"/>'
                 f'<mxPoint x="{pts[-1][0]:.1f}" y="{pts[-1][1]:.1f}" as="targetPoint"/>{arr}</mxGeometry></mxCell>')

    def stencil(self, paths, fill=None, stroke='#000000', w=1.0, hatch=False, dash=None, opacity=100):
        """paths: list of point lists. fill/closed polygon, or hatch (open segments, stroke only)"""
        allp = [p for pa in paths for p in pa]
        x0, y0 = min(p[0] for p in allp), min(p[1] for p in allp)
        W = max(max(p[0] for p in allp) - x0, 1.0)
        H = max(max(p[1] for p in allp) - y0, 1.0)
        body = ''
        for pa in paths:
            seg = f'<move x="{pa[0][0]-x0:.2f}" y="{pa[0][1]-y0:.2f}"/>' + ''.join(
                f'<line x="{p[0]-x0:.2f}" y="{p[1]-y0:.2f}"/>' for p in pa[1:])
            body += f'<path>{seg}{"" if hatch else "<close/>"}</path>'
        if hatch:
            xml = f'<shape name="s" w="{W:.2f}" h="{H:.2f}" aspect="variable" strokewidth="inherit"><connections/><foreground>{body.replace("</path>", "</path><stroke/>")}</foreground></shape>'
        else:
            xml = f'<shape name="s" w="{W:.2f}" h="{H:.2f}" aspect="variable" strokewidth="inherit"><connections/><background>{body}</background><foreground><fillstroke/></foreground></shape>'
        enc = urllib.parse.quote(xml, safe="-_.!~*'()")
        co = zlib.compressobj(9, zlib.DEFLATED, -15)
        b64 = base64.b64encode(co.compress(enc.encode()) + co.flush()).decode()
        st = (f'shape=stencil({b64});html=1;strokeColor={stroke};strokeWidth={w};fillColor={fill or "none"};'
              f'opacity={opacity};' + (f'dashed=1;dashPattern={dash};' if dash else ''))
        self.vertex(x0, y0, W, H, st)

    def text(self, x, y, html, anchor='c', color='#000000', size=None, lines=1, rot=0, bg=False, bold=False):
        size = size or self.size
        html = html.replace('<sub>', '<sub style="font-size:13px">')
        plain = re.sub(r'<[^>]+>', '', html.replace('<br>', '\n'))
        w = max(len(l) for l in plain.split('\n')) * size * 0.5 + 8
        h = lines * size * 1.25 + 4
        ax = {'c': 0.5, 'w': 0, 'e': 1}[anchor[-1] if anchor[-1] in 'we' else 'c']
        ay = {'n': 0, 's': 1}.get(anchor[0], 0.5) if anchor not in ('c', 'w', 'e') else 0.5
        if len(anchor) == 1 and anchor in 'ns':
            ax = 0.5
        al = {0: 'left', 0.5: 'center', 1: 'right'}[ax]
        st = (f'text;html=1;whiteSpace=nowrap;fontFamily={FONT};fontSize={size};fontColor={color};align={al};verticalAlign=middle;'
              f'spacing=0;spacingLeft=0;spacingRight=0;spacingTop=0;spacingBottom=0;strokeColor=none;'
              + (f'fillColor=#FFFFFF;opacity=100;' if bg else 'fillColor=none;') + (f'rotation={rot};' if rot else '')
              + ('fontStyle=1;' if bold else ''))
        self.vertex(x - ax * w, y - ay * h, w, h, st, html)

    def save(self):
        xml = (f'<mxfile host="drawio"><diagram id="{self.name}" name="{self.name}">'
               '<mxGraphModel dx="1000" dy="800" grid="0" gridSize="10" guides="1" tooltips="1" connect="1" arrows="1" fold="1" page="1" '
               'pageScale="1" pageWidth="1600" pageHeight="1200" background="#FFFFFF" math="0" shadow="0"><root>'
               '<mxCell id="0"/><mxCell id="1" parent="0"/>' + ''.join(self.cells) + '</root></mxGraphModel></diagram></mxfile>')
        open(OUT + self.name + '.drawio', 'w').write(xml)


def bez(p0, p1, p2, p3, n=40):
    t = np.linspace(0, 1, n)[:, None]
    p0, p1, p2, p3 = map(np.array, (p0, p1, p2, p3))
    return ((1 - t) ** 3 * p0 + 3 * (1 - t) ** 2 * t * p1 + 3 * (1 - t) * t ** 2 * p2 + t ** 3 * p3).tolist()


GREEN = '#008C00'
BLUE = '#0000B3'
ORANGE = '#E67300'


# ---------------------------------------------------------------- fig_smooth
def fig_smooth():
    f = Fig('fig_smooth')
    S, ox, oy = 30.0, 86.0, 250.0
    P = lambda x, y: (ox + x * S, oy - y * S)
    rng = np.random.default_rng(7)

    def vehicle(cx, cy, op, rot=0.0):
        r = math.radians(rot)
        def tr(dx, dy):
            return P(cx + dx * math.cos(r) - dy * math.sin(r), cy + dx * math.sin(r) + dy * math.cos(r))
        body = [tr(-0.45, -0.22), tr(0.45, -0.22), tr(0.45, 0.22), tr(-0.45, 0.22)]
        head = [tr(0.30, -0.06), tr(0.45, 0), tr(0.30, 0.06)]
        f.stencil([body], fill='#D9D9D9', stroke='#4D4D4D', w=1.0, opacity=op)
        f.stencil([head], fill='#808080', stroke='none', w=0, opacity=op)
    for k, op in ((2, 25), (1, 50), (0, 100)):
        vehicle(-0.9 * k, 0, op)
    f.text(*P(-0.35, -0.35), 'Current<br>vehicle frame', 'n', lines=2)
    f.text(*P(-1.2, 0.6), 'Previous frames<br>(aligned by odometry)', 's', lines=2)
    f.line([P(-1.9, 0.45), P(-0.5, 0.45)], '#666666', 1.0, end='classic')

    M = ('#0000B3', '#C00000', '#7A1FA2')
    for xx in [0.8, 1.1, 1.4, 1.7, 2.0, 2.4, 2.8, 3.3, 3.9, 4.6, 5.4, 6.6]:
        ya, yb, yc = (0.025 * xx * xx + 0.16 * rng.uniform(-1, 1) for _ in range(3))
        cx, cy = P(xx, ya)
        f.vertex(cx - 4, cy - 4, 8, 8, f'ellipse;html=1;fillColor={M[0]};strokeColor={M[0]};strokeWidth=1;')
        cx, cy = P(xx, yb)
        f.vertex(cx - 4, cy - 4, 8, 8, f'rounded=0;html=1;fillColor=none;strokeColor={M[1]};strokeWidth=1.5;')
        cx, cy = P(xx, yc)
        f.stencil([[(cx, cy - 5), (cx + 5, cy + 4), (cx - 5, cy + 4)]], fill='none', stroke=M[2], w=1.5)
    f.text(*P(2.2, 1.7), 'Output of the path generation<br>in the time window (three frames)', 's', '#000000', lines=2)
    for k, (lab, yy) in enumerate((('Frame <i>t</i>−2', -0.5), ('Frame <i>t</i>−1', -1.0), ('Frame <i>t</i>', -1.5))):
        lx, ly = P(9.2, yy)
        if k == 0:
            f.vertex(lx - 4, ly - 4, 8, 8, f'ellipse;html=1;fillColor={M[0]};strokeColor={M[0]};strokeWidth=1;')
        elif k == 1:
            f.vertex(lx - 4, ly - 4, 8, 8, f'rounded=0;html=1;fillColor=none;strokeColor={M[1]};strokeWidth=1.5;')
        else:
            f.stencil([[(lx, ly - 5), (lx + 5, ly + 4), (lx - 5, ly + 4)]], fill='none', stroke=M[2], w=1.5)
        f.text(lx + 12, ly, lab, 'w')

    xs = np.linspace(0, 6.6, 40)
    f.line([P(x, 0.025 * x * x) for x in xs], GREEN, 2.0)
    xs = np.linspace(6.6, 14.0, 60)
    f.line([P(x, 0.025 * x * x) for x in xs], GREEN, 2.0, dash='8 5')
    f.text(*P(8.6, 1.3), 'Extrapolation of<br>the polynomial', 'nw', GREEN, lines=2)
    f.text(*P(6.4, -0.22), 'Fitted polynomial <i>y</i>(<i>x</i>)', 'ne', GREEN)
    f.text(*P(12.0, 4.0), 'Reference path', 'se', GREEN)

    f.line([P(6.6, -1.9), P(6.6, 3.0)], '#4D4D4D', 1.0)
    f.text(*P(6.6, 3.05), 'Farthest point<br>(recognition distance)', 's', lines=2)
    f.line([P(0, -1.9), P(8.2, -1.9)], '#4D4D4D', 1.0, start='classic', end='classic')
    f.text(*P(4.1, -1.95), 'Fit range', 'n')
    f.line([P(0, -2.7), P(14.0, -2.7)], '#4D4D4D', 1.0, start='classic', end='classic')
    f.text(*P(7.0, -2.75), 'Output length of the reference path', 'n')
    f.save()


# ---------------------------------------------------------------- fig_frenet
def fig_frenet():
    f = Fig('fig_frenet')
    S, ox, oy = 40.0, 20.0, 190.0
    P = lambda x, y: (ox + x * S, oy - y * S)
    B = lambda p0, p1, p2, p3, n=40: [P(*q) for q in bez(p0, p1, p2, p3, n)]
    f.line(B((-0.3, 1.3), (4, 1.5), (7, 2.9), (11.5, 2.9), 60), '#B3B3B3', 1.0)
    f.line(B((-0.3, -1.3), (4, -1.1), (7, 0.3), (11.5, 0.3), 60), '#B3B3B3', 1.0)
    f.line(B((-0.3, 0), (4, 0.2), (7, 1.6), (11.5, 1.6), 60), GREEN, 2.0)
    f.text(*P(11.5, 3.05), 'Reference path<br>(after smoothing)', 'se', GREEN, lines=2)

    F = (3.2, 0.27)
    f.line([P(*F), P(F[0] + 2.6, F[1] + 0.33)], '#000000', 1.0, end='classic')
    f.text(*P(F[0] + 2.7, F[1] + 0.35), '<i>s</i>', 'w')
    f.line([P(*F), P(F[0] - 0.17, F[1] + 1.3)], '#000000', 1.0, end='classic')
    f.text(*P(F[0] - 0.19, F[1] + 1.35), '<i>d</i>', 's')
    cx, cy = P(*F)
    f.vertex(cx - 2.5, cy - 2.5, 5, 5, 'ellipse;html=1;fillColor=#000000;strokeColor=none;')

    V = (0.8, 0.95)
    r = math.radians(3)
    def tr(dx, dy):
        return P(V[0] + dx * math.cos(r) - dy * math.sin(r), V[1] + dx * math.sin(r) + dy * math.cos(r))
    f.stencil([[tr(-0.45, -0.22), tr(0.45, -0.22), tr(0.45, 0.22), tr(-0.45, 0.22)]], fill='#D9D9D9', stroke='#4D4D4D', w=1.0)
    f.stencil([[tr(0.30, -0.06), tr(0.45, 0), tr(0.30, 0.06)]], fill='#808080', stroke='none', w=0)
    f.text(*P(V[0], V[1] + 0.3), 'Vehicle', 's')
    f.line([P(V[0], V[1] - 0.22), P(0.86, 0.06)], '#4D4D4D', 1.0, dash='3 3')
    f.text(*P(0.95, 0.4), '<i>d</i><sub>lat</sub>', 'w')

    f.line(B(V, (2.0, 0.95), (2.4, 0.22), (3.6, 0.30)), '#737373', 1.0)
    f.line(B(V, (3.6, 0.95), (4.4, 0.45), (7.0, 0.95)), '#737373', 1.0)
    f.line(B(V, (2.8, 0.95), (3.2, 0.30), (5.3, 0.50)), ORANGE, 2.0)
    f.text(*P(-0.25, -1.5), 'Candidates (quintic lateral profile);<br>the selected local path in orange', 'nw', ORANGE, lines=2)

    f.line([P(0.8, -2.55), P(5.3, -2.55)], '#4D4D4D', 1.0)
    f.line([P(0.8, -2.45), P(0.8, -2.65)], '#4D4D4D', 1.0)
    f.line([P(5.3, -2.45), P(5.3, -2.65)], '#4D4D4D', 1.0)
    f.text(*P(5.45, -2.55), 'Merge length <i>L</i><sub>m</sub>', 'w')

    O = (8.6, 1.42)
    f.stencil([[P(O[0] - 0.13, O[1] - 0.12), P(O[0] + 0.13, O[1] - 0.12), P(O[0], O[1] + 0.26)]], fill='#FF9933', stroke='#4D4D4D', w=1.0)
    f.text(*P(O[0], O[1] - 0.2), 'Obstacle', 'n')
    for a, b in (((7.6, 1.25), (8.0, 1.95)), ((7.6, 1.15), (8.0, 0.65))):
        pass
    up = B((6.6, 1.15), (7.6, 1.25), (8.0, 1.95), (8.6, 2.0)) + B((8.6, 2.0), (9.2, 2.05), (9.8, 1.7), (10.6, 1.6))
    dn = B((6.6, 1.15), (7.6, 1.15), (8.0, 0.65), (8.6, 0.65)) + B((8.6, 0.65), (9.2, 0.65), (9.8, 1.5), (10.6, 1.6))
    f.line(up, '#737373', 1.0, dash='6 3')
    f.line(dn, '#737373', 1.0, dash='6 3')
    f.text(*P(7.6, 2.1), 'Avoidance candidates', 's')
    f.vertex(508, 0, 1, 1, 'rounded=0;html=1;fillColor=none;strokeColor=none;')
    f.save()


# ---------------------------------------------------------------- decomp_concept
def hatch_segments(poly, spacing, ang=45):
    pts = np.array(poly)
    c, s_ = math.cos(math.radians(ang)), math.sin(math.radians(ang))
    # 直線: 法線 n=(-s,c) に沿った位置 q = n.p が一定
    nrm = np.array([-s_, c])
    d = np.array([c, s_])
    q = pts @ nrm
    segs = []
    for qq in np.arange(math.ceil(q.min() / spacing) * spacing, q.max(), spacing):
        ts = []
        for i in range(len(pts)):
            a, b = pts[i], pts[(i + 1) % len(pts)]
            qa, qb = q[i] - qq, q[(i + 1) % len(pts)] - qq
            if (qa < 0) != (qb < 0):
                p = a + (b - a) * (qa / (qa - qb))
                ts.append(p @ d)
        ts.sort()
        base = nrm * qq
        for k in range(0, len(ts) - 1, 2):
            segs.append([tuple(base + d * ts[k]), tuple(base + d * ts[k + 1])])
    return segs


def decomp_concept(part='a'):
    f = Fig('decomp_concept_' + part, 14)
    A = part == 'a'
    s = np.arange(0, 100.01, 0.5)
    g = lambda c, w: np.exp(-((s - c) / w) ** 2)
    vphys = 6.0 - 1.0 * g(50, 8)
    vref = np.minimum(vphys, 4.5)
    vplan = 4.5 - 1.6 * g(50, 9)
    vrec = vplan - 0.7 * g(32, 5) + 0.8 * g(70, 5)
    vmeas = vrec - 0.3 + 0.75 * g(50, 3.5)
    C = ['#9a9a94', '#7030A0', '#70AD47', '#595959', '#0b0b0b']
    DASH = {'plan': '7 4', 'rec': '3 3'}
    V = [vphys, vref, vplan, vrec, vmeas]
    K = ['phys', 'ref', 'plan', 'rec', 'meas']
    x0, w = 70.0, 366.0
    XS = lambda sv: x0 + np.asarray(sv) * w / 100
    t0, th = 38.0, 170.0
    TY = lambda v: t0 + (6.5 - np.asarray(v)) * th / 4.0
    b0, bh = 38.0, 205.0
    BY = lambda y: b0 + bh - np.asarray(y) * bh / 0.46
    blend = lambda col, a: '#%02x%02x%02x' % tuple(round(255 + (int(col[i:i + 2], 16) - 255) * a) for i in (1, 3, 5))
    f.vertex(0, 0, 440, 1, 'rounded=0;html=1;fillColor=none;strokeColor=none;')
    box = 'rounded=0;html=1;fillColor=none;strokeColor=#000000;strokeWidth=1;'

    # 枠・軸
    if A:
        f.vertex(x0, t0, w, th, box)
        for v in np.arange(2.5, 6.6, 0.5):
            y = float(TY(v))
            f.line([(x0 - 6, y), (x0, y)], '#000000', 1.0)
            f.text(x0 - 10, y, f'{v:.1f}', 'e')
        f.text(10, t0 + th / 2, 'Speed <i>v</i> [m/s]', 'c', rot=270)
        f.text(x0 + w / 2, t0 + th + 10, 'Traveled distance <i>s</i>', 'n')
    else:
        f.vertex(x0, b0, w, bh, box)
        for v in np.arange(0, 0.41, 0.1):
            y = float(BY(v))
            f.line([(x0 - 6, y), (x0, y)], '#000000', 1.0)
            f.text(x0 - 10, y, f'{v:.1f}', 'e')
        f.text(10, b0 + bh / 2, 'Time per distance 1/<i>v</i> [s/m]', 'c', rot=270)
        f.text(x0 + w / 2, b0 + bh + 10, 'Traveled distance <i>s</i>', 'n')

    # 凡例
    names = ['<i>v</i><sub>phys</sub>', '<i>v</i><sub>ref</sub>', '<i>v</i><sub>plan</sub>', '<i>v</i><sub>rec</sub>', '<i>v</i><sub>meas</sub>']
    lx = x0 + 6
    for k, (c, n) in enumerate(zip(C, names)):
        xx = lx + k * 70
        f.line([(xx, 14), (xx + 22, 14)], c, 2.5, dash=DASH.get(K[k]))
        f.text(xx + 26, 14, n, 'w')

    if A:
        for v, c, kk in zip(V, C, K):
            f.line([(float(XS(a)), float(TY(b))) for a, b in zip(s, v)], c, 2.5, dash=DASH.get(kk))
        return f.save()

    # 下段: 塗り
    inv = [1 / v for v in V]
    poly0 = [(float(XS(a)), float(BY(b))) for a, b in zip(s, inv[0])] + [(float(XS(100)), float(BY(0))), (float(XS(0)), float(BY(0)))]
    f.stencil([poly0], fill='#d9d9d4', stroke='none', w=0)
    for i in range(4):
        lo, hi = inv[i], inv[i + 1]
        col = C[i + 1]
        for sign in (1, -1):
            ok = (hi >= lo) if sign == 1 else (hi < lo)
            j = 0
            while j < len(s):
                if not ok[j]:
                    j += 1
                    continue
                k = j
                while k + 1 < len(s) and ok[k + 1]:
                    k += 1
                a, b = max(j - 1, 0), min(k + 1, len(s) - 1)
                idx = range(a, b + 1)
                poly = [(float(XS(s[m])), float(BY(lo[m]))) for m in idx] + [(float(XS(s[m])), float(BY(hi[m]))) for m in reversed(idx)]
                if sign == 1:
                    f.stencil([poly], fill=blend(col, 0.45), stroke='none', w=0)
                elif k - j >= 2:
                    segs = hatch_segments(poly, 6.0)
                    if segs:
                        f.stencil(segs, stroke=col, w=1.0, hatch=True)
                j = k + 1
    for v, c, kk in zip(inv, C, K):
        f.line([(float(XS(a)), float(BY(b))) for a, b in zip(s, v)], c, 2.0, dash=DASH.get(kk))

    # 注記
    T = lambda sub: f'Δ<i>T</i><sub>{sub}</sub>'
    f.text(float(XS(50)), float(BY(0.08)), '<i>T</i><sub>phys</sub>', 'c', size=18)
    f.text(float(XS(12)), float(BY(0.195)), T('cap'), 'c', C[1])
    f.text(float(XS(50)), float(BY(0.26)), T('plan'), 'c', C[2])

    def ann(txt, col, cs, cy, ts, ty, tx_end=None):
        cx, cyy = float(XS(cs)), float(BY(cy))
        f.text(cx, cyy, txt, 'c', col)
        tx, ty_ = float(XS(ts)), float(BY(ty))
        dx, dy = tx - cx, ty_ - cyy
        sy = cyy + 16 if dy > 0 else cyy - 16
        sx = cx + dx * (sy - cyy) / dy if abs(dy) > 1e-6 else cx
        f.line([(sx, sy), (tx, ty_)], col, 1.0, end='classic', size=5)

    ann(T('path') + ' &gt; 0', C[3], 20, 0.40, 32, 0.255)
    ann(T('path') + ' &lt; 0', C[3], 80, 0.40, 70, 0.21)
    ann(T('track') + ' &lt; 0', '#000000', 61, 0.43, 50, 0.33)
    ann(T('track') + ' &gt; 0', '#000000', 84, 0.31, 91, 0.24)
    f.save()


if __name__ == '__main__':
    import sys
    for n in (sys.argv[1:] or ['fig_smooth', 'fig_frenet', 'decomp_concept_a', 'decomp_concept_b']):
        if n.startswith('decomp_concept_'):
            decomp_concept(n[-1])
        else:
            globals()[n]()
