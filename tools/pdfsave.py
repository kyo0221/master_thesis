"""images/ 直下へ PNG を保存するとき、同名の PDF（ベクタ）も同じ引数で併せて保存する。import するだけで有効。"""
import os
import matplotlib
from matplotlib.figure import Figure
from matplotlib.collections import PathCollection

matplotlib.rcParams['pdf.fonttype'] = 42
matplotlib.rcParams['ps.fonttype'] = 42
IMAGES = '/home/kyo/master_thesis/images'
_orig = Figure.savefig


def _rasterize_heavy(fig):
    for ax in fig.axes:
        for c in ax.collections:
            if isinstance(c, PathCollection) and len(c.get_offsets()) > 500:
                c.set_rasterized(True)
        for ln in ax.lines:
            if len(ln.get_xdata()) > 20000:
                ln.set_rasterized(True)


def _savefig(self, fname, *a, **kw):
    r = _orig(self, fname, *a, **kw)
    if isinstance(fname, (str, os.PathLike)):
        p = os.path.abspath(os.fspath(fname))
        if p.endswith('.png') and os.path.dirname(p) == IMAGES:
            _rasterize_heavy(self)
            kw2 = {k: v for k, v in kw.items() if k not in ('dpi', 'format')}
            _orig(self, p[:-4] + '.pdf', *a, dpi=200, **kw2)
    return r


if Figure.savefig is not _savefig:
    Figure.savefig = _savefig
