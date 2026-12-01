"""天候変換画像の例 (ml_weather_example.png)。元画像 1 枚と、同一画像を画像生成モデルで 4 種の天候へ変換した画像。"""
import os
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.image as mpimg
import sys; sys.path.insert(0, '/home/kyo/master_thesis/tools'); import figstyle

B = os.path.expanduser('~/aiformula_dataset/real/アノテーション済み_1021/')
OUT = os.path.expanduser('~/master_thesis/images/ml_weather_example.png')
STEM = 'run_20261027_152143_000244'
plt.rcParams.update({'text.color': '#0b0b0b'})
figstyle.apply()
W = [('morning_sunny', 'Morning, sunny'), ('noon_rain', 'Noon, rainy'), ('evening_cloudy', 'Evening, cloudy'), ('night_fog', 'Night, foggy')]
items = [('(a) Original', B + f'base_261027_annotation/images/val/{STEM}.png')]
for k, (key, name) in zip('bcde', W):
    items.append((f'({k}) {name}', B + f'base_261027_annotation_cosmos_gen/images/val/{STEM}__aug_{key}.png'))
for k, (t, p) in zip('abcde', items):
    im = mpimg.imread(p)[12:372]
    fig = plt.figure(figsize=(figstyle.width(0.32), figstyle.width(0.32) * im.shape[0] / im.shape[1]))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.imshow(im); ax.axis('off')
    fig.savefig(OUT.replace('example', f'example_{k}'), dpi=200, facecolor='white')
    plt.close(fig)
