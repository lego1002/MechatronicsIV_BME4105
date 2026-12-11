#!/usr/bin/env python3
"""從 docs/report/traces/ 的自走紀錄畫報告用的圖，輸出到 docs/report/fig/。

用法（Pi 上沒裝 matplotlib，在容器裡跑；字型要有中文，例如 Noto Sans CJK）：
    python3 docs/report/plot_traces.py [--font 字型檔.ttc]

trace 檔名是容器時間（UTC），台灣時間 = 檔名 + 8 小時。
"""
import argparse
import csv
import datetime as dt
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import font_manager

HERE = os.path.dirname(os.path.abspath(__file__))
TRACES = os.path.join(HERE, 'traces')
FIG = os.path.join(HERE, 'fig')

# 配色：資料視覺化參考色盤（淺色），分類色固定順序
C = ['#257de0', '#f47230', '#00b894', '#f2a600']
TEXT, TEXT2, GRID, BAND = '#191919', '#666666', '#e6e6e6', '#eeeeee'
WALL_SET, BAND_LO, BAND_HI = 15.0, 12.0, 18.0


def load(name):
    rows = []
    with open(os.path.join(TRACES, name)) as f:
        for r in csv.DictReader(f):
            rows.append({k: (float(v) if v not in ('', None) and k != 'src' else v) for k, v in r.items()})
    return rows


def local_time(name):
    t = dt.datetime.strptime(name[len('mission_trace_'):-4], '%Y%m%d-%H%M%S')
    return t + dt.timedelta(hours=8)


def step_series(rows, step, key):
    pts = [(r['t'], r[key]) for r in rows if int(r['step']) == step and isinstance(r[key], float)]
    if not pts:
        return [], []
    t0 = pts[0][0]
    return [p[0] - t0 for p in pts], [p[1] for p in pts]


def wall_dist(rows, step):
    x, y = step_series(rows, step, 'wall_d')
    return (x, y) if x else step_series(rows, step, 'side')


def style(ax):
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    for s in ('left', 'bottom'):
        ax.spines[s].set_color(GRID)
    ax.tick_params(colors=TEXT2, labelsize=9)
    ax.grid(axis='y', color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    ax.xaxis.label.set_color(TEXT2)
    ax.yaxis.label.set_color(TEXT2)
    ax.title.set_color(TEXT)


def band(ax):
    ax.axhspan(BAND_LO, BAND_HI, color=BAND, zorder=0)
    ax.axhline(WALL_SET, color=TEXT2, linewidth=0.8, linestyle='--', zorder=1)


def save(fig, name):
    fig.savefig(os.path.join(FIG, name), dpi=200, bbox_inches='tight', facecolor='white')
    plt.close(fig)
    print('寫入', os.path.join('docs/report/fig', name))


def fig_wall_before_after():
    """12-06 00:13（三段式想要角度）vs 00:21（連續 1.5°/cm）：南、東、北牆的離牆距離和車頭角度。"""
    runs = [('mission_trace_20261205-161351.csv', '改之前：想要角度 −8° / 0 / +8° 三段（12-06 00:13）'),
            ('mission_trace_20261205-162154.csv', '改之後：想要角度 = 1.5° × 離牆誤差（12-06 00:21）')]
    walls = [(6, '第 6 步 南牆'), (8, '第 8 步 東牆'), (10, '第 10 步 北牆')]
    fig, axes = plt.subplots(2, 2, figsize=(11, 6.2), sharey='row', sharex=True)
    for col, (name, title) in enumerate(runs):
        rows = load(name)
        ax, ax2 = axes[0][col], axes[1][col]
        band(ax)
        ax2.axhline(0, color=TEXT2, linewidth=0.8, linestyle='--')
        for i, (step, label) in enumerate(walls):
            x, y = wall_dist(rows, step)
            inb = sum(BAND_LO <= v <= BAND_HI for v in y) / len(y) * 100 if y else 0
            ax.plot(x, y, color=C[i], linewidth=1.5, label=f'{label}（12–18 cm {inb:.0f}%）')
            x2, y2 = step_series(rows, step, 'rel')
            ax2.plot(x2, y2, color=C[i], linewidth=1.5)
        ax.set_title(title, fontsize=10.5, loc='left')
        ax.legend(fontsize=8.5, frameon=False, loc='lower left', labelcolor=TEXT)
        ax.set_ylim(0, 25)
        ax2.set_ylim(-20, 20)
        ax2.set_xlabel('這一步開始後（秒）')
        for a in (ax, ax2):
            style(a)
    axes[0][0].set_ylabel('離牆距離（cm）')
    axes[1][0].set_ylabel('車頭相對牆 (°, 負 = 朝牆)')
    fig.suptitle('沿牆控制：想要的角度從三段式改成連續後，不再蛇行（灰帶 = 離牆 12–18 cm，虛線 = 目標 15 cm）', fontsize=12.5, x=0.01, ha='left', color=TEXT)
    fig.tight_layout()
    save(fig, '1_沿牆控制改前改後.png')


def fig_front_fake():
    """12-10 20:19：第 1、2 步前方超音波讀數，遠距離時大量假的近讀數。"""
    name = 'mission_trace_20261210-121942.csv'
    rows = load(name)
    fig, ax = plt.subplots(figsize=(10, 4.2))
    t1 = next(r['t'] for r in rows if int(r['step']) == 2)
    ax.axvspan(t1, rows[-1]['t'], color=BAND, zorder=0)
    pts = [(r['t'], r['front']) for r in rows if isinstance(r['front'], float)]
    # 只畫讀數有變的那幾筆（trace 每 50 ms 一行，超音波約 90 ms 才更新一次）
    xs, ys, last = [], [], None
    for t, v in pts:
        if v != last:
            xs.append(t); ys.append(v); last = v
    ax.scatter(xs, ys, s=12, color=C[0], edgecolors='white', linewidths=0.5, zorder=3)
    ax.axhline(135, color=TEXT2, linewidth=0.8, linestyle='--')
    ax.text(0.2, 138, '第 1 步：連 3 筆 < 135 cm 就停', fontsize=8.5, color=TEXT2, va='bottom',
            bbox=dict(facecolor='white', edgecolor='none', pad=1))
    ax.axhline(242, color=TEXT2, linewidth=0.8, linestyle='--')
    ax.text(t1 + 0.2, 245, '第 2 步：連 2 筆 > 242 cm 才算退到（一直沒成立 → 退了 10 s）', fontsize=8.5, color=TEXT2, va='bottom')
    ax.text(t1 / 2, 330, '第 1 步 往前', fontsize=9, color=TEXT, ha='center')
    ax.text((t1 + rows[-1]['t']) / 2, 330, '第 2 步 倒退（灰底）', fontsize=9, color=TEXT, ha='center')
    ax.set_ylim(0, 350)
    ax.set_xlabel('自走開始後（秒）')
    ax.set_ylabel('前方超音波讀數（cm）')
    ax.set_title('前方超音波：牆在 1.2–2.5 m 外時讀數亂跳，常常出現 60–100 cm 的假近讀數（12-10 20:19）',
                 fontsize=11.5, loc='left')
    style(ax)
    fig.tight_layout()
    save(fig, '2_前方超音波假讀數.png')


def fig_wall_ref_drift():
    """12-11 14:43：牆的方向沒被修正，每面牆都越走越遠；第 6 步 IMU 角度和兩顆算的角度對不上。"""
    name = 'mission_trace_20261211-064319.csv'
    rows = load(name)
    walls = [(4, '第 4 步 西牆'), (6, '第 6 步 南牆'), (8, '第 8 步 東牆'), (10, '第 10 步 北牆')]
    fig, (ax, ax2) = plt.subplots(1, 2, figsize=(11, 4.4), gridspec_kw={'width_ratios': [1.25, 1]})
    band(ax)
    for i, (step, label) in enumerate(walls):
        x, y = wall_dist(rows, step)
        ax.plot(x, y, color=C[i], linewidth=1.5, label=label)
    ax.set_ylim(0, 100)
    ax.set_xlabel('這一步開始後（秒）')
    ax.set_ylabel('離牆距離（cm）')
    ax.set_title('每面牆都越走越遠（灰帶 = 12–18 cm）', fontsize=10.5, loc='left')
    ax.legend(fontsize=8.5, frameon=False, loc='upper right', labelcolor=TEXT)
    style(ax)
    ax2.axhline(0, color=TEXT2, linewidth=0.8, linestyle='--')
    x, y = step_series(rows, 6, 'rel')
    ax2.plot(x, y, color=C[0], linewidth=1.5, label='IMU 航向 − 牆的方向')
    x, y = step_series(rows, 6, 'pair')
    ax2.plot(x, y, color=C[1], linewidth=1.5, label='右前、右後兩顆算的角度')
    ax2.set_ylim(-30, 30)
    ax2.set_xlabel('第 6 步開始後（秒）')
    ax2.set_ylabel('車頭相對牆 (°, 負 = 朝牆)')
    ax2.set_title('第 6 步：兩種角度方向相反', fontsize=10.5, loc='left')
    ax2.legend(fontsize=8.5, frameon=False, loc='upper left', labelcolor=TEXT)
    style(ax2)
    fig.suptitle('還沒解決：牆的方向一開始偏了 15–20°，右邊兩顆超音波沒有把它修回來（12-11 14:43）',
                 fontsize=12, x=0.01, ha='left', color=TEXT)
    fig.tight_layout()
    save(fig, '3_牆的方向沒修正.png')


def fig_in_band_history():
    """每次跑到沿牆（第 6、8、10 步）的紀錄：離牆在 12–18 cm 的比例。"""
    data = []
    for name in sorted(os.listdir(TRACES)):
        rows = load(name)
        vals = []
        for step in (6, 8, 10):
            vals += wall_dist(rows, step)[1]
        if len(vals) >= 200:   # 至少 10 s 的沿牆（50 ms 一筆），太短的（中途手動停）不算
            data.append((local_time(name), sum(BAND_LO <= v <= BAND_HI for v in vals) / len(vals) * 100, len(vals)))
    fig, ax = plt.subplots(figsize=(11, 4))
    xs = list(range(len(data)))
    ax.bar(xs, [d[1] for d in data], width=0.6, color=C[0])
    ax.set_xticks(xs, [d[0].strftime('%m-%d\n%H:%M') for d in data], fontsize=8)
    for x, d in zip(xs, data):
        ax.text(x, d[1] + 1.5, f'{d[1]:.0f}', ha='center', fontsize=8, color=TEXT)
    ax.set_ylim(0, 110)
    ax.set_ylabel('離牆 12–18 cm 的時間比例（%）')
    ax.set_xlabel('沿南／東／北牆（第 6、8、10 步）合計 ≥ 10 s 的每一次自走（台灣時間）')
    ax.set_title('沿牆品質：12-06 改連續角度後大多 86–100%（20:25 那次是 IMU 振動）；12-10 起降到 0–64%', fontsize=11.5, loc='left')
    style(ax)
    fig.tight_layout()
    save(fig, '4_沿牆品質歷次比較.png')
    return data


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--font', help='中文字型檔（.ttc／.otf）')
    a = ap.parse_args()
    if a.font:
        font_manager.fontManager.addfont(a.font)
        plt.rcParams['font.family'] = font_manager.FontProperties(fname=a.font).get_name()
    plt.rcParams['axes.unicode_minus'] = False
    os.makedirs(FIG, exist_ok=True)
    fig_wall_before_after()
    fig_front_fake()
    fig_wall_ref_drift()
    for d in fig_in_band_history():
        print(d[0].strftime('%m-%d %H:%M'), f'{d[1]:.0f}%', d[2], '筆')


if __name__ == '__main__':
    main()
