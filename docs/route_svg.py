#!/usr/bin/env python3
"""產生 docs/route.svg：期末自走路線圖（座標 cm，x 往東、y 往北）。

改了吸口、沿牆距離或路線之後重畫：python3 docs/route_svg.py docs/route.svg
"""
import sys

S = 2.0          # px / cm
M = 70           # 場地外圍留白 px
W = 300          # 場地 cm
LEG_X = M + W * S + 40   # 圖例起點
SVG_W = LEG_X + 330
SVG_H = M + W * S + 50
NOZ = 3.5        # 吸口寬 cm
RS = 15.5        # 吸口中線離牆 cm（右側讀數 8 + 7.5）
FC = 12.5        # 轉角停下時吸口離前牆 cm（前方 7.5 + 5）
E4 = 235         # 第 4 步停下時吸口 y（300 − 前方 60 − 5）
JX = 240         # 第 5–6 步往內繞的吸口 x


def X(x):
    return M + x * S


def Y(y):
    return M + (W - y) * S


def pts(seq):
    return ' '.join(f'{X(x):.1f},{Y(y):.1f}' for x, y in seq)


out = []
a = out.append
a(f'<svg xmlns="http://www.w3.org/2000/svg" width="{SVG_W:.0f}" height="{SVG_H:.0f}" '
  f'viewBox="0 0 {SVG_W:.0f} {SVG_H:.0f}" font-family="Noto Sans TC, Noto Sans CJK TC, '
  f'Microsoft JhengHei, PingFang TC, sans-serif">')
a('''<defs>
  <marker id="arr" viewBox="0 0 10 10" refX="5" refY="5" markerWidth="5" markerHeight="5" orient="auto-start-reverse">
    <path d="M0,0 L10,5 L0,10 z" fill="#1f4e9c"/></marker>
</defs>''')
a('<rect width="100%" height="100%" fill="#fff"/>')
a(f'<text x="{M}" y="32" font-size="20" font-weight="bold" fill="#222">期末自走路線（2026-12-03 版）</text>')
a(f'<text x="{M}" y="54" font-size="13" fill="#555">只用前左右三顆超音波、不用 IMU、風扇全程開。'
  f'吸口 3.5 cm、沿牆 8 cm、轉角停前方 7.5 cm。1 格 = 30 cm</text>')

# 格線
for i in range(0, W + 1, 30):
    a(f'<line x1="{X(i)}" y1="{Y(0)}" x2="{X(i)}" y2="{Y(W)}" stroke="#eee"/>')
    a(f'<line x1="{X(0)}" y1="{Y(i)}" x2="{X(W)}" y2="{Y(i)}" stroke="#eee"/>')
for i in range(0, W + 1, 60):
    a(f'<text x="{X(i)}" y="{Y(0) + 16}" font-size="11" fill="#999" text-anchor="middle">{i}</text>')
    a(f'<text x="{X(0) - 26}" y="{Y(i) + 4}" font-size="11" fill="#999" text-anchor="end">{i}</text>')

# 牆（西牆入口留缺口，寬度未知，畫 30 cm 示意）
gap = (135, 165)
wall = 'stroke="#333" stroke-width="5" stroke-linecap="square"'
a(f'<polyline points="{pts([(0, gap[1]), (0, W), (W, W), (W, 0), (0, 0), (0, gap[0])])}" fill="none" {wall}/>')
a(f'<text x="{X(0) - 8}" y="{Y(150) + 4}" font-size="12" fill="#333" text-anchor="end">入口／出口</text>')
a(f'<text x="{X(0) - 8}" y="{Y(150) + 18}" font-size="10" fill="#999" text-anchor="end">(0,150)</text>')


# 紙片區
def zone(x0, y0, fill, stroke, label, tx, ty, anchor='middle'):
    a(f'<rect x="{X(x0)}" y="{Y(y0 + 15)}" width="{15 * S}" height="{15 * S}" fill="{fill}" '
      f'stroke="{stroke}" stroke-width="1.5"/>')
    a(f'<text x="{tx}" y="{ty}" font-size="12" font-weight="bold" fill="{stroke}" text-anchor="{anchor}">{label}</text>')


green, red = '#2b7a3d', '#c0392b'
zone(15, 15, '#e3f4e6', green, 'BL +0.4', X(37), Y(40), 'start')
zone(270, 15, '#e3f4e6', green, 'BR +0.4', X(263), Y(40), 'end')
zone(15, 270, '#e3f4e6', green, 'TL +0.4', X(37), Y(262), 'start')
zone(270, 270, '#fbe3e0', red, 'TR −0.5', X(277.5), Y(258), 'middle')
a(f'<text x="{X(277.5)}" y="{Y(258) + 15}" font-size="11" fill="{red}" text-anchor="middle">不進去</text>')
zone(142.5, 142.5, '#c9ebcf', green, '中間（必吸）', X(150), Y(166))

# 吸口實際掃過的帶狀範圍（3.5 cm 寬）
path_main = [(0, 150), (RS, 150), (RS, RS), (W - RS, RS), (W - RS, E4), (JX, E4), (JX, W - RS),
             (RS, W - RS), (RS, 150), (162, 150)]
band = f'fill="none" stroke-linejoin="round" stroke-width="{NOZ * S}" stroke-opacity="0.35"'
a(f'<polyline points="{pts(path_main)}" stroke="#3a78d8" {band}/>')
a(f'<polyline points="{pts([(162, 146.5), (0, 146.5)])}" stroke="#3a78d8" {band}/>')

# 路線中心線＋箭頭；(步驟, 線段, 編號圓圈的位置 cm)
legs = [
    (1, [(0, 150), (RS, 150)], (6, 157)),
    (2, [(RS, 150), (RS, FC + 3)], (26, 85)),
    (3, [(RS, RS), (W - FC - 3, RS)], (150, 6)),
    (4, [(W - RS, RS), (W - RS, E4)], (274, 130)),
    (5, [(W - RS, E4), (JX, E4)], (262, 228)),
    (6, [(JX, E4), (JX, W - RS)], (230, 260)),
    (7, [(JX, W - RS), (FC + 3, W - RS)], (130, 293)),
    (8, [(RS, W - RS), (RS, 152)], (26, 215)),
    (9, [(RS, 150), (162, 150)], (80, 158)),
    (10, [(162, 146.5), (2, 146.5)], (80, 138)),
]
for n, seg, (cx, cy) in legs:
    mid = [((seg[0][0] + seg[-1][0]) / 2, (seg[0][1] + seg[-1][1]) / 2)]
    a(f'<polyline points="{pts([seg[0]] + mid)}" fill="none" stroke="#1f4e9c" stroke-width="2" marker-end="url(#arr)"/>')
    a(f'<polyline points="{pts(mid + [seg[-1]])}" fill="none" stroke="#1f4e9c" stroke-width="2"/>')
    a(f'<circle cx="{X(cx)}" cy="{Y(cy)}" r="10" fill="#1f4e9c"/>'
      f'<text x="{X(cx)}" y="{Y(cy) + 4}" font-size="11" font-weight="bold" fill="#fff" text-anchor="middle">{n}</text>')
# 掉頭符號
a(f'<path d="M{X(162)},{Y(150)} a{NOZ * S / 2 + 2},{NOZ * S / 2 + 2} 0 0 1 0,{NOZ * S + 4}" '
  f'fill="none" stroke="#1f4e9c" stroke-width="2"/>')
a(f'<text x="{X(166)}" y="{Y(150) + 8}" font-size="11" fill="#1f4e9c">掉頭</text>')

# 轉角停車點：相機找紅色圓（TR 角落不進去，第 4 步停下時往前看）
for (x, y) in [(RS, RS), (W - RS, RS), (W - RS, E4), (RS, W - RS)]:
    a(f'<circle cx="{X(x)}" cy="{Y(y)}" r="6" fill="#f5b700" stroke="#7a5b00" stroke-width="1.2"/>')

# 圖例
ly = M
a(f'<text x="{LEG_X}" y="{ly}" font-size="14" font-weight="bold" fill="#222">圖例</text>')


def leg_line(y, txt, **kw):
    attrs = ' '.join(f'{k.replace("_", "-")}="{v}"' for k, v in kw.items())
    a(f'<line x1="{LEG_X}" y1="{y}" x2="{LEG_X + 34}" y2="{y}" {attrs}/>')
    a(f'<text x="{LEG_X + 44}" y="{y + 4}" font-size="12" fill="#333">{txt}</text>')


leg_line(ly + 24, '路線（吸口中線）與方向', stroke='#1f4e9c', stroke_width=2, marker_end='url(#arr)')
leg_line(ly + 48, '吸口掃過的範圍（3.5 cm 寬）', stroke='#3a78d8', stroke_width=NOZ * S, stroke_opacity=0.35)
a(f'<circle cx="{LEG_X + 17}" cy="{ly + 72}" r="6" fill="#f5b700" stroke="#7a5b00" stroke-width="1.2"/>'
  f'<text x="{LEG_X + 44}" y="{ly + 76}" font-size="12" fill="#333">停車點：相機找紅色圓</text>')

steps = [
    '0  入口朝東，開風扇（全程開）',
    '1  朝東：左右置中，到可以右轉的位置',
    '2  右轉朝南，沿西牆 → 前方 7.5',
    '3  左轉朝東，沿南牆 → 前方 7.5',
    '4  左轉朝北，沿東牆 → 前方 60（不進 TR）',
    '5  左轉朝西，貼北牆 → 吸口 x ≈ 240',
    '6  右轉朝北 → 前方 7.5',
    '7  左轉朝西，沿北牆 → 前方 7.5',
    '8  左轉朝南，沿西牆 → 對齊 y = 150',
    '9  左轉朝東，左右置中 → 前方 133',
    '10 掉頭朝西，左右置中 → 出口',
]
sy = ly + 116
a(f'<text x="{LEG_X}" y="{sy}" font-size="14" font-weight="bold" fill="#222">步驟</text>')
for i, t in enumerate(steps):
    a(f'<text x="{LEG_X}" y="{sy + 22 + i * 20}" font-size="12" fill="#333">{t}</text>')

ny = sy + 22 + len(steps) * 20 + 18
notes = [
    '「沿牆」= 右側超音波維持 8 cm',
    '轉彎：慢慢轉，找參考超音波的最小值（垂直於牆）',
    '總長約 14 m、轉 9 次',
    '每個正分角落有兩條互相垂直的吸口軌跡',
    '轉角形狀是示意：實際停在吸口離前牆 12.5 cm',
    '入口缺口寬度未知，畫 30 cm 示意',
]
a(f'<text x="{LEG_X}" y="{ny}" font-size="14" font-weight="bold" fill="#222">備註</text>')
for i, t in enumerate(notes):
    a(f'<text x="{LEG_X}" y="{ny + 22 + i * 20}" font-size="12" fill="#555">· {t}</text>')

a('</svg>')
open(sys.argv[1], 'w', encoding='utf-8').write('\n'.join(out) + '\n')
