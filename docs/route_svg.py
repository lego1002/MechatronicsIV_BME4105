#!/usr/bin/env python3
"""產生 docs/route.svg：期末自走路線圖（14 步，2026-12-11 版）。座標 cm，x 往東、y 往北。

畫的是「車子右前角」（前方超音波的位置）的軌跡：沿牆時右側讀數 15 cm、前方 20 cm 停車，
所以軌跡離右牆 15 cm、停在離前牆 20 cm。吸嘴現在的大小和位置沒有量，所以不畫吸口範圍。
轉角（wedge）的形狀照 mission.yaml 的數字算，原地轉彎時右前角的位移忽略不計（示意）。

改了路線或參數之後重畫：python3 docs/route_svg.py docs/route.svg
"""
import math
import sys
from xml.sax.saxutils import escape

# ---- 參數（跟 ros2_ws/src/vacuum_mission/config/mission.yaml 一致）----
WALL = 15.0          # wall_dist：沿牆右側讀數
FRONT_STOP = 20.0    # front_stop：沿牆前方停車
GO_STOP = 135.0      # go_stop_front：第 1 步前方 < 這個停
BACK_TO = 255.0      # back_stop_front：第 2 步倒退到前方 ≈ 這個（另有 4.6 s 時間上限）
C_BACK, C_FWD, C_DIAG_FWD, C_RIGHT = 30.0, 23.0, 20.0, 45.0   # wedge：倒退到、前進到、斜向前進到、右轉角度

S = 2.0              # px / cm
M = 90               # 場地外圍留白 px
W = 300              # 場地 cm
LEG_X = M + W * S + 50
SVG_W = LEG_X + 400
SVG_H = M + W * S + 60
BLUE, DARK, ORANGE = '#1f4e9c', '#222', '#d9661f'


def X(x):
    return M + x * S


def Y(y):
    return M + (W - y) * S


def pts(seq, fx=X, fy=Y):
    return ' '.join(f'{fx(x):.1f},{fy(y):.1f}' for x, y in seq)


def wedge_local():
    """wedge 轉角在「離前牆 u、離右牆 v」座標的軌跡（右前角），回傳 [(u, v, 說明)]。"""
    p = [(FRONT_STOP, WALL, 'a 前方 20 停車')]
    p.append((C_BACK, WALL, 'b 倒退到 30'))
    p.append((C_FWD, WALL, 'c 前進到 23'))
    # 右轉 45° 後斜著對牆角，前方讀數 ≈ 到較近那面牆的斜距
    u, v = C_FWD, WALL
    s = math.radians(C_RIGHT)
    du, dv = math.cos(s), math.sin(s)            # 往前 = u、v 都變小

    def diag(u, v):
        return min(u / du, v / dv)
    t = C_BACK - diag(u, v)                       # 倒退到斜距 30
    u, v = u + du * t, v + dv * t
    p.append((u, v, f'd 右轉 {C_RIGHT:.0f}°、倒退到 30'))
    t = diag(u, v) - C_DIAG_FWD                   # 前進到斜距 20
    u, v = u - du * t, v - dv * t
    p.append((u, v, f'e 前進到 20，左轉 {C_RIGHT + 90:.0f}°'))
    return p


def to_world(corner, d, r, u, v):
    """corner = 兩面牆的交點；d = 車頭方向（朝前牆）；r = 右手方向（朝右牆）。"""
    return (corner[0] - d[0] * u - r[0] * v, corner[1] - d[1] * u - r[1] * v)


out = []
a = out.append
a(f'<svg xmlns="http://www.w3.org/2000/svg" width="{SVG_W:.0f}" height="{SVG_H:.0f}" '
  f'viewBox="0 0 {SVG_W:.0f} {SVG_H:.0f}" font-family="Noto Sans TC, Noto Sans CJK TC, '
  f'Noto Sans CJK JP, Microsoft JhengHei, PingFang TC, sans-serif">')
a(f'''<defs>
  <marker id="arr" viewBox="0 0 10 10" refX="5" refY="5" markerWidth="5" markerHeight="5" orient="auto-start-reverse">
    <path d="M0,0 L10,5 L0,10 z" fill="{BLUE}"/></marker>
  <marker id="arro" viewBox="0 0 10 10" refX="5" refY="5" markerWidth="5" markerHeight="5" orient="auto-start-reverse">
    <path d="M0,0 L10,5 L0,10 z" fill="{ORANGE}"/></marker>
</defs>''')
a('<rect width="100%" height="100%" fill="#fff"/>')
a(f'<text x="{M}" y="32" font-size="20" font-weight="bold" fill="{DARK}">期末自走路線（2026-12-11 版，14 步）</text>')
a(f'<text x="{M}" y="54" font-size="13" fill="#555">牆在右手邊、逆時針。線 = 車子右前角（前方超音波）的軌跡：'
  f'離右牆 15 cm、前方 20 cm 停。1 格 = 30 cm</text>')

# 格線、刻度
for i in range(0, W + 1, 30):
    a(f'<line x1="{X(i)}" y1="{Y(0)}" x2="{X(i)}" y2="{Y(W)}" stroke="#eee"/>')
    a(f'<line x1="{X(0)}" y1="{Y(i)}" x2="{X(W)}" y2="{Y(i)}" stroke="#eee"/>')
for i in range(0, W + 1, 60):
    a(f'<text x="{X(i)}" y="{Y(0) + 18}" font-size="11" fill="#999" text-anchor="middle">{i}</text>')
    a(f'<text x="{X(0) - 30}" y="{Y(i) + 4}" font-size="11" fill="#999" text-anchor="end">{i}</text>')

# 牆（西牆入口缺口寬度未知，畫 30 cm 示意）
gap = (135, 165)
wall = 'stroke="#333" stroke-width="5" stroke-linecap="square"'
a(f'<polyline points="{pts([(0, gap[1]), (0, W), (W, W), (W, 0), (0, 0), (0, gap[0])])}" fill="none" {wall}/>')
a(f'<text x="{X(0) - 10}" y="{Y(150) + 14}" font-size="12" fill="#333" text-anchor="end">入口／出口</text>')
a(f'<text x="{X(0) - 10}" y="{Y(150) + 28}" font-size="10" fill="#999" text-anchor="end">(0,150)</text>')


def zone(x0, y0, fill, stroke, label, tx, ty, anchor='middle'):
    a(f'<rect x="{X(x0)}" y="{Y(y0 + 15)}" width="{15 * S}" height="{15 * S}" fill="{fill}" '
      f'stroke="{stroke}" stroke-width="1.5"/>')
    a(f'<text x="{tx}" y="{ty}" font-size="12" font-weight="bold" fill="{stroke}" text-anchor="{anchor}">{label}</text>')


green, red = '#2b7a3d', '#c0392b'
zone(15, 15, '#e3f4e6', green, 'BL +0.4', X(37), Y(40), 'start')
zone(270, 15, '#e3f4e6', green, 'BR +0.4', X(263), Y(40), 'end')
zone(15, 270, '#e3f4e6', green, 'TL +0.4', X(37), Y(262), 'start')
zone(270, 270, '#fbe3e0', red, 'TR −0.5', X(263), Y(262), 'end')
zone(142.5, 142.5, '#c9ebcf', green, '中間（必吸）', X(150), Y(166))

# ---- 路線 ----
x1 = W - GO_STOP                 # 第 1 步停車：前方 135
x2 = W - BACK_TO                 # 第 2 步倒退到：前方 255
corners = {   # 轉角步驟: (牆角, 車頭方向, 右手方向)
    5: ((0, 0), (0, -1), (-1, 0)),       # 西南角，朝南
    7: ((W, 0), (1, 0), (0, -1)),        # 東南角，朝東
    9: ((W, W), (0, 1), (1, 0)),         # 東北角，朝北
    11: ((0, W), (-1, 0), (0, 1)),       # 西北角，朝西
}
wl = wedge_local()
cpath = {k: [to_world(*v, u, w) for u, w, _ in wl] for k, v in corners.items()}


def leg(seq, n, label_at, color=BLUE, dashed=False, marker='arr'):
    # 箭頭畫在路徑中間
    tot = [0.0]
    for p, q in zip(seq, seq[1:]):
        tot.append(tot[-1] + math.dist(p, q))
    half = tot[-1] / 2
    i = next(i for i in range(1, len(tot)) if tot[i] >= half)
    f = (half - tot[i - 1]) / max(tot[i] - tot[i - 1], 1e-9)
    mid = (seq[i - 1][0] + (seq[i][0] - seq[i - 1][0]) * f, seq[i - 1][1] + (seq[i][1] - seq[i - 1][1]) * f)
    dash = ' stroke-dasharray="6 4"' if dashed else ''
    a(f'<polyline points="{pts(seq[:i] + [mid])}" fill="none" stroke="{color}" stroke-width="2"{dash} '
      f'stroke-linejoin="round" marker-end="url(#{marker})"/>')
    a(f'<polyline points="{pts([mid] + seq[i:])}" fill="none" stroke="{color}" stroke-width="2"{dash} stroke-linejoin="round"/>')
    if n is not None:
        cx, cy = label_at
        a(f'<circle cx="{X(cx)}" cy="{Y(cy)}" r="10" fill="{color}"/>'
          f'<text x="{X(cx)}" y="{Y(cy) + 4}" font-size="11" font-weight="bold" fill="#fff" text-anchor="middle">{n}</text>')


# 1 往東吸中間；2 倒退（畫在下面 4 cm，免得重疊）
leg([(0, 150), (x1, 150)], 1, (x1 - 30, 158))
leg([(x1, 146), (x2, 146)], 2, (x2 + 40, 138), dashed=True)
# 3 右轉朝南（原地）；4 沿西牆往南（從離牆 ~45 cm 靠過去）
a(f'<circle cx="{X(x2)}" cy="{Y(146)}" r="10" fill="none" stroke="{BLUE}" stroke-width="1.5"/>'
  f'<text x="{X(x2)}" y="{Y(146) + 4}" font-size="11" font-weight="bold" fill="{BLUE}" text-anchor="middle">3</text>')
leg([(x2, 140), (x2 - 12, 118), (WALL, 92), cpath[5][0]], 4, (45, 100))
# 轉角 + 沿牆
leg(cpath[5][-1:] + [(FRONT_STOP + 20, WALL), cpath[7][0]], 6, (150, 28))
leg(cpath[7][-1:] + [(W - WALL, FRONT_STOP + 20), cpath[9][0]], 8, (272, 150))
leg(cpath[9][-1:] + [(W - FRONT_STOP - 20, W - WALL), cpath[11][0]], 10, (150, 272))
# 12 沿西牆往南找入口缺口（右前、右後都看不到牆才停）；13 右轉朝西；14 出場
x12 = cpath[11][-1]
leg([x12, (WALL, W - FRONT_STOP - 20), (WALL, 156)], 12, (30, 215))
a(f'<circle cx="{X(WALL)}" cy="{Y(156)}" r="10" fill="none" stroke="{BLUE}" stroke-width="1.5"/>'
  f'<text x="{X(WALL)}" y="{Y(156) + 4}" font-size="11" font-weight="bold" fill="{BLUE}" text-anchor="middle">13</text>')
leg([(WALL - 6, 156), (-28, 156)], 14, (-14, 170))
for k, p in cpath.items():
    a(f'<polyline points="{pts(p)}" fill="none" stroke="{ORANGE}" stroke-width="2" stroke-linejoin="round"/>')
    cx = sum(q[0] for q in p) / len(p)
    cy = sum(q[1] for q in p) / len(p)
    ox = 30 if cx < W / 2 else -30
    oy = 55 if cy < W / 2 else -55
    a(f'<circle cx="{X(cx + ox)}" cy="{Y(cy + oy)}" r="10" fill="{ORANGE}"/>'
      f'<text x="{X(cx + ox)}" y="{Y(cy + oy) + 4}" font-size="11" font-weight="bold" fill="#fff" text-anchor="middle">{k}</text>')

# ---- 圖例 ----
ly = M
a(f'<text x="{LEG_X}" y="{ly}" font-size="14" font-weight="bold" fill="{DARK}">圖例</text>')


def leg_line(y, txt, color, dashed=False):
    dash = ' stroke-dasharray="6 4"' if dashed else ''
    a(f'<line x1="{LEG_X}" y1="{y}" x2="{LEG_X + 34}" y2="{y}" stroke="{color}" stroke-width="2"{dash}/>')
    a(f'<text x="{LEG_X + 44}" y="{y + 4}" font-size="12" fill="#333">{txt}</text>')


leg_line(ly + 24, '往前走（箭頭 = 方向）', BLUE)
leg_line(ly + 46, '倒退', BLUE, dashed=True)
leg_line(ly + 68, '轉角 wedge（放大圖在下面）', ORANGE)

steps = [
    '1  入口朝東吸中間，前方連 3 筆 < 135 cm 停',
    '2  倒退（不掉頭）到前方 ≈ 255 cm，最多 4.6 s',
    '3  右轉 90° 朝南（IMU）',
    '4  沿西牆往南，前方 20 cm 停',
    '5  轉角（西南）→ 朝東',
    '6  沿南牆往東',
    '7  轉角（東南）→ 朝北',
    '8  沿東牆往北',
    '9  轉角（東北，經過 TR 扣分區）→ 朝西',
    '10 沿北牆往西',
    '11 轉角（西北）→ 朝南',
    '12 沿西牆往南，右前右後都看不到牆 = 入口',
    '13 右轉 90° 朝西',
    '14 朝西走 20 s 出場',
]
sy = ly + 106
a(f'<text x="{LEG_X}" y="{sy}" font-size="14" font-weight="bold" fill="{DARK}">步驟</text>')
for i, t in enumerate(steps):
    a(f'<text x="{LEG_X}" y="{sy + 22 + i * 19}" font-size="12" fill="#333">{escape(t)}</text>')

# ---- 轉角放大圖：前牆在上、右牆在右 ----
K = 9.0                                   # px / cm
iy = sy + 22 + len(steps) * 19 + 16
a(f'<text x="{LEG_X}" y="{iy}" font-size="14" font-weight="bold" fill="{DARK}">轉角 wedge（放大 {K / S:.1f} 倍，車頭朝上）</text>')
IX = LEG_X + 300                          # 右牆的 x
IY = iy + 22                              # 前牆的 y


def ix(v):
    return IX - v * K


def iyy(u):
    return IY + u * K


a(f'<polyline points="{ix(32):.1f},{iyy(0):.1f} {ix(0):.1f},{iyy(0):.1f} {ix(0):.1f},{iyy(34):.1f}" fill="none" {wall}/>')
a(f'<text x="{ix(16):.1f}" y="{iyy(0) - 6:.1f}" font-size="11" fill="#333" text-anchor="middle">前牆</text>')
a(f'<text x="{ix(0) + 8:.1f}" y="{iyy(20):.1f}" font-size="11" fill="#333">右牆</text>')
lp = [(ix(v), iyy(u)) for u, v, _ in wl]
for (p, q), back in zip(zip(lp, lp[1:]), [True, False, True, False]):
    dash = ' stroke-dasharray="5 3"' if back else ''
    a(f'<line x1="{p[0]:.1f}" y1="{p[1]:.1f}" x2="{q[0]:.1f}" y2="{q[1]:.1f}" stroke="{ORANGE}" '
      f'stroke-width="2"{dash} marker-end="url(#arro)"/>')
for (px, py), (_, _, t) in zip(lp, wl):
    a(f'<circle cx="{px:.1f}" cy="{py:.1f}" r="3.5" fill="{ORANGE}"/>')
labels_y = iyy(34) + 22
for i, (_, _, t) in enumerate(wl):
    a(f'<text x="{LEG_X}" y="{labels_y + i * 18:.1f}" font-size="12" fill="#333">{t}</text>')
for i, (px, py) in enumerate(lp):
    right = wl[i][2][0] == 'e'            # e 跟 c 幾乎同一點，標在右邊
    a(f'<text x="{px + (10 if right else -10):.1f}" y="{py + 4:.1f}" font-size="11" font-weight="bold" fill="{ORANGE}" '
      f'text-anchor="{"start" if right else "end"}">{wl[i][2][0]}</text>')
a(f'<text x="{LEG_X}" y="{labels_y + len(wl) * 18 + 4:.1f}" font-size="12" fill="#333">'
  f'→ 沿下一面牆（現在的前牆變成右牆）</text>')

ny = labels_y + len(wl) * 18 + 32
notes = [
    '實際上第 1 步多滑約 20 cm、第 2 步常被 4.6 s 上限先停，',
    '  所以第 4 步出發時常離西牆 35–50 cm',
    '吸嘴大小、位置還沒重量，圖上不畫吸口範圍',
    '紅圈那個角落的轉角只左轉 90°（不做 wedge）',
    '入口缺口寬度未知，畫 30 cm 示意',
]
a(f'<text x="{LEG_X}" y="{ny:.1f}" font-size="14" font-weight="bold" fill="{DARK}">備註</text>')
for i, t in enumerate(notes):
    a(f'<text x="{LEG_X}" y="{ny + 22 + i * 19:.1f}" font-size="12" fill="#555">{"· " if not t.startswith("  ") else "  "}{escape(t.strip())}</text>')

a('</svg>')
height = ny + 22 + len(notes) * 19 + 10
svg = '\n'.join(out) + '\n'
svg = svg.replace(f'height="{SVG_H:.0f}" viewBox="0 0 {SVG_W:.0f} {SVG_H:.0f}"',
                  f'height="{max(SVG_H, height):.0f}" viewBox="0 0 {SVG_W:.0f} {max(SVG_H, height):.0f}"', 1)
open(sys.argv[1], 'w', encoding='utf-8').write(svg)
