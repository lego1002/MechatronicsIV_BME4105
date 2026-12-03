#!/usr/bin/env python3
"""檢查自走任務的 trace（ros2_ws/log/mission_trace.csv），印出每一步的數字和沿牆的合格/不合格。

用法（在 Pi 上，不用進容器）：
  ./ros2_ws/check_trace.py                 # 最近一次
  ./ros2_ws/check_trace.py 某個.csv        # 存下來的其他次
驗證流程見 docs/v3/循牆驗證.md。合格標準（沿牆的步驟，起步 1 秒和減速停車那段不算）：
  1. 右側（中位數）在 6.5–9 cm 的時間 ≥ 90%：吸口中央離牆 14–16.5 cm，才吸得到最靠牆那排（docs/architecture.md §3）
  2. 右側最小 ≥ 5、最大 ≤ 11：沒有撞牆、沒有離太遠
  3. 轉向打到上限的時間 ≤ 5%：沒有蛇行
  4. 結束原因是「前方 … 停車」或正常走完，不是「沒看到牆」「超時」「手動停止」
另外印左側讀數：中位數 < 100 cm 表示左邊有東西，這次不算「單邊牆」的證明。
"""
import csv
import os
import statistics as st
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
R_LO, R_HI = 6.5, 9.0          # 右側合格範圍（cm）
R_MIN, R_MAX = 5.0, 11.0
IN_BAND = 0.90
SAT_MAX = 0.05
CONFIG = os.path.join(HERE, 'src', 'vacuum_mission', 'config', 'mission.yaml')
ROUTE_WALL_STEPS = {3, 5, 7, 13, 15}   # 完整路線裡右側維持 r_set 的步驟（mission_node.py route()）


def load(path):
    rows = []
    with open(path) as f:
        for r in csv.DictReader(f):
            try:
                rows.append({k: (float(v) if v not in ('', None) else None) for k, v in r.items()})
            except ValueError:
                pass
    return rows


def cfg(key, default):
    """讀 mission.yaml 的一個數值參數，讀不到用 default。"""
    try:
        for line in open(CONFIG):
            k, _, v = line.partition(':')
            if k.strip() == key:
                return float(v.split('#')[0])
    except (OSError, ValueError):
        pass
    return default


def pct(n, d):
    return 100.0 * n / d if d else 0.0


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, 'log', 'mission_trace.csv')
    rows = load(path)
    if not rows:
        print(f'{path} 沒有資料')
        return 1
    state_file = os.path.join(HERE, 'log', 'mission_state')
    state = open(state_file).read().strip() if len(sys.argv) <= 1 and os.path.exists(state_file) else '(沒有讀)'
    steps = sorted({int(r['step']) for r in rows})
    wall_steps = {1} if steps == [1] else ROUTE_WALL_STEPS
    print(f'trace：{path}（{len(rows)} 筆，{rows[-1]["t"]:.1f} 秒）')
    print(f'結束狀態：{state}\n')

    ok_all = True
    for s in steps:
        seg = [r for r in rows if int(r['step']) == s]
        t0 = seg[0]['t']
        dur = seg[-1]['t'] - t0
        left = [r['left'] for r in seg if r['left'] is not None]
        print(f'第 {s} 步：{dur:.1f} 秒', end='')
        if s not in wall_steps:
            print('（不是沿牆，略過）')
            continue
        # 起步 1 秒和最後減速（lin < 最高速的 90%）不算
        lin_max = max((r['lin'] for r in seg), default=0)
        body = [r for r in seg if r['t'] - t0 >= 1.0 and r['lin'] >= 0.9 * lin_max and r['lin'] > 0]
        meds = [r['right_med'] for r in body if r['right_med'] is not None]
        if len(meds) < 10:
            print(f'：資料太少（{len(meds)} 筆），不能判斷')
            ok_all = False
            continue
        ratio = cfg('ang_ratio', 0.15)   # 轉向上限 = 這個 × lin
        trim = cfg('ang_trim', 0.0)      # 固定偏移不算轉向
        sat = sum(1 for r in body if abs(r['ang'] - trim) >= 0.95 * ratio * r['lin'])
        band = sum(1 for m in meds if R_LO <= m <= R_HI)
        checks = [
            (f'右側在 {R_LO}–{R_HI} cm', pct(band, len(meds)) >= 100 * IN_BAND, f'{pct(band, len(meds)):.0f}%（要 ≥ {100 * IN_BAND:.0f}%）'),
            (f'右側範圍 {R_MIN}–{R_MAX} cm', min(meds) >= R_MIN and max(meds) <= R_MAX, f'{min(meds):.0f}–{max(meds):.0f} cm'),
            ('轉向打到上限', pct(sat, len(body)) <= 100 * SAT_MAX, f'{pct(sat, len(body)):.0f}%（要 ≤ {100 * SAT_MAX:.0f}%）'),
        ]
        print(f'，判斷 {body[-1]["t"] - body[0]["t"]:.1f} 秒，右側中位數 {st.median(meds):.1f} cm')
        for name, ok, val in checks:
            ok_all &= ok
            print(f'  {"✅" if ok else "❌"} {name}：{val}')
        if left:
            lm = st.median(left)
            note = '左邊空的，算單邊牆' if lm >= 100 else '左邊有東西（< 100 cm），這次不能證明單邊牆'
            print(f'  ℹ️ 左側中位數 {lm:.0f} cm：{note}')
        last_front = next((r['front'] for r in reversed(seg) if r['front'] is not None), None)
        if last_front is not None:
            print(f'  ℹ️ 停車後前方讀數 {last_front:.0f} cm（用捲尺量實際距離記下來）')

    if state != '(沒有讀)':
        good_end = state.startswith('done') and '時間到' not in state
        ok_all &= good_end
        print(f'\n{"✅" if good_end else "❌"} 結束原因：{state}')
    print('\n整體：' + ('✅ 合格' if ok_all else '❌ 不合格'))
    return 0 if ok_all else 1


if __name__ == '__main__':
    sys.exit(main())
