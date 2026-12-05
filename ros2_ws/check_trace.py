#!/usr/bin/env python3
"""檢查自走任務的 trace（ros2_ws/log/mission_trace.csv），印出每一步的數字和沿牆合格/不合格。

用法（在 Pi 上，不用進容器）：
  ./ros2_ws/check_trace.py                 # 最近一次
  ./ros2_ws/check_trace.py 某個.csv        # 存下來的其他次（ros2_ws/log/traces/）
12-05 晚上起的 trace 欄位：t,step,front,right,rear,side,src,wall_d,rel,pair,want,lin,ang,yaw,yaw_rate,diag
  side = 沿牆實際用的距離（src 1 = 用右後）、wall_d = 換算成垂直距離、rel = 車頭相對牆（+ = 朝外）、
  pair = 右前右後算的偏角、want = 想要的車頭角度。
合格標準（沿牆步驟 4/6/8/10/12，起步 1 秒不算）：
  1. 離牆（wall_d）在 wall_dist ± 3 cm 的時間 ≥ 80%
  2. 離牆最小 ≥ 7 cm（沒撞牆）
  3. 右前、右後算的偏角 |pair| 中位數 ≤ 5°（真的平行）
"""
import csv
import os
import statistics as st
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
IN_BAND = 0.80
CONFIG = os.path.join(HERE, 'src', 'vacuum_mission', 'config', 'mission.yaml')
WALL_STEPS = {4, 6, 8, 10, 12}    # mission_node.py route()：沿牆
TURN_STEPS = {3, 5, 7, 9, 11, 13}  # 原地轉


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
    print(f'trace：{path}（{len(rows)} 筆，{rows[-1]["t"]:.1f} 秒）')
    print(f'結束狀態：{state}\n')

    wd = cfg('wall_dist', 15.0)
    wall_steps = WALL_STEPS
    if 'side' not in rows[0]:
        print('這是 12-05 晚上之前的舊格式 trace，這版不支援')
        return 1
    ok_all = True
    for s in steps:
        seg = [r for r in rows if int(r['step']) == s]
        t0 = seg[0]['t']
        dur = seg[-1]['t'] - t0
        print(f'第 {s} 步：{dur:.1f} 秒', end='')
        yaws = [r['yaw'] for r in seg if r['yaw'] is not None]
        if s in TURN_STEPS and len(seg) > 2 and all(r['lin'] == 0 for r in seg):
            if yaws:
                d = (yaws[-1] - yaws[0] + 180) % 360 - 180
                print(f'（原地轉）：IMU {yaws[0]:+.1f}° → {yaws[-1]:+.1f}°，轉了 {d:+.1f}°')
            else:
                print('（原地轉，沒有 IMU）')
            continue
        is_wall = s in wall_steps or (len(steps) == 1 and any(r['want'] is not None for r in seg))
        if not is_wall:
            rels = [r['rel'] for r in seg if r['rel'] is not None]
            fr = [r['front'] for r in seg if r['front'] is not None]
            print('（直線，IMU 保持航向）' + (f'：航向差中位數 {-st.median(rels):+.1f}°，最大 {max((-x for x in rels), key=abs):+.1f}°' if rels else '')
                  + (f'，前方 {fr[0]:.0f} → {fr[-1]:.0f} cm' if fr else ''))
            continue
        body = [r for r in seg if r['t'] - t0 >= 1.0 and r['lin'] > 0]
        ds = [r['wall_d'] for r in body if r['wall_d'] is not None and r['wall_d'] <= wd + 30]
        if len(ds) < 10:
            print(f'：資料太少（{len(ds)} 筆），不能判斷')
            ok_all = False
            continue
        band = sum(1 for d in ds if abs(d - wd) <= 3.0)
        pairs = [abs(r['pair']) for r in body if r['pair'] is not None]
        checks = [
            (f'離牆在 {wd - 3:.0f}–{wd + 3:.0f} cm', pct(band, len(ds)) >= 100 * IN_BAND, f'{pct(band, len(ds)):.0f}%（要 ≥ {100 * IN_BAND:.0f}%）'),
            ('離牆最小 ≥ 7 cm', min(ds) >= 7.0, f'{min(ds):.1f}–{max(ds):.1f} cm'),
        ]
        if pairs:
            checks.append(('右前右後偏角中位數 ≤ 5°', st.median(pairs) <= 5.0, f'{st.median(pairs):.1f}°'))
        print(f'，判斷 {body[-1]["t"] - body[0]["t"]:.1f} 秒，離牆中位數 {st.median(ds):.1f} cm')
        for name, ok, val in checks:
            ok_all &= ok
            print(f'  {"✅" if ok else "❌"} {name}：{val}')
        rear_n = sum(1 for r in body if r['src'] == 1)
        if rear_n:
            print(f'  ⚠️  右前不可用、改用右後的時間 {pct(rear_n, len(body)):.0f}%')
        diag_n = sum(1 for r in body if r['diag'])
        if diag_n:
            print(f'  ℹ️ 斜向右牆修正的時間 {pct(diag_n, len(body)):.0f}%')
        angs = [r['ang'] for r in body]
        print(f'  ℹ️ ang 中位數 {st.median(angs):+.3f}（直走需要的 trim 參考）')
        last_front = next((r['front'] for r in reversed(seg) if r['front'] is not None), None)
        if last_front is not None:
            print(f'  ℹ️ 最後前方讀數 {last_front:.1f} cm')

    if state != '(沒有讀)':
        good_end = state.startswith('done') and '時間到' not in state
        ok_all &= good_end
        print(f'\n{"✅" if good_end else "❌"} 結束原因：{state}')
    print('\n整體：' + ('✅ 合格' if ok_all else '❌ 不合格'))
    return 0 if ok_all else 1


if __name__ == '__main__':
    sys.exit(main())
