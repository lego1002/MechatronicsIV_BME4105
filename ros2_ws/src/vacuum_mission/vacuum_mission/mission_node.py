"""期末自走任務：照 docs/architecture.md §3 的路線，只用前／左／右超音波（不用 IMU），風扇全程開。

指令（兩種都可以）：
  ROS  /mission/cmd  std_msgs/String  "start"、"start N"（從第 N 步開始，分段測試用）、"stop"、
       "start N M"（只跑第 N～M 步，例如 start 3 5 = 沿牆→左轉→沿牆，一個轉角）、"wall"、"wall 秒數"（只測循牆：右側維持 r_set 往前走，前方到 f_corner 或時間到就停）
  UDP  127.0.0.1:9911 送同樣的文字（menu.sh 用：printf start > /dev/udp/127.0.0.1/9911）
每次執行把 時間、前左右讀數、右側中位數、右側變化率、lin、ang 記在 trace_file（CSV，每次覆蓋），調 PID 用。
狀態：
  /mission/state  std_msgs/String（latched）："idle"、"running 7/19 名稱 12s"、"done 128s"、"stopped 原因"
  state_file 參數指定的檔案（同樣內容，給 menu.sh 讀）

待命時完全不發 /cmd_vel，網頁遙控照常可以用。執行中網頁推搖桿或按停止，teleop 會送 stop。
參數都在 config/mission.yaml，改完要重開 vacuum-ros2（menu 按 2 兩次）。

控制方式（沒有陀螺儀、沒有編碼器）：
  沿牆   想要的變化率 = clamp(−kp·(右 − 設定), ±rate_max)，ang = −kd·(右的變化率 − 想要的)
         （右側取 filter_s 秒中位數，|ang| ≤ ang_ratio·lin），讀數離設定太遠（入口缺口、漏回波）就 ang = 0 直走
  置中   ang = −(kp·(右 − 左 − 2·offset) + kd·變化率)
  轉彎   先照時間原地轉到「目標角度 − sweep」，再慢慢掃 2·sweep，記錄參考超音波，
         找最小值那一段（平台）的中點，倒轉回去對準。所以 spin_deg_per_s 只要大概對（誤差 < sweep）就好；
         log 會印每次轉彎的偏差，用來修 spin_deg_per_s。
"""
import math
import os
import socket
import time
import traceback
from collections import deque
from types import SimpleNamespace

import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, String, UInt8, UInt16

DEFAULTS = {
    # 車子幾何（cm）：a 前超音波→輪軸中點（前後）、b 右超音波→車中線、c 左超音波→車中線
    'a': 8.0, 'b': 8.0, 'c': 8.0,
    'nozzle_front': 5.0,     # 吸口中央在前超音波後面
    'nozzle_right': 7.5,     # 吸口中央在右超音波往內
    # 路線（cm）
    'arena': 300.0,
    'r_set': 8.0,            # 沿牆時右側讀數
    'f_corner': 7.5,         # 轉角停車的前方讀數（吸口到離牆 12.5）
    'f_turn': 10.0,          # 轉角原地轉之前先倒退到這裡：車角繞輪軸中點轉的半徑 ≈ √((a+3)²+(b+3)²) = 15.6，
                             # 前方 + a 要大於它（7.5 + 8 = 15.5 會刮到前牆）
    'start_margin': 3.0,     # 第 1 步早一點停，右轉完離西牆 r_set + 這個（入口那段右側看不到牆）
    'f_tr': 60.0,            # 東牆往北停在這裡，不進 TR
    'jog_x': 240.0,          # 繞過 TR 時吸口的 x
    'center_pass_x': 162.0,  # 中間那趟吸口要過的 x
    'center_offset': 0.0,    # 置中時車中線偏右幾 cm（+ = 離右牆近）
    # 前進（/cmd_vel 比例 0~1，1 = PWM 255）
    'lin_max': 0.3,
    'lin_min': 0.22,          # 快到牆時的最低速度（要大於馬達死區）
    'slow_dist': 30.0,       # 離停止點多遠開始減速
    'coast_cm': 2.0,         # 送停止後還會滑多遠，提早停
    'front_lead_s': 0.25,    # 再多提早「接近速度 × 這個秒數」停（超音波更新＋迴圈＋馬達減速的延遲）
    # 轉彎
    'spin_speed': 0.35,
    'spin_deg_per_s': 65.0,  # spin_speed 下每秒轉幾度（要量；log 的偏差可以拿來修）
    'sweep_deg': 25.0,       # 對準時左右各掃幾度
    'sweep_speed': 0.28,
    'sweep_deg_per_s': 38.0, # sweep_speed 下每秒轉幾度
    'plateau_tol': 1.5,      # 讀數在最小值 + 這個範圍內都算「垂直」
    # 控制
    # 沿牆用串級：先由距離誤差決定「想要以多快的速度靠近／離開牆」（有上限 = 限制車頭偏角），
    # 再用 ang 追這個變化率。直接 PD 時離牆遠會打滿轉向、車頭歪 30° 以上，延遲又長，回不來（12-03 實測）
    'wall_kp': 0.4,          # 每 cm 誤差想要的變化率（cm/s）
    'wall_rate_max': 3.0,    # 想要的變化率上限（cm/s）；車速 18 cm/s 時約 10° 偏角
    'wall_kd': 0.004,        # 變化率和想要的差 1 cm/s 給多少 ang
    'wall_test_front': 8.0,  # 循牆測試：停好時前方約這個距離（提早量 = coast_cm + 接近速度 × front_lead_s）
    'wall_lost_s': 1.0,      # 沿牆時右側讀數連續這麼久不可信（離設定 > valid_band）就停車；0 = 不停、直走
    'center_kp': 0.006,
    'center_kd': 0.012,
    'ang_max': 0.15,
    'ang_trim': 0.0,         # 前進時固定加的 ang（抵消左右輪不對稱；+ = 往左）。看 trace 沿牆時平均 ang 來設
    'ang_ratio': 0.15,       # 前進時 |ang| ≤ 這個 × lin：轉向太大車頭會歪很多，右側超音波斜打到牆讀數亂跳 → 蛇行
    'valid_band': 20.0,      # 沿牆時讀數離設定超過這個就不信（缺口、漏回波）
    'deriv_window': 0.4,     # 變化率 = (現在的中位數 − 這麼多秒前的中位數) / 這個時間（秒）
    'filter_s': 0.3,         # 沿牆用的右側讀數取最近這幾秒的中位數（濾掉單筆跳很遠的回波）
    # 出口：往西穿過缺口時前方看不到牆，所以照時間走
    'exit_s': 20.0,          # 掉頭後用 lin_max 往西走幾秒（要在現場調到整台車出去）
    'f_exit': 10.0,          # 前方小於這個就提早停（出口外有東西）
    # 其他
    'accel_ms': 300,         # 任務中的馬達加速時間（結束後還原）
    'settle_s': 0.4,         # 每步之間停多久
    'step_timeout_s': 30.0,
    'sensor_timeout_s': 0.5,
    'time_limit_s': 0.0,     # > 0：超過就停車
    'fan_off_at_end': True,
    'udp_port': 9911,
    'state_file': '',
    'trace_file': '',        # 每次執行的感測器／指令紀錄（CSV），空字串 = 不記
}


class Abort(Exception):
    pass


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


class Mission(Node):
    def __init__(self):
        super().__init__('mission')
        # dynamic_typing：yaml 裡寫 8 或 8.0 都可以（不然型別不合 ROS 會直接報錯）
        anytype = ParameterDescriptor(dynamic_typing=True)
        self.p = SimpleNamespace(**{k: type(v)(self.declare_parameter(k, v, anytype).value)
                                    for k, v in DEFAULTS.items()})

        self.stop_note = ''  # 最後一次停車的原因，done 時印出來
        self.us = {n: deque(maxlen=200) for n in ('front', 'left', 'right')}  # (t, cm 或 None)
        for n in self.us:
            self.create_subscription(Range, f'range/{n}', lambda m, n=n: self.on_range(n, m), 10)
        self.mcu_status = 0
        self.create_subscription(UInt8, 'mcu/status', self.on_status, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.prev_accel = None
        self.create_subscription(UInt16, 'motor/accel_state', self.on_accel_state, latched)
        self.create_subscription(String, 'mission/cmd', lambda m: self.command(m.data), 10)

        self.pub_cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.pub_vac = self.create_publisher(Bool, 'vacuum/cmd', 10)
        self.pub_accel = self.create_publisher(UInt16, 'motor/accel_ms', 10)
        self.pub_state = self.create_publisher(String, 'mission/state', latched)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(('127.0.0.1', int(self.p.udp_port)))
        self.sock.setblocking(False)

        self.gen = None
        self.trace = None
        self.t_start = 0.0
        self.step = (0, 0, '')
        self.last_fan = 0.0
        self.last_state_write = 0.0
        self.set_state('idle')
        self.create_timer(0.05, self.tick)
        self.get_logger().info(f'待命；指令：/mission/cmd 或 UDP 127.0.0.1:{self.p.udp_port}（start / start N / stop）')

    # ---------- 輸入 ----------
    def on_range(self, name, m):
        cm = m.range * 100.0 if math.isfinite(m.range) else None
        self.us[name].append((time.monotonic(), cm))

    def on_status(self, m):
        self.mcu_status = m.data

    def on_accel_state(self, m):
        if self.gen is None:
            self.prev_accel = m.data

    def cur(self, name):
        """最新讀數（cm）；沒回波或資料太舊回傳 None。"""
        q = self.us[name]
        if not q or time.monotonic() - q[-1][0] > self.p.sensor_timeout_s:
            return None
        return q[-1][1]

    def median(self, name, ago=0.0):
        """(now − ago − filter_s, now − ago] 這段時間讀數的中位數（cm），沒有資料回傳 None。
        bridge 50Hz 重送同一個值、韌體約 90ms 才更新一次，所以 0.3 秒大約涵蓋 3 次更新，
        單獨一次跳很遠（斜著打到牆、漏回波）會被濾掉，連續兩次以上才算數。"""
        end = time.monotonic() - ago
        vals = sorted(v for t, v in self.us[name] if v is not None and end - self.p.filter_s < t <= end)
        if len(vals) < 3:
            return None
        return vals[len(vals) // 2]

    def slope(self, name):
        """中位數的變化率（cm/s），資料不夠回傳 0。"""
        a, b = self.median(name), self.median(name, self.p.deriv_window)
        return 0.0 if a is None or b is None else (a - b) / self.p.deriv_window

    def approach_speed(self):
        """前方最近 0.3 秒的接近速度（cm/s，≥ 0，上限 40）。超過 150 cm 的讀數不算（沒對到牆的亂跳）。"""
        now = time.monotonic()
        pts = [(t, v) for t, v in self.us['front'] if v is not None and v < 150 and now - t <= 0.3]
        if len(pts) < 2 or pts[-1][0] - pts[0][0] < 0.15:
            return 0.0
        return clamp((pts[0][1] - pts[-1][1]) / (pts[-1][0] - pts[0][0]), 0.0, 40.0)

    def ref(self, kind):
        if kind == 'sum':
            l, r = self.cur('left'), self.cur('right')
            return None if l is None or r is None else l + r
        return self.cur(kind)

    def command(self, text):
        words = text.strip().split()
        if not words:
            return
        if words[0] == 'stop':
            if self.gen is not None:
                self.finish('stopped 手動停止')
        elif words[0] == 'start':
            if self.gen is not None:
                self.get_logger().warn('已經在跑了')
                return
            first = int(words[1]) if len(words) > 1 and words[1].isdigit() else 1
            last = int(words[2]) if len(words) > 2 and words[2].isdigit() else None
            self.begin(first, last=last)
        elif words[0] == 'wall':
            if self.gen is not None:
                self.get_logger().warn('已經在跑了')
                return
            try:
                limit = float(words[1]) if len(words) > 1 else self.p.step_timeout_s
            except ValueError:
                limit = self.p.step_timeout_s
            self.begin(1, wall_test=limit)

    # ---------- 動作（generator：每 50ms 產生一組 lin, ang） ----------
    def pause(self, s):
        t0 = time.monotonic()
        while time.monotonic() - t0 < s:
            yield 0.0, 0.0

    def drive(self, mode, stop_front, setpoint=None, expect=None, back_to=None, limit=None):
        """mode：wall（右側維持 setpoint）、hold（右側維持這一步開始時的讀數）、center（左右置中）。"""
        p = self.p
        if mode == 'hold':
            r = self.cur('right')
            setpoint = r if r is not None and abs(r - expect) <= 15 else expect
            self.get_logger().info(f'  維持右側 {setpoint:.1f} cm（預期 {expect:.1f}）')
        t0 = time.monotonic()
        self.wall_seen = t0
        while True:
            if mode in ('wall', 'hold') and p.wall_lost_s > 0 and time.monotonic() - self.wall_seen > p.wall_lost_s:
                raise Abort(f'右側 {p.wall_lost_s:.1f}s 沒看到牆（歪太多或牆斷了）')
            if limit is not None and time.monotonic() - t0 > limit:
                self.stop_note = f'時間到（{limit:.0f}s）'
                self.get_logger().info(f'  {self.stop_note}')
                break
            if time.monotonic() - t0 > p.step_timeout_s:
                raise Abort('這一步超時（卡住？）')
            f = self.cur('front')
            v = self.approach_speed()
            thr = stop_front + p.coast_cm + v * p.front_lead_s
            if f is not None and f <= thr:
                self.stop_note = f'前方 {f:.0f} cm ≤ {thr:.1f}（接近 {v:.0f} cm/s），停車'
                self.get_logger().info(f'  {self.stop_note}')
                break
            lin = self.speed(f, stop_front)
            lim = p.ang_ratio * lin
            yield lin, clamp(self.steer(mode, setpoint), -lim, lim) + p.ang_trim
        if back_to is not None:  # 轉角：吸口已經到位，倒退一點再轉，不然車角會刮牆
            yield from self.pause(p.settle_s)
            t1 = time.monotonic()
            while time.monotonic() - t1 < 3.0:
                f = self.cur('front')
                if f is not None and f >= back_to:
                    break
                yield -p.lin_min, 0.0
        yield from self.pause(p.settle_s)

    def speed(self, f, stop_front):
        p = self.p
        if f is None:
            return p.lin_max
        k = clamp((f - stop_front) / p.slow_dist, 0.0, 1.0)
        return p.lin_min + (p.lin_max - p.lin_min) * k

    def steer(self, mode, setpoint):
        p = self.p
        if mode in ('wall', 'hold'):
            r = self.median('right') if self.cur('right') is not None else None
            if r is None or abs(r - setpoint) > p.valid_band:
                return 0.0
            self.wall_seen = time.monotonic()
            want = clamp(-p.wall_kp * (r - setpoint), -p.wall_rate_max, p.wall_rate_max)
            ang = -p.wall_kd * (self.slope('right') - want)
        else:
            if self.cur('left') is None or self.cur('right') is None:
                return 0.0
            l, r = self.median('left'), self.median('right')
            if l is None or r is None:
                return 0.0
            ang = -(p.center_kp * (r - l + 2 * p.center_offset)
                    + p.center_kd * (self.slope('right') - self.slope('left')))
        return clamp(ang, -p.ang_max, p.ang_max)

    def drive_exit(self):
        """往西置中走出入口。缺口那邊前方看不到牆，所以照時間（exit_s）走。"""
        p = self.p
        t0 = time.monotonic()
        while time.monotonic() - t0 < p.exit_s:
            f = self.cur('front')
            if f is not None and f <= p.f_exit:
                self.get_logger().info(f'  出口：前方 {f:.0f} cm，提早停')
                break
            lim = p.ang_ratio * p.lin_max
            yield p.lin_max, clamp(self.steer('center', None), -lim, lim) + p.ang_trim
        yield from self.pause(p.settle_s)

    def turn(self, deg, ref, expect=None):
        """原地轉 deg 度（+ = 左轉），最後掃一段找 ref 超音波的最小值平台中點對準。"""
        p = self.p
        sign = 1.0 if deg > 0 else -1.0
        sweep = min(p.sweep_deg, abs(deg))
        t0 = time.monotonic()
        t_spin = (abs(deg) - sweep) / p.spin_deg_per_s
        while time.monotonic() - t0 < t_spin:
            yield 0.0, sign * p.spin_speed
        samples = []
        t1 = time.monotonic()
        t_sweep = 2 * sweep / p.sweep_deg_per_s
        while time.monotonic() - t1 < t_sweep:
            samples.append((time.monotonic(), self.ref(ref)))
            yield 0.0, sign * p.sweep_speed
        t_end = time.monotonic()
        best = self.plateau_mid(samples, expect)
        if best is None:
            self.get_logger().warn(f'  轉彎：{ref} 掃不到{f"預期 {expect:.0f} cm 附近的" if expect else ""}牆，照時間轉完就走')
        else:
            off = (best - (t1 + sweep / p.sweep_deg_per_s)) * p.sweep_deg_per_s
            vals = [v for _, v in samples if v is not None]
            self.get_logger().info(
                f'  轉彎對準：最小 {min(vals):.1f} cm，偏差 {off:+.0f}°'
                f'（+ = 名目轉太少，spin_deg_per_s 調小；− = 轉太多，調大）')
            t2 = time.monotonic()
            back = t_end - best
            while time.monotonic() - t2 < back:
                yield 0.0, -sign * p.sweep_speed
        yield from self.pause(p.settle_s)

    def plateau_mid(self, samples, expect):
        tol = self.p.plateau_tol
        win = None if expect is None else max(10.0, 0.2 * expect)
        ok = [(t, v if v is not None and (win is None or abs(v - expect) <= win) else None) for t, v in samples]
        vals = [v for _, v in ok if v is not None]
        if len(vals) < 3:
            return None
        vmin = min(vals)
        i = next(k for k, (_, v) in enumerate(ok) if v == vmin)
        lo = hi = i
        while lo > 0 and ok[lo - 1][1] is not None and ok[lo - 1][1] <= vmin + tol:
            lo -= 1
        while hi < len(ok) - 1 and ok[hi + 1][1] is not None and ok[hi + 1][1] <= vmin + tol:
            hi += 1
        return (ok[lo][0] + ok[hi][0]) / 2

    # ---------- 路線 ----------
    def route(self):
        """回傳 [(名稱, 產生 generator 的函式)]。數字推導見 docs/architecture.md §3。"""
        p = self.p
        W, a, b, nr = p.arena, p.a, p.b, p.nozzle_right
        corner_r = p.f_turn + a - b                    # 轉角倒退、左轉完，右側到新牆的距離
        f_jog = p.jog_x - a - (b - nr)                 # 往西停在這裡，右轉完吸口 x = jog_x
        hold_n = p.f_tr + a - b                        # 東牆停下左轉完，右側到北牆
        hold_e = W - f_jog - a - b                     # 右轉朝北後，右側到東牆
        f_mid = 150.0 - a + (b - nr)                   # 西牆往南停在這裡，左轉完吸口 y = 150
        f_center = W - p.center_pass_x - p.nozzle_front
        return [
            ('朝東，左右置中', lambda: self.drive('center', W - p.r_set - p.start_margin - a - b)),
            ('右轉朝南（對準南牆）', lambda: self.turn(-90, 'front', 150.0 - a)),
            ('沿西牆往南（BL）', lambda: self.drive('wall', p.f_corner, p.r_set, back_to=p.f_turn)),
            ('左轉朝東', lambda: self.turn(90, 'right', corner_r)),
            ('沿南牆往東（BL、BR）', lambda: self.drive('wall', p.f_corner, p.r_set, back_to=p.f_turn)),
            ('左轉朝北', lambda: self.turn(90, 'right', corner_r)),
            ('沿東牆往北（BR），停在 TR 前', lambda: self.drive('wall', p.f_tr, p.r_set)),
            ('左轉朝西', lambda: self.turn(90, 'right', hold_n)),
            ('貼北牆往西（繞過 TR）', lambda: self.drive('hold', f_jog, expect=hold_n)),
            ('右轉朝北', lambda: self.turn(-90, 'right', hold_e)),
            ('往北到北牆', lambda: self.drive('hold', p.f_corner, expect=hold_e, back_to=p.f_turn)),
            ('左轉朝西', lambda: self.turn(90, 'right', corner_r)),
            ('沿北牆往西（TL）', lambda: self.drive('wall', p.f_corner, p.r_set, back_to=p.f_turn)),
            ('左轉朝南', lambda: self.turn(90, 'right', corner_r)),
            ('沿西牆往南（TL）到 y=150', lambda: self.drive('wall', f_mid, p.r_set)),
            ('左轉朝東（對準南北牆）', lambda: self.turn(90, 'sum', W - p.b - p.c)),
            ('朝東吸中間', lambda: self.drive('center', f_center)),
            ('掉頭朝西', lambda: self.turn(180, 'sum', W - p.b - p.c)),
            ('朝西出場', lambda: self.drive_exit()),
        ]

    def run(self, first, steps=None):
        steps = steps or self.route()
        for i, (name, make) in enumerate(steps, 1):
            if i < first or i > self.last:
                continue
            self.step = (i, len(steps), name)
            self.get_logger().info(f'第 {i}/{len(steps)} 步：{name}（{time.monotonic() - self.t_start:.1f}s）')
            self.write_state(force=True)
            yield from make()

    # ---------- 主迴圈 ----------
    def begin(self, first, wall_test=None, last=None):
        steps = None
        self.stop_note = ''
        if wall_test is not None:
            p = self.p
            steps = [(f'循牆測試（右側 {p.r_set:.0f} cm，前方 {p.wall_test_front:.0f} cm 停，最多 {wall_test:.0f}s）',
                      lambda: self.drive('wall', p.wall_test_front, p.r_set, limit=wall_test))]
        n = len(steps or self.route())
        if not 1 <= first <= n or (last is not None and not first <= last <= n):
            self.get_logger().warn(f'沒有第 {first}～{last or n} 步（1~{n}）')
            return
        self.last = last or n
        missing = [k for k in self.us if self.cur(k) is None and not self.us[k]]
        if missing:
            self.get_logger().warn(f'還沒收到超音波資料：{missing}（bridge 沒連上 Arduino？）')
            self.set_state(f'stopped 沒有超音波資料 {missing}')
            return
        self.get_logger().info(f'開始（第 {first}～{self.last} 步）')
        self.t_start = time.monotonic()
        self.pub_vac.publish(Bool(data=True))
        self.last_fan = self.t_start
        self.pub_accel.publish(UInt16(data=int(self.p.accel_ms)))
        self.open_trace()
        self.gen = self.run(first, steps)

    def open_trace(self):
        self.trace = None
        if not self.p.trace_file:
            return
        try:
            self.trace = open(self.p.trace_file, 'w')
            self.trace.write('t,step,front,left,right,right_med,right_slope,lin,ang\n')
        except OSError as e:
            self.get_logger().warn(f'trace 檔開不了：{e}')

    def log_trace(self, now, lin, ang):
        if self.trace is None:
            return
        fmt = lambda v: '' if v is None else f'{v:.1f}'
        self.trace.write(f'{now - self.t_start:.2f},{self.step[0]},{fmt(self.cur("front"))},'
                         f'{fmt(self.cur("left"))},{fmt(self.cur("right"))},{fmt(self.median("right"))},{self.slope("right"):.1f},'
                         f'{lin:.3f},{ang:.3f}\n')

    def finish(self, state):
        self.gen = None
        if self.trace is not None:
            self.trace.close()
            self.trace = None
        self.pub_cmd.publish(Twist())  # 立刻停；之後不再發，bridge 0.3 秒沒指令也會停
        if self.p.fan_off_at_end:
            self.pub_vac.publish(Bool(data=False))
        if self.prev_accel is not None:
            self.pub_accel.publish(UInt16(data=self.prev_accel))
        i, n, name = self.step
        if state.startswith('stopped'):
            state += f'（第 {i}/{n} 步 {name}）'
            self.get_logger().warn(state)
        else:
            self.get_logger().info(state)
        self.set_state(state)

    def tick(self):
        while True:
            try:
                data = self.sock.recv(256)
            except (BlockingIOError, OSError):
                break
            self.command(data.decode(errors='replace'))
        if self.gen is None:
            return
        now = time.monotonic()
        stale = [k for k in self.us if not self.us[k] or now - self.us[k][-1][0] > self.p.sensor_timeout_s]
        if stale:
            return self.finish(f'stopped 超音波沒有資料 {stale}')
        if self.mcu_status == 255:
            return self.finish('stopped Arduino 斷線')
        if self.p.time_limit_s > 0 and now - self.t_start > self.p.time_limit_s:
            return self.finish('stopped 超過時間限制')
        try:
            lin, ang = next(self.gen)
        except StopIteration:
            note = f' {self.stop_note}' if self.stop_note else ''
            return self.finish(f'done {now - self.t_start:.1f}s{note}')
        except Abort as e:
            return self.finish(f'stopped {e}')
        except Exception as e:  # 程式錯誤也要停車，不要讓節點掛掉
            self.get_logger().error(traceback.format_exc())
            return self.finish(f'stopped 程式錯誤 {type(e).__name__}: {e}')
        msg = Twist()
        msg.linear.x = float(lin)
        msg.angular.z = float(ang)
        self.pub_cmd.publish(msg)
        self.log_trace(now, lin, ang)
        if now - self.last_fan > 2.0:  # 網頁關掉時 teleop 會關風扇，這裡定期補開
            self.pub_vac.publish(Bool(data=True))
            self.last_fan = now
        self.write_state()

    def write_state(self, force=False):
        now = time.monotonic()
        if not force and now - self.last_state_write < 1.0:
            return
        i, n, name = self.step
        self.set_state(f'running {i}/{n} {name} {now - self.t_start:.0f}s')

    def set_state(self, s):
        self.last_state_write = time.monotonic()
        self.pub_state.publish(String(data=s))
        if self.p.state_file:
            try:
                tmp = self.p.state_file + '.tmp'
                with open(tmp, 'w') as f:
                    f.write(s + '\n')
                os.replace(tmp, self.p.state_file)
            except OSError:
                pass


def main():
    rclpy.init()
    node = Mission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.gen is not None:
            node.pub_cmd.publish(Twist())
        node.set_state('idle')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
