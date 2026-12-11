"""期末自走任務（2026-12-05 重寫）：前、右前、右後三顆超音波 + Pi 上的 IMU，風扇全程開。

12-05 下午那版（Chatlog.txt）沒存到，這是照 Chatlog 的最後狀態和使用者 12-05 晚上的要求重新寫的：
  路線 14 步（docs/architecture.md §3）
    1  朝東吸中間：IMU 保持航向直走，前方「連續 go_confirm_n 筆不同讀數都 < go_stop_front（135 cm）」才停；
       這幾筆彼此要差 ≤ go_spread，而且不能比「出發時前方 − go_vmax × 時間」還近（12-06 被 83–118 cm 假讀數提早停）
       停下後原地左轉 go_spin_deg（預設 0 = 不轉；>0 分段每次最多 180°，目標從出發航向算）
    2  倒退（不掉頭）：IMU 保持航向，倒退到前方 ≈ back_stop_front（連兩筆確認），
       最多 back_max_s（4.6）秒（12-10 使用者：固定 8 → 5 → 4.2 s，12-11 → 4.6；back_cm_s > 0 時改成 (back_stop_front − 出發時前方) ÷ back_cm_s、不超過 back_max_s）
       第 1、2 步右側兩顆輔助走直線（12-06 使用者）：出發時記下離右牆（南牆，約 180 cm）的距離 d0，
       離開這條線就把 IMU 航向目標偏 line_kp_deg × 偏離（最多 ±line_max_deg）拉回來；倒退方向相反。
       180 cm 遠兩顆相距 10 cm 算角度不準（差 1 cm = 6°），所以只用距離；離 d0 超過 line_band 的讀數不用
    3  右轉朝南（IMU −90°）
    4  沿西牆往南：右轉完直接沿牆（12-11 使用者拿掉缺口判斷）。west_gap: true 才用舊做法：
       轉完右前、右後都 > west_find（60 cm）或沒回波 = 入口缺口，先照 IMU 直走往南，右側連續 west_find_s 都 ≤ west_find 才沿牆
       5 轉角   6 沿南牆往東   7 轉角   8 沿東牆往北   9 轉角   10 沿北牆往西   11 轉角
       轉角（12-09 使用者，corner_style 'wedge'）：前方 15 cm 停車 → 倒退到前方 corner_back_to（30）→ 前進到 corner_fwd_to（23）
       → 右轉 corner_right_deg（45°）→ 倒退到 30 → 前進到 corner_diag_fwd_to（20）→ 左轉 45 + 90 = 135°（朝下一面牆）
       → 直接沿下一面牆（corner_wiggle 0；> 0 時左轉完先倒退、前進各這麼多 cm）（12-10 使用者：前後一律先退再進、斜向停 30、左轉完不再前後） → 沿下一面牆。全部用慢速（corner_lin、corner_spin），
       每段最多 corner_move_max_s 秒（斜著對牆超音波可能沒回波，靠這個停）。
       'scrub' = 慢速倒退、前進 corner_scrub_n 次 → 慢速左轉 90° → 再前進、倒退 corner_scrub_n 次。
       'sweep' = 左 90、進、左 90、進、右 90、退；'right_first' = 右 90 再左 180；'left' = 只左轉 90°。
       紅圈關著風扇（或正看到紅圈）的那個轉角只左轉 90°
    12 沿西牆往南，右前、右後都看不到牆（入口缺口）就停
    13 右轉朝西（IMU −90°）
    14 出場：IMU 保持航向走 exit_s 秒
  沿牆   右側保持 wall_dist（15 cm）；前方 ≤ front_stop（20 cm）停車、IMU 左轉 90°
         車頭相對牆的角度 rel（+ = 車頭朝外／往左）：
           IMU 能用 → rel = 航向 − 牆的方向；牆的方向一開始 = 上一個轉彎的目標，
                      之後用右前、右後兩顆（相距 right_gap 10 cm）算的偏角慢慢修正（wall_ref_tau）
           IMU 不能用 → 直接用兩顆算的偏角
         想要的角度：離牆 > wall_dist + far_band（連續 far_confirm_s）朝牆 approach_far_deg，
                     其他 = wall_kp_deg × (離牆 − wall_dist)，限制在 ±approach_deg（12-06 前是 ±8° / 0 三段，會蛇行）
         ang = ang_trim + 積分 + head_kp × (想要 − rel)，限制在 ±head_ang_max
         右前沒回波、讀數 < min_valid，或兩顆差 > rear_swap_diff 而右後比較近 → 改用右後的距離
  斜向   前方超音波裝在右前角、朝前：車頭朝右牆 ≥ diag_deg 而前方 ≤ diag_front → 往左 diag_ang；
         之後 diag_hold_s 秒內不准再朝牆（12-06：斜打時右側讀數跳成 90–150，又被拉回去撞牆）
         斜著碰到停車距離（Arduino 急煞）→ 原地左轉回平行再繼續沿牆（每段最多 diag_max 次）
  停車   沿牆時把停車距離交給 Arduino（/motor/front_guard → W），它看到前方 ≤ 就自己短路煞車並回報
         /motor/guard_stop；Pi 自己看到（前一筆也在附近，濾掉單筆跳值）也會送 /motor/brake
  轉彎   IMU：快轉到剩 turn_slow_deg，慢轉到剩 turn_lead_deg，停下後差 > turn_tol 就補小脈衝。
         IMU 不能用就照 spin_deg_per_s 算時間轉

指令（/mission/cmd std_msgs/String，或 UDP 127.0.0.1:9911）：
  start | start N | start N M（只跑第 N～M 步）| stop
  wall [秒]   只測沿牆：沿牆直到前方 front_stop 或時間到（不轉彎）
  calib       車子放好、跟右牆平行靜止，量 3 秒「右後 − 右前」的讀數差，log 會印建議的 rear_offset
狀態：/mission/state（latched）與 state_file：idle / running 7/14 名稱 12s / done 128s / stopped 原因
trace_file：每 50ms 一行 CSV（每次覆蓋，結束時另存一份到同資料夾的 traces/），用 ros2_ws/check_trace.py 看。
"""
import math
import os
import shutil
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
from std_msgs.msg import Bool, Empty, Float32, String, UInt8, UInt16

DEFAULTS = {
    'arena': 300.0,
    # 感測器
    'right_gap': 10.0,       # 右前、右後超音波前後相距（cm，12-05 使用者：右後在右前後方 10 cm）
    'rear_offset': 0.0,      # 跟牆平行時「右後 − 右前」的讀數差（cm，兩顆裝得不一樣深）。用 calib 指令量
    'rear_swap_diff': 10.0,  # 右前、右後差超過這個而右後比較近 → 用右後的距離
    'min_valid': 6.0,        # 右側讀數小於這個當作假讀數（12-05 右前壞掉時讀 2–6 cm）
    'filter_s': 0.3,         # 讀數取最近這幾秒的中位數（每顆約 90ms 一筆）
    # 沿牆
    'wall_dist': 15.0,       # 右側保持這個 cm（12-09 使用者：15 → 10 → 15）
    'front_stop': 20.0,      # 前方到這個 cm 停車左轉（12-09 使用者：15 → 10 → 15；12-10 → 20）
    'brake_lead': 5.0,       # 停車距離多抓這麼多（煞車後還會滑，12-05 實測 3.5–7.5 cm）
    'wall_kp_deg': 1.5,      # 離牆差 1 cm → 車頭朝牆／朝外幾度（連續，取代 12-06 前的 ±wall_tol 三段式）
    'approach_deg': 8.0,
    'approach_far_deg': 12.0,
    'far_band': 5.0,
    'far_confirm_s': 0.6,
    'wall_seen_max': 150.0,  # 右側比這個遠 = 沒看到牆（缺口），保持牆的方向直走
    'wall_ref_tau': 2.0,     # 用兩顆算的偏角修正牆的方向的時間常數（秒）
    'pair_max_deg': 20.0,    # 兩顆算的偏角在 ± 這個以內才拿來修正
    'head_kp': 0.004,        # 角度差 1° 給多少 ang
    'head_ang_max': 0.06,
    'hold_ki': 0.002,        # 積分（每 1°·s），慢慢學左右輪不對稱；沿牆、直線段共用
    'hold_i_max': 0.04,
    'ang_trim': -0.012,      # 前進時固定加的 ang（+ = 往左）。12-05：−0.022 太多（往右偏 2–4°/s），12-04：0 往左偏
    'back_trim': 0.0,        # 倒退時固定加的 ang
    'diag_front': 40.0,
    'diag_deg': 10.0,
    'diag_ang': 0.05,
    'diag_max': 3,
    'diag_hold_s': 1.5,      # 斜向右牆修正後這麼多秒內不准再朝牆（想要的角度 ≥ 0）
    'close_agree': 3.0,      # 右前右後都 < min_valid 但差 ≤ 這個 → 真的貼牆，不當假讀數
    # 速度（/cmd_vel 比例，1 = PWM 255）
    'lin_max': 0.34,         # 12-05 實測：直走約 31 cm/s、沿牆 19–24 cm/s
    'back_speed': 0.34,      # 倒退約 22 cm/s
    # 路線
    'go_stop_front': 135.0,  # 第 1 步：前方連續 go_confirm_n 筆 < 這個才停（12-06 使用者：135 → 160 → 150；12-10 → 135）
    'go_spin_deg': 0.0,      # 第 1 步停下後原地左轉幾度（0 = 不轉；12-06 使用者先要 360，後來取消）
    'corner_style': 'wedge',  # 轉角：wedge = 退到 30、進到 23、右轉 45°、退到 30、進到 30、左轉 135°（12-09 使用者，12-10 改）；
                              # scrub = 慢速前後嚕、慢速左轉 90°、再前後嚕（12-09 使用者，前一版）；
                              # sweep = 左 90、進、左 90、進、右 90、退；right_first = 右 90 再左 180；left = 只左 90
    'corner_lin': 0.33,      # 轉角前後移動的速度（wedge、scrub 共用；12-11 使用者：yaml 0.40 → 0.33）（/cmd_vel 比例，lin_max 0.34 ≈ 31 cm/s）。車子不動就加大
    'corner_spin': 0.28,     # scrub 左轉 90° 的速度（spin_speed 0.35 是平常快轉）
    'corner_scrub_n': 2,     # 轉彎前、轉彎後各嚕幾次（一次 = 一退一進）
    'corner_scrub_s': 0.6,   # 嚕的每一段走幾秒
    'corner_back_to': 30.0,  # wedge：倒退到前方這麼多 cm
    'corner_fwd_to': 23.0,   # wedge：再前進到前方這麼多 cm（12-10 使用者 20 → 23）
    'corner_right_deg': 45.0,  # wedge：右轉幾度再做一次（之後左轉 這個 + 90）（12-10 使用者 30 → 45）
    'corner_diag_fwd_to': 20.0,  # wedge：右轉後倒退完，再前進到前方這麼多 cm 停（12-10 使用者 30；12-11 → 15 → 20）
    'corner_wiggle': 0.0,    # wedge：左轉完倒退、前進各這麼多 cm（前方讀數的變化量）；0 = 不做，直接沿牆（12-10 使用者）
    'corner_lead': 5.0,      # wedge：慢速停下還會滑，提早這麼多 cm 停。停穩後的讀數一直超過目標就調這個
    'corner_move_max_s': 0.0,  # wedge：每一段最多走幾秒（0 = 不限，只剩 step_timeout_s；12-09 使用者拿掉 2 s）
    'corner_agree': 5.0,     # wedge：每段開始前，前方最近 2 筆不同的讀數要差 < 這個 cm 才相信（12-11 15:44：右轉 45° 後讀數 9.5 → 16 → 30.2 卡住，
                             # 程式以為已經退到 30、反而往前開到 7.5 cm）
    'corner_settle_s': 1.0,  # wedge：等讀數對得上最多等幾秒；等不到 = 讀數不確定：倒退照樣退（先退 corner_min_back_s），前進這段不走
    'corner_min_back_s': 0.4,  # wedge：右轉完的「倒退到 30」不管讀數多少，一律至少退這麼多秒（約 22 cm/s × 0.33/0.34）（12-11 使用者）
    'corner_fwd_s': 0.5,     # sweep 的兩段前進各走幾秒（約 31 cm/s）
    'corner_back_s': 0.5,    # sweep 最後倒退幾秒（約 22 cm/s）
    'go_confirm_n': 3,
    'go_spread': 15.0,       # 第 1 步：確認的那幾筆彼此最多差這麼多 cm
    'go_vmax': 50.0,         # 第 1 步：比「出發時前方 − 這個 × 秒數」還近的讀數當假的（cm/s，實際約 31）
    'back_stop_front': 255.0,  # 第 2 步：倒退到前方 ≈ 這個（12-06 使用者：265 → 255）
    'back_cm_s': 0.0,        # > 0：第 2 步時間上限 = 要退的距離 ÷ 這個（12-10 使用者改固定 8 s → 0）。以前 20（真的約 23 cm/s；12-06 有兩次要退 6.5–6.7 s 才到，23 會提早停 → 20）
    'back_max_s': 4.6,       # 第 2 步時間上限（12-10 使用者：固定 8 → 5 → 4.2 s；12-11 → 4.6）；0 = 只用 back_cm_s 算的
    'back_plaus_cm_s': 35.0,  # 第 2 步：前方讀數 > 出發時前方 + 這個 × 秒 + back_plaus_pad = 退不了那麼快，當假讀數（12-10 實際約 23 cm/s）
    'back_plaus_pad': 20.0,
    'confirm_lead': 8.0,     # 倒退要連兩筆確認，晚一筆約 7 cm，提早這麼多煞
    'west_gap': False,       # 第 4 步要不要先判斷入口缺口（12-11 使用者：拿掉，右轉完直接沿牆）
    'west_find': 60.0,       # 第 4 步：右側 > 這個 = 入口缺口，先照 IMU 直走，≤ 這個才開始沿牆（12-06 使用者；12-10 改 60）
    'west_find_s': 0.3,      # 右側 ≤ west_find 要持續這麼久才算看到牆
    'gap_open': 40.0,        # 找入口：右前、右後都 > wall_dist + 這個（或沒回波）
    'gap_confirm_s': 0.6,
    'gap_arm_s': 1.0,        # 要先看到西牆這麼多秒才開始找缺口
    'gap_extra_s': 0.0,      # 看到缺口後再往前走幾秒（現場調）
    'exit_s': 20.0,
    'f_exit': 10.0,
    # 轉彎
    'spin_speed': 0.35,
    'spin_slow': 0.28,
    'turn_slow_deg': 25.0,   # 剩這麼多度改慢轉
    'turn_lead_deg': 5.0,    # 剩這麼多度就停（停下來還會轉一點）
    'turn_tol': 3.0,
    'turn_lag_s': 0.12,      # 送停止到真的停下的時間：剩「轉速 × 這個」度就停
    'turn_pulse_dps': 60.0,  # 補角度脈衝一開始假設每秒轉幾度（之後自己學）
    'turn_fix_max': 6,
    'spin_deg_per_s': 150.0, # 沒有 IMU 時照時間轉用
    # 其他
    'use_imu': True,
    'imu_timeout_s': 0.3,
    'accel_ms': 300,
    'settle_s': 0.4,
    'step_timeout_s': 30.0,
    'sensor_timeout_s': 0.5,
    'sensor_lost_s': 3.0,    # 超音波斷掉（Arduino 看門狗重開約 0.7 秒）時先停車等，超過這麼久才放棄
    'fan_off_at_end': True,
    'line_on': True,         # 第 1、2 步用右側兩顆輔助走直線
    'line_kp_deg': 0.4,      # 離出發時的右牆距離每差 1 cm，航向目標偏幾度
    'line_max_deg': 4.0,
    'line_band': 20.0,       # 離 d0 超過這個 cm 的讀數不用（入口柱子、假讀數）
    'red_fan_front': 240.0,  # 紅圈關風扇後：轉完下一個 90° 再直走到前方 ≤ 這個 cm 才開回來（12-06 使用者）
    'red_fan_hits': 3,       # 前方連幾筆 ≤ red_fan_front 才算（避開單筆假讀數）
    'udp_port': 9911,
    'state_file': '',
    'trace_file': '',
}

SENSORS = ('front', 'right', 'rear')


class Abort(Exception):
    pass


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


class Mission(Node):
    def __init__(self):
        super().__init__('mission')
        anytype = ParameterDescriptor(dynamic_typing=True)
        self.p = SimpleNamespace(**{k: type(v)(self.declare_parameter(k, v, anytype).value)
                                    for k, v in DEFAULTS.items()})
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.us = {n: deque(maxlen=200) for n in SENSORS}  # (t, cm 或 None)
        for n in SENSORS:
            self.create_subscription(Range, f'range/{n}', lambda m, n=n: self.on_range(n, m), 10)
        self.yaw = None          # (t, 度)
        self.yaw_rate = 0.0
        self.imu_status = 2
        self.create_subscription(Float32, 'imu/yaw', self.on_yaw, 10)
        self.create_subscription(Float32, 'imu/yaw_rate', lambda m: setattr(self, 'yaw_rate', m.data), 10)
        self.create_subscription(UInt8, 'imu/status', lambda m: setattr(self, 'imu_status', m.data), latched)
        self.mcu_status = 0
        self.create_subscription(UInt8, 'mcu/status', lambda m: setattr(self, 'mcu_status', m.data), 10)
        self.guard_hit = None
        self.create_subscription(Float32, 'motor/guard_stop', self.on_guard_stop, 10)
        self.prev_accel = None
        self.create_subscription(UInt16, 'motor/accel_state', self.on_accel_state, latched)
        self.create_subscription(String, 'mission/cmd', lambda m: self.command(m.data), 10)
        # 紅圈辨識（vacuum_vision）：夠近時它會關風扇，離開 3 秒後它再開回來；這段期間不要補開風扇。路線不受影響
        self.vision_near = False
        self.create_subscription(Bool, 'vision/near', self.on_vision_near, latched)
        self.vac_state = None
        self.create_subscription(Bool, 'vacuum/state', self.on_vac_state, latched)

        self.pub_cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.pub_vac = self.create_publisher(Bool, 'vacuum/cmd', 10)
        self.pub_accel = self.create_publisher(UInt16, 'motor/accel_ms', 10)
        self.pub_guard = self.create_publisher(Float32, 'motor/front_guard', 10)
        self.pub_brake = self.create_publisher(Empty, 'motor/brake', 10)
        self.pub_state = self.create_publisher(String, 'mission/state', latched)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(('127.0.0.1', int(self.p.udp_port)))
        self.sock.setblocking(False)

        self.gen = None
        self.pending = None      # 剛開機還沒收到超音波就按開始：(begin 的參數, 期限)，tick 裡等資料到了再開始
        self.trace = None
        self.t_start = 0.0
        self.step = (0, 0, '')
        self.last = 0
        self.last_fan = 0.0
        self.last_state_write = 0.0
        self.reset_run_state()
        self.set_state('idle')
        self.create_timer(0.05, self.tick)
        self.get_logger().info(f'待命；指令：/mission/cmd 或 UDP 127.0.0.1:{self.p.udp_port}'
                               '（start / start N / start N M / stop / wall / calib）')

    def reset_run_state(self):
        self.stop_note = ''
        self.seg_heading = None   # 上一個轉彎的目標航向 = 下一段要走的方向
        self.hold_heading = None  # 第 1、2 步保持的航向
        self.wall_ref = None      # 沿牆中：牆的方向（IMU 航向）
        self.hold_i = 0.0
        self.diag_state = 0
        self.no_approach_until = 0.0
        self.side_src = ''
        self.dbg = {}             # trace 用：wall_d、rel、pair、want
        self.far_since = None
        self.fan = True
        self.lost_since = None    # 超音波斷掉的時間（停車等恢復中）
        self.fan_hold = None      # 紅圈關風扇中：'turn' 等轉完 90°、'front' 等前方 ≤ red_fan_front；None = 風扇照常開
        self.fan_hits = 0
        self.last_fan_fix = 0.0
        self.guard_cm = 0
        self.line_d0 = None       # 第 1、2 步：出發時離右牆的距離
        self.line_last = None
        if not hasattr(self, 'pulse_dps'):
            self.pulse_dps = self.p.turn_pulse_dps  # 補角度脈衝每秒轉幾度（學出來的，整個節點保留）

    # ---------- 輸入 ----------
    def on_range(self, name, m):
        cm = m.range * 100.0 if math.isfinite(m.range) else None
        self.us[name].append((time.monotonic(), cm))

    def on_vision_near(self, m):
        self.vision_near = m.data
        # 12-06 使用者：紅圈 ≤ 75 cm（vacuum_vision trigger_cm）關風扇，直到轉完 90° 之後直走、前方 ≤ 240 cm 才開
        if m.data and self.gen is not None and self.fan and self.fan_hold is None:
            self.fan_hold = 'turn'
            self.fan_hits = 0
            self.pub_vac.publish(Bool(data=False))
            self.get_logger().info('  紅圈夠近 → 風扇關，轉完 90° 後前方 ≤ '
                                   f'{self.p.red_fan_front:.0f} cm 才開')

    def on_vac_state(self, m):
        self.vac_state = m.data
        if self.gen is None or not self.fan:
            return
        now = time.monotonic()
        if now - self.last_fan_fix < 0.3:
            return
        if self.fan_hold is None and not m.data:
            # Arduino 自己關掉（例如 12-06 第 4 步的「cmd timeout, vacuum off」）→ 馬上開回來，不等 2 秒
            self.last_fan_fix = self.last_fan = now
            self.pub_vac.publish(Bool(data=True))
            self.get_logger().warn('  風扇被關掉了（不是紅圈）→ 馬上開回來')
        elif self.fan_hold is not None and m.data:
            self.last_fan_fix = now
            self.pub_vac.publish(Bool(data=False))

    def fan_hold_update(self):
        if self.fan_hold != 'front':
            return
        q = self.us['front']
        cm = q[-1][1] if q else None
        if cm is None:
            return
        self.fan_hits = self.fan_hits + 1 if cm <= self.p.red_fan_front else 0
        if self.fan_hits >= self.p.red_fan_hits:
            self.fan_hold = None
            self.last_fan = time.monotonic()
            self.pub_vac.publish(Bool(data=True))
            self.get_logger().info(f'  前方 {cm:.1f} cm ≤ {self.p.red_fan_front:.0f} → 風扇開回來')

    def on_yaw(self, m):
        self.yaw = (time.monotonic(), m.data)

    def on_guard_stop(self, m):
        self.guard_hit = m.data
        self.get_logger().info(f'  Arduino 前方急煞：{m.data:.1f} cm')

    def on_accel_state(self, m):
        if self.gen is None:
            self.prev_accel = m.data

    def imu_ok(self):
        return (self.p.use_imu and self.imu_status == 0 and self.yaw is not None
                and time.monotonic() - self.yaw[0] < self.p.imu_timeout_s)

    def heading(self):
        return self.yaw[1] if self.imu_ok() else None

    def cur(self, name):
        q = self.us[name]
        if not q or time.monotonic() - q[-1][0] > self.p.sensor_timeout_s:
            return None
        return q[-1][1]

    def median(self, name):
        """最近 filter_s 秒的中位數（bridge 50Hz 重送同一筆，所以是按時間加權）。不到一半有回波 → None。"""
        now = time.monotonic()
        win = [v for t, v in self.us[name] if now - t <= self.p.filter_s]
        vals = sorted(v for v in win if v is not None)
        if not vals or len(vals) * 2 < len(win):
            return None
        return vals[len(vals) // 2]

    def distinct(self, name, span):
        """最近 span 秒內「不同的」讀數（依序，None = 沒回波）。韌體約 90ms 更新一筆，bridge 50Hz 重送。"""
        now = time.monotonic()
        seq = []
        for t, v in self.us[name]:
            if now - t <= span and (not seq or v != seq[-1]):
                seq.append(v)
        return seq

    def front_reach(self, th, below, n=2):
        """前方最近 n 筆不同讀數都 < th（below）或都 > th 才回傳說明文字，不然 None。"""
        seq = self.distinct('front', 0.12 * n + 0.3)
        if len(seq) < n:
            return None
        last = seq[-n:]
        if any(v is None or (v >= th if below else v <= th) for v in last):
            return None
        return f'前方 {last[-1]:.1f} cm {"<" if below else ">"} {th:.1f}（連 {n} 筆）'

    def front_hit(self, th):
        """沿牆停車（Pi 這邊）：最新一筆 ≤ th，而且前一筆在 th + 8 以內（濾掉遠距離單筆跳成近距離）。"""
        seq = self.distinct('front', 0.5)
        if len(seq) < 2 or seq[-1] is None or seq[-2] is None:
            return None
        if seq[-1] <= th and seq[-2] <= th + 8.0:
            return seq[-1]
        return None

    # ---------- 右側兩顆 ----------
    def side(self):
        """沿牆用的距離 (cm 或 None, 'right'/'rear')。"""
        p = self.p
        r, q = self.median('right'), self.median('rear')
        if q is not None:
            q -= p.rear_offset
        # < min_valid 當假讀數，除非另一顆也差不多近（12-06：兩顆都讀 3–4 cm 是真的貼牆，當假的就一直擦牆）
        both_close = r is not None and q is not None and abs(r - q) <= p.close_agree
        if r is not None and r < p.min_valid and not both_close:
            r = None
        if q is not None and q < p.min_valid and not both_close:
            q = None
        if r is None:
            return q, 'rear' if q is not None else ''
        if q is not None and r - q > p.rear_swap_diff:
            return q, 'rear'  # 右前比右後遠很多：右前沒對到牆（缺口邊、斜打漏回波）
        return r, 'right'

    def pair_angle(self):
        """右前、右後算的車頭偏角（度，+ = 車頭朝外／往左），讀數不可信回傳 None。"""
        p = self.p
        r, q = self.median('right'), self.median('rear')
        if r is None or q is None:
            return None
        q -= p.rear_offset
        lim = p.wall_dist + 30.0
        if not (p.min_valid <= r <= lim and p.min_valid <= q <= lim) or abs(r - q) > p.rear_swap_diff:
            return None
        a = math.degrees(math.atan2(r - q, p.right_gap))
        return a if abs(a) <= p.pair_max_deg else None

    def wall_rel(self):
        h = self.heading()
        if h is not None and self.wall_ref is not None:
            return wrap(h - self.wall_ref)
        return self.pair_angle()

    def update_wall_ref(self, dt):
        h = self.heading()
        if h is None:
            return
        if self.wall_ref is None:
            self.wall_ref = h
        pa = self.pair_angle()
        if pa is None or self.diag_state or abs(self.yaw_rate) > 10.0:
            return
        m = wrap(h - pa)
        self.wall_ref = wrap(self.wall_ref + wrap(m - self.wall_ref) * min(1.0, dt / self.p.wall_ref_tau))

    def line_dist(self):
        """第 1、2 步離右牆的距離：兩顆在 d0 ± line_band 內才用，兩顆差 ≤ 5 cm 取平均，否則取跟上一筆接近的。"""
        p = self.p
        vals = []
        for n in ('right', 'rear'):
            v = self.median(n)
            if v is None:
                continue
            if n == 'rear':
                v -= p.rear_offset
            if abs(v - self.line_d0) <= p.line_band:
                vals.append(v)
        if not vals:
            return None
        if len(vals) == 2 and abs(vals[0] - vals[1]) <= 5.0:
            d = (vals[0] + vals[1]) / 2.0
        else:
            ref = self.line_last if self.line_last is not None else self.line_d0
            d = min(vals, key=lambda v: abs(v - ref))
        self.line_last = d
        return d

    def line_init(self):
        """右前最近 3 筆不同讀數彼此差 ≤ 3 cm 就當 d0（出發時右後會先看到入口的柱子，不用它）。"""
        seq = [v for v in self.distinct('right', 0.7) if v is not None][-3:]
        if len(seq) == 3 and max(seq) - min(seq) <= 3.0 and seq[1] >= self.p.min_valid:
            self.line_d0 = sorted(seq)[1]
            self.get_logger().info(f'  右側輔助直線：離右牆 {self.line_d0:.1f} cm')

    def head_ctrl(self, err, dt, trim):
        """角度差 err（度，+ = 要往左）→ ang。積分只在差不多對準時累積。"""
        p = self.p
        if abs(err) < 5.0:
            self.hold_i = clamp(self.hold_i + p.hold_ki * err * dt, -p.hold_i_max, p.hold_i_max)
        return clamp(trim + self.hold_i + p.head_kp * err, -p.head_ang_max, p.head_ang_max)

    # ---------- 指令 ----------
    def command(self, text):
        w = text.strip().split()
        if not w:
            return
        if w[0] == 'stop':
            if self.pending is not None:
                self.pending = None
                self.set_state('stopped 手動停止')
            if self.gen is not None:
                self.finish('stopped 手動停止')
            return
        if self.gen is not None or self.pending is not None:
            self.get_logger().warn('已經在跑了')
            return
        if w[0] == 'start':
            first = int(w[1]) if len(w) > 1 and w[1].isdigit() else 1
            last = int(w[2]) if len(w) > 2 and w[2].isdigit() else None
            self.begin(first, last)
        elif w[0] == 'wall':
            try:
                limit = float(w[1]) if len(w) > 1 else self.p.step_timeout_s
            except ValueError:
                limit = self.p.step_timeout_s
            self.begin(1, None, [(f'沿牆測試（右 {self.p.wall_dist:.0f} cm，最多 {limit:.0f}s）',
                                  lambda: self.drive_wall(self.p.front_stop, limit=limit))])
        elif w[0] == 'calib':
            self.begin(1, None, [('量右後 − 右前（車子要跟右牆平行、靜止）', self.calib_rear)], fan=False)

    # ---------- 動作（generator：每 50ms 產生一組 lin, ang） ----------
    def pause(self, s):
        t0 = time.monotonic()
        while time.monotonic() - t0 < s:
            yield 0.0, 0.0

    def brake(self):
        self.pub_brake.publish(Empty())

    def arm_guard(self, cm):
        self.guard_hit = None
        self.guard_cm = cm  # Arduino 重開會忘掉 W，恢復時補送
        self.pub_guard.publish(Float32(data=float(cm)))

    def check_timeout(self, t0):
        if time.monotonic() - t0 > self.p.step_timeout_s:
            raise Abort('這一步超時（卡住？）')

    def drive_wall(self, stop_front, until=None, limit=None):
        """沿牆。回傳停下的原因：'front'（前牆）、'until'、'time'。"""
        p = self.p
        brake_at = stop_front + p.brake_lead
        self.wall_ref = self.seg_heading if (self.seg_heading is not None and self.imu_ok()) else self.heading()
        self.seg_heading = None
        self.diag_state = 0
        self.no_approach_until = 0.0
        self.arm_guard(brake_at)
        t0 = t_prev = time.monotonic()
        far_since = None
        diags = 0
        reason = 'time'
        while True:
            now = time.monotonic()
            dt, t_prev = now - t_prev, now
            if limit is not None and now - t0 > limit:
                self.stop_note = f'時間到（{limit:.0f}s）'
                break
            if limit is None:
                self.check_timeout(t0)
            hit = self.guard_hit
            if hit is None:
                hit = self.front_hit(brake_at)
                if hit is not None:
                    self.brake()
            if hit is not None:
                rel = self.wall_rel()
                if rel is not None and rel <= -p.diag_deg and diags < p.diag_max:
                    diags += 1
                    self.get_logger().info(f'  斜向右牆（車頭 {rel:+.0f}°）前方 {hit:.1f} cm：左轉回平行（第 {diags} 次）')
                    self.diag_state = 2
                    yield from self.pause(p.settle_s)
                    if self.wall_ref is not None and self.imu_ok():
                        yield from self.turn(0.0, base=self.wall_ref, log=False)
                    else:
                        yield from self.spin_time(-rel)
                    self.diag_state = 0
                    self.arm_guard(brake_at)
                    t_prev = time.monotonic()
                    continue
                self.stop_note = f'前方 {hit:.1f} cm，停車'
                reason = 'front'
                break
            if until is not None:
                why = until()
                if why:
                    self.stop_note = why
                    reason = 'until'
                    break
            self.update_wall_ref(dt)
            ang = self.steer_wall(dt, far_since)
            far_since = self.far_since
            f = self.cur('front')
            rel = self.dbg.get('rel')
            if f is not None and f <= p.diag_front and rel is not None and rel <= -p.diag_deg:
                self.diag_state = 1
                self.no_approach_until = time.monotonic() + p.diag_hold_s
                ang = max(ang, p.diag_ang)
            elif self.diag_state == 1:
                self.diag_state = 0
            yield p.lin_max, ang
        self.get_logger().info(f'  {self.stop_note}')
        self.arm_guard(0.0)
        if reason != 'until':
            yield from self.pause(p.settle_s)
            f = self.cur('front')
            if reason == 'front' and f is not None:
                self.get_logger().info(f'  停穩後前方 {f:.1f} cm（目標 {stop_front:.0f}）')
        return reason

    def steer_wall(self, dt, far_since):
        p = self.p
        d, src = self.side()
        if src != self.side_src:
            if self.side_src and src:
                self.get_logger().info(f'  右側距離改用 {"右後" if src == "rear" else "右前"}')
            self.side_src = src
        rel = self.wall_rel()
        now = time.monotonic()
        if d is not None and d > p.wall_seen_max:
            d = None
        if d is not None and rel is not None:
            d *= math.cos(math.radians(rel))
        self.far_since = None
        if d is None:
            want = 0.0
        elif d > p.wall_dist + p.far_band:
            self.far_since = far_since or now
            want = -(p.approach_far_deg if now - self.far_since >= p.far_confirm_s else p.approach_deg)
        else:
            want = -clamp(p.wall_kp_deg * (d - p.wall_dist), -p.approach_deg, p.approach_deg)
        if now < self.no_approach_until:
            want = max(want, 0.0)  # 剛斜著快撞到：先不要再朝牆（斜打時右側讀數會跳成 90–150，看起來還很遠）
        self.dbg = {'wall_d': d, 'rel': rel, 'pair': self.pair_angle(), 'want': want}
        if rel is None:
            return p.ang_trim + self.hold_i  # 不知道車頭角度：直走
        return self.head_ctrl(want - rel, dt, p.ang_trim)

    def drive_straight(self, back, until, hold, line=False, stop=True, speed=None, guard=False):
        """直線（IMU 保持 hold 航向）。until() 回傳字串就停。line = 用右側兩顆維持離右牆的距離（第 1、2 步）。
        stop=False：停下的條件成立就直接交給下一段（不煞車、不停穩）。"""
        p = self.p
        lin = -p.back_speed if back else p.lin_max
        if speed is not None:
            lin = -speed if back else speed
        trim = p.back_trim if back else p.ang_trim
        if not guard:  # guard=True：呼叫的人剛設好 Arduino 前方停車距離，不要解除
            self.arm_guard(0.0)  # 解除上次急煞後「不准往前」的鎖
        t0 = t_prev = time.monotonic()
        errs = []
        while True:
            self.check_timeout(t0)
            why = until()
            if why:
                self.stop_note = why
                break
            now = time.monotonic()
            dt, t_prev = now - t_prev, now
            h = self.heading()
            if hold is None or h is None:
                ang = trim + self.hold_i
                self.dbg = {}
            else:
                target, d, corr = hold, None, 0.0
                if line and p.line_on:
                    if self.line_d0 is None:
                        self.line_init()
                    if self.line_d0 is not None:
                        d = self.line_dist()
                        if d is not None:
                            # 離牆變遠（d > d0）：前進要往右（航向 −）、倒退要車頭往左（航向 +）
                            corr = clamp(p.line_kp_deg * (d - self.line_d0), -p.line_max_deg, p.line_max_deg)
                            if not back:
                                corr = -corr
                            target = hold + corr
                e = wrap(target - h)
                errs.append(e)
                ang = self.head_ctrl(e, dt, trim)
                self.dbg = {'rel': -e, 'wall_d': d, 'want': corr if d is not None else None}
            yield lin, ang
        self.get_logger().info(f'  {self.stop_note}；{time.monotonic() - t0:.1f}s' +
                               (f'，航向差最大 {max(errs, key=abs):+.1f}°，積分 {self.hold_i:+.3f}' if errs else ''))
        if not stop:
            return
        self.brake()
        yield from self.pause(p.settle_s)
        f = self.cur('front')
        if f is not None:
            self.get_logger().info(f'  停穩後前方 {f:.1f} cm')

    def spin_time(self, deg):
        p = self.p
        s = 1.0 if deg > 0 else -1.0
        t0 = time.monotonic()
        while time.monotonic() - t0 < abs(deg) / p.spin_deg_per_s:
            yield 0.0, s * p.spin_speed
        yield from self.pause(p.settle_s)

    def turn(self, deg, base=None, log=True, speed=None):
        """原地轉到 base + deg（base 預設 = 現在的航向；+ = 左轉）。speed = 整段用這個轉速（慢轉）。"""
        p = self.p
        h = self.heading()
        if h is None:
            self.get_logger().warn(f'  轉彎：IMU 不能用，照時間轉 {deg:+.0f}°')
            yield from self.spin_time(deg)
            return
        target = wrap((h if base is None else base) + deg)
        self.seg_heading = target
        todo = wrap(target - h)
        s = 1.0 if (deg if deg != 0 else todo) >= 0 else -1.0
        t0 = time.monotonic()

        def remain():  # 還要轉幾度（往 s 方向為正）；範圍偏向轉的方向，轉 ±90 附近不會算成反方向
            hh = self.heading()
            if hh is None:
                return None
            return s * ((target - hh - s * 90.0 + 180.0) % 360.0 - 180.0 + s * 90.0)

        last_r = abs(todo)
        fast, slow = (speed, min(speed, p.spin_slow)) if speed is not None else (p.spin_speed, p.spin_slow)
        for spd, stop_at in ((fast, p.turn_slow_deg), (slow, p.turn_lead_deg)):
            while True:
                self.check_timeout(t0)
                r = remain()
                if r is None:  # 轉到一半 IMU 斷了：照時間轉完
                    self.get_logger().warn(f'  轉彎中 IMU 斷了，剩約 {last_r:.0f}° 照時間轉')
                    yield from self.spin_time(s * last_r)
                    return
                last_r = r
                # 停下來還會轉「轉速 × turn_lag_s」那麼多，提早停
                if r <= max(stop_at, abs(self.yaw_rate) * p.turn_lag_s):
                    break
                yield 0.0, s * spd
        yield from self.pause(0.3)
        # 補角度：慢轉的短脈衝，脈衝長度 = 差的角度 ÷ 「每秒脈衝轉幾度」（pulse_dps，每補一次就用實際轉的量更新，
        # 跨轉彎保留）。停下後還會滑多少車車不一樣，直接學比猜停車延遲穩
        for _ in range(p.turn_fix_max):
            hh = self.heading()
            if hh is None:
                break
            e = wrap(target - hh)
            if abs(e) <= p.turn_tol:
                break
            dur = clamp(abs(e) / self.pulse_dps, 0.05, 0.5)
            t1 = time.monotonic()
            while time.monotonic() - t1 < dur:
                yield 0.0, math.copysign(p.spin_slow, e)
            yield from self.pause(0.35)
            h2 = self.heading()
            if h2 is None:
                break
            moved = abs(wrap(h2 - hh))
            if moved > 0.5:
                self.pulse_dps = clamp(0.5 * self.pulse_dps + 0.5 * moved / dur, 10.0, 400.0)
        hh = self.heading()
        if log and hh is not None:
            self.get_logger().info(f'  轉彎：目標 {target:+.1f}°，現在 {hh:+.1f}°（差 {wrap(hh - target):+.1f}°），'
                                   f'{time.monotonic() - t0:.1f}s（補角度脈衝 {self.pulse_dps:.0f}°/s）')
        yield from self.pause(p.settle_s)

    def until_gap(self):
        p = self.p
        st = {'seen': None, 'armed': False, 'open': None}

        def check():
            now = time.monotonic()
            far = p.wall_dist + p.gap_open
            r, q = self.median('right'), self.median('rear')
            near = any(v is not None and p.min_valid <= v <= far for v in (r, q))
            if near:
                st['open'] = None
                st['seen'] = st['seen'] or now
                if now - st['seen'] >= p.gap_arm_s and not st['armed']:
                    st['armed'] = True
                    self.get_logger().info('  看到西牆了，開始找入口缺口')
                return None
            st['seen'] = None
            if not st['armed']:
                return None
            st['open'] = st['open'] or now
            if now - st['open'] >= p.gap_confirm_s:
                return f'右前、右後連續 {p.gap_confirm_s:.1f}s 都看不到牆（入口缺口）'
            return None
        return check

    def drive_to_gap(self):
        p = self.p
        reason = yield from self.drive_wall(p.front_stop, until=self.until_gap())
        if reason == 'front':
            raise Abort('沿西牆走到南牆了，沒找到入口缺口')
        wall = self.wall_ref
        if p.gap_extra_s > 0:
            t0 = time.monotonic()
            yield from self.drive_straight(False, lambda: '多走 gap_extra_s' if time.monotonic() - t0 >= p.gap_extra_s
                                           else None, wall)
        else:
            self.brake()
            yield from self.pause(p.settle_s)
        self.seg_heading = wall

    def right_near(self):
        """右前或右後（中位數）在 min_valid～west_find 之間 → 那個讀數，不然 None。"""
        p = self.p
        r, q = self.median('right'), self.median('rear')
        if q is not None:
            q -= p.rear_offset
        near = [v for v in (r, q) if v is not None and p.min_valid <= v <= p.west_find]
        return min(near) if near else None

    def step_west_wall(self):
        """第 4 步：右轉完旁邊是入口缺口（右側都 > west_find）→ 先照 IMU 直走往南，看到西牆才沿牆。"""
        p = self.p
        hold = self.seg_heading if (self.seg_heading is not None and self.imu_ok()) else self.heading()
        if p.west_gap and self.right_near() is None and hold is not None:
            r, q = self.median('right'), self.median('rear')
            fmt = lambda v: '沒回波' if v is None else f'{v:.0f}'
            self.get_logger().info(f'  右側 > {p.west_find:.0f} cm（右前 {fmt(r)}、右後 {fmt(q)}）= 缺口，'
                                   f'先照 IMU 直走往南找西牆')
            st = {'since': None}
            brake_at = p.front_stop + p.brake_lead

            def until():
                now = time.monotonic()
                d = self.right_near()
                if d is None:
                    st['since'] = None
                else:
                    st['since'] = st['since'] or now
                    if now - st['since'] >= p.west_find_s:
                        return f'右側 {d:.1f} cm ≤ {p.west_find:.0f}：看到西牆，開始沿牆'
                if self.guard_hit is not None or self.front_hit(brake_at) is not None:
                    return '前方到停車距離了（還沒看到西牆）'
                return None

            # drive_straight 開頭會 arm_guard(0)，所以前方停車靠 until 裡的 front_hit；之後 drive_wall 會重新設 W
            yield from self.drive_straight(False, until, hold, stop=False)
            self.seg_heading = hold  # 沿牆的牆方向 = 右轉的目標航向
        yield from self.drive_wall(p.front_stop)

    def step_go(self):
        p = self.p
        self.hold_heading = self.heading()
        f0, t0 = self.median('front'), time.monotonic()
        n = int(p.go_confirm_n)
        if f0 is not None:
            self.get_logger().info(f'  出發時前方 {f0:.1f} cm')

        def until():
            if not self.front_reach(p.go_stop_front, True, n):
                return None
            last = self.distinct('front', 0.12 * n + 0.3)[-n:]
            if max(last) - min(last) > p.go_spread:
                return None  # 幾筆差太多 = 跳值
            if f0 is not None and min(last) < f0 - p.go_vmax * (time.monotonic() - t0):
                return None  # 不可能走那麼快 = 假讀數
            return f'前方 {last[-1]:.1f} cm < {p.go_stop_front:.1f}（連 {n} 筆，差 ≤ {p.go_spread:.0f}）'

        yield from self.drive_straight(False, until, self.hold_heading, line=True)
        if self.line_d0 is not None and self.line_last is not None:
            self.get_logger().info(f'  離右牆 {self.line_last:.1f} cm（出發 {self.line_d0:.1f}）')
        yield from self.spin_in_place(p.go_spin_deg)

    def spin_in_place(self, deg):
        """原地左轉 deg 度（每次最多 180°）；IMU 能用時每段目標都從 hold_heading 算，轉完回到原本的航向。"""
        if deg <= 0:
            return
        self.get_logger().info(f'  原地左轉 {deg:.0f}°')
        done = 0.0
        while done < deg - 1.0:
            seg = min(180.0, deg - done)
            base = self.hold_heading if self.imu_ok() and self.hold_heading is not None else None
            if base is not None:
                base = wrap(base + done)
            yield from self.turn(seg, base=base)
            done += seg

    def step_back(self):
        p = self.p
        hold = self.hold_heading if self.hold_heading is not None else self.heading()
        self.hold_heading = hold
        th = p.back_stop_front - p.brake_lead - p.confirm_lead
        # 時間上限（12-10 使用者）：遠距離前方讀數常是假的近距離，「連 2 筆 > th」可能一直不成立 → 退出入口
        f0 = self.median('front')
        if p.back_cm_s <= 0:
            cap = p.back_max_s
            how = '固定 back_max_s（back_cm_s 0）'
        elif f0 is not None and f0 < p.back_stop_front:
            cap = max(1.0, (p.back_stop_front - f0) / p.back_cm_s)
            how = f'（{p.back_stop_front:.0f} − {f0:.0f}）÷ {p.back_cm_s:.0f} cm/s'
        else:
            cap = p.back_max_s
            how = '前方沒有可用讀數，用 back_max_s'
        if p.back_max_s > 0:
            cap = min(cap, p.back_max_s)
        if cap <= 0:
            cap = float('inf')  # back_cm_s、back_max_s 都 0 = 不限時間
        self.get_logger().info(f'  倒退到前方 {p.back_stop_front:.0f} cm（{th:.0f} 就煞車），最多 {cap:.1f}s {how}')
        t0 = time.monotonic()

        def until():
            el = time.monotonic() - t0
            if el >= cap:
                return f'時間到（{cap:.1f}s），前方讀數還沒到 {th:.0f}'
            if f0 is None:
                return self.front_reach(th, False, 2)
            # 12-10 20:29：3.0 s 時讀到 254、328（真的約 190）就停 → 只退了 100 cm。
            # 比「出發時前方 + back_plaus_cm_s × 秒 + back_plaus_pad」還遠 = 退不了那麼快 = 假讀數，不算
            lim = f0 + p.back_plaus_cm_s * el + p.back_plaus_pad
            last = [v for v in self.distinct('front', 0.54) if v is not None and v <= lim][-2:]
            if len(last) == 2 and all(v > th for v in last):
                return f'前方 {last[-1]:.1f} cm > {th:.0f}（連 2 筆，{el:.1f}s，可信上限 {lim:.0f}）'
            return None
        yield from self.drive_straight(True, until, hold, line=True)
        if self.line_d0 is not None and self.line_last is not None:
            self.get_logger().info(f'  離右牆 {self.line_last:.1f} cm（出發 {self.line_d0:.1f}）')

    def step_exit(self):
        p = self.p
        t0 = time.monotonic()
        hold = self.seg_heading if self.seg_heading is not None else self.heading()

        def until():
            if time.monotonic() - t0 >= p.exit_s:
                return f'時間到（{p.exit_s:.0f}s）'
            f = self.cur('front')
            return f'前方 {f:.0f} cm，提早停' if f is not None and f <= p.f_exit else None
        yield from self.drive_straight(False, until, hold)

    def left_turn(self):
        yield from self.turn(90.0, base=self.wall_ref if self.imu_ok() else None)

    def corner_turn(self):
        """轉角（結果都 = 左轉 90°）。紅圈那個轉角（風扇因紅圈關著，或正看到紅圈）只左轉 90°。
        scrub（12-09 使用者）：慢速倒退、前進 corner_scrub_n 次 → 慢速左轉 90° → 慢速前進、倒退 corner_scrub_n 次
        sweep：左轉 90° → 前進 corner_fwd_s → 左轉 90° → 前進 corner_fwd_s → 右轉 90° → 倒退 corner_back_s"""
        p = self.p
        style = p.corner_style
        if style not in ('wedge', 'scrub', 'sweep', 'right_first', 'left'):
            self.get_logger().warn(f'  corner_style {style!r} 不認得，當 wedge')
            style = 'wedge'
        if style == 'left' or self.fan_hold is not None or self.vision_near:
            if style != 'left':
                self.get_logger().info('  紅圈的轉角：只左轉 90°')
            yield from self.left_turn()
            return
        if style == 'right_first':
            ok = self.imu_ok()
            yield from self.turn(-90.0, base=self.wall_ref if ok else None)
            yield from self.turn(180.0, base=self.seg_heading if ok and self.imu_ok() else None)
            return
        if style == 'wedge':
            yield from self.corner_wedge()
            return
        if style == 'scrub':
            n, t, v = int(p.corner_scrub_n), p.corner_scrub_s, p.corner_lin
            hold = self.wall_ref if self.imu_ok() else None  # 前牆前面：車頭照沿牆的牆方向
            for _ in range(n):
                yield from self.corner_move(True, t, v, hold)
                yield from self.corner_move(False, t, v, hold)
            yield from self.turn(90.0, base=self.wall_ref if self.imu_ok() else None, speed=p.corner_spin)
            for _ in range(n):
                yield from self.corner_move(False, t, v)
                yield from self.corner_move(True, t, v)
            return
        yield from self.left_turn()
        yield from self.corner_move(False, p.corner_fwd_s)
        yield from self.turn(90.0, base=self.seg_heading if self.imu_ok() else None)
        yield from self.corner_move(False, p.corner_fwd_s)
        yield from self.turn(-90.0, base=self.seg_heading if self.imu_ok() else None)
        yield from self.corner_move(True, p.corner_back_s)

    def corner_wedge(self):
        """wedge 轉角（12-09 使用者）。進來時已經在前方 ≈ front_stop 停好。"""
        p = self.p
        ok = self.imu_ok()
        wall = self.wall_ref if ok else None  # 沿牆時牆的方向
        yield from self.corner_to(True, p.corner_back_to, wall)
        yield from self.corner_to(False, p.corner_fwd_to, wall)
        yield from self.turn(-p.corner_right_deg, base=wall, speed=p.corner_spin)
        diag = self.seg_heading if ok and self.imu_ok() else None
        # 12-10 使用者：前後一律先退再進（拿掉右轉後先前進到 front_stop 那段）
        yield from self.corner_to(True, p.corner_back_to, diag, min_back=p.corner_min_back_s)  # 12-11 使用者：一律至少退一點
        yield from self.corner_to(False, p.corner_diag_fwd_to, diag)  # 斜向停在前方 corner_diag_fwd_to（12-10 使用者 30，12-11 → 15 → 20）
        # 左轉 corner_right_deg + 90：目標從右轉的目標算 = 牆的方向 + 90（下一段沿牆的方向）
        yield from self.turn(p.corner_right_deg + 90.0, base=diag, speed=p.corner_spin)
        if p.corner_wiggle <= 0:  # 12-10 使用者：左轉完不再後退、前進，直接進下一步沿牆
            return
        hold = self.seg_heading if self.imu_ok() else None
        f0 = self.median('front')
        if f0 is None:
            if p.corner_move_max_s <= 0:
                self.get_logger().info('  前方沒有讀數，不知道走了幾 cm：後前 15 cm 這段不做')
                return
            self.get_logger().info('  前方沒有讀數：後前 15 cm 改成各走 corner_move_max_s 的一半')
        # 12-10 使用者：先倒退再前進
        yield from self.corner_to(True, None if f0 is None else f0 + p.corner_wiggle, hold, half=f0 is None)
        yield from self.corner_to(False, f0, hold, half=f0 is None)

    def corner_front(self):
        """wedge 每段開始前的前方讀數：最近 2 筆不同的讀數都有回波、彼此差 < corner_agree 才回傳（後面那筆）。
        讀數一直沒變（只有 1 筆不同的）也不算：12-11 15:44 斜打時卡在假的 30.2 不動 0.7 s。
        等 corner_settle_s 還對不上 → None（不確定）。停著的時候真的讀數通常也會差個 0.1–0.5 cm，所以平常很快就過。"""
        p = self.p
        t0 = time.monotonic()
        while True:
            seq = self.distinct('front', 0.6)
            if (len(seq) >= 2 and seq[-1] is not None and seq[-2] is not None
                    and abs(seq[-1] - seq[-2]) < p.corner_agree):
                return seq[-1]
            if time.monotonic() - t0 >= p.corner_settle_s:
                shown = '、'.join('沒回波' if v is None else f'{v:.1f}' for v in seq[-3:]) or '沒資料'
                self.get_logger().info(f'  前方讀數對不上（最近：{shown}），當成不確定')
                return None
            yield 0.0, 0.0

    def corner_to(self, back, target, hold, half=False, min_back=0.0):
        """wedge 的一段：慢速前進到前方 ≤ target（倒退到 ≥ target），提早 corner_lead 停；最多 corner_move_max_s 秒。
        target None = 只照時間（corner_move_max_s 要 > 0）。corner_move_max_s 0 = 不限時間（只剩 step_timeout_s）。hold = 保持的航向（None = 不保持）。seg_heading 不動。"""
        p = self.p
        cap = p.corner_move_max_s * (0.5 if half else 1.0)
        # 12-09 左轉完前方在 52 ↔ 148 跳，單筆會誤判「已經到了」→ 中位數；12-11 中位數也會被卡住的假讀數騙 → 要 2 筆對得上
        f = (yield from self.corner_front()) if target is not None else self.median('front')
        t0 = time.monotonic()
        if target is not None and f is None and not back:
            self.get_logger().info(f'  前進到前方 {target:.0f} cm：前方讀數不確定，這段不走（不往牆開）')
            return
        if target is not None and f is not None and (f >= target if back else f <= target):
            if back and min_back > 0:
                self.get_logger().info(f'  前方 {f:.1f} cm 已經≥ {target:.0f}，照樣倒退 {min_back:.1f}s')
                yield from self.drive_straight(True, lambda: f'倒退 {min_back:.1f}s' if time.monotonic() - t0 >= min_back else None,
                                               hold, speed=p.corner_lin)
                return
            self.get_logger().info(f'  前方 {f:.1f} cm 已經{"≥" if back else "≤"} {target:.0f}，這段不走')
            return
        # 提早停的距離最多是「要走的距離」的一半：短的一段還沒加速起來、滑得少；
        # 12-09 corner_lead 10 時右轉完前方 18 cm，一開始就 ≤ 15 + 10 → 斜向那段完全沒走
        lead = p.corner_lead if (target is None or f is None) else min(p.corner_lead, 0.5 * abs(f - target))
        self.get_logger().info(f'  {"倒退" if back else "前進"}到前方 {"?" if target is None else f"{target:.0f}"} cm'
                               f'（現在 {("不確定" if target is not None else "沒回波") if f is None else f"{f:.1f}"}，提早 {lead:.1f}）')

        def until():
            if cap > 0 and time.monotonic() - t0 >= cap:
                return f'{cap:.1f}s 到了還沒到目標'
            if back and time.monotonic() - t0 < min_back:
                return None
            if not back and self.guard_hit is not None:
                return 'Arduino 前方急煞'
            if target is None:
                return None
            if back:
                return self.front_reach(target - lead, False, 2)
            hit = self.front_hit(target + lead)
            return None if hit is None else f'前方 {hit:.1f} cm'
        if not back:
            self.arm_guard(max(0.0, min(p.front_stop, target if target is not None else p.front_stop) - 3.0))
        yield from self.drive_straight(back, until, hold, speed=p.corner_lin, guard=not back)

    def corner_move(self, back, secs, speed=None, hold=None):
        """轉角裡的直線：照 hold（預設 = 上一個轉彎的目標航向）走 secs 秒；前進時前方到停車距離就提早停。
        seg_heading 不動（之後沿牆要用）。speed = 慢速（停車距離不再多抓 brake_lead）"""
        p = self.p
        if secs <= 0:
            return
        if hold is None:
            hold = self.seg_heading if (self.seg_heading is not None and self.imu_ok()) else self.heading()
        brake_at = p.front_stop + (0.0 if speed is not None else p.brake_lead)
        t0 = time.monotonic()

        def until():
            if time.monotonic() - t0 >= secs:
                return f'{"倒退" if back else "前進"} {secs:.1f}s'
            if not back and (self.guard_hit is not None or self.front_hit(brake_at) is not None):
                return '前方到停車距離，提早停'
            return None
        yield from self.drive_straight(back, until, hold, speed=speed)

    def calib_rear(self):
        diffs = []
        t0 = time.monotonic()
        while time.monotonic() - t0 < 3.0:
            r, q = self.cur('right'), self.cur('rear')
            if r is not None and q is not None:
                diffs.append(q - r)
            yield 0.0, 0.0
        if len(diffs) < 10:
            raise Abort('右前或右後讀不到')
        diffs.sort()
        med = diffs[len(diffs) // 2]
        self.stop_note = f'右後 − 右前 = {med:+.1f} cm（mission.yaml 的 rear_offset 設成這個，現在是 {self.p.rear_offset:+.1f}）'
        self.get_logger().info(self.stop_note)

    # ---------- 路線 ----------
    def route(self):
        p = self.p
        wall = lambda: self.drive_wall(p.front_stop)
        return [
            ('朝東吸中間', self.step_go),
            ('倒退', self.step_back),
            ('右轉朝南', lambda: self.turn(-90.0, base=self.hold_heading)),
            ('沿西牆往南', self.step_west_wall),
            ('轉角：慢速前後嚕、左轉 90°、再前後嚕，朝東（第 1 次）', self.corner_turn),
            ('沿南牆往東', wall),
            ('轉角：慢速前後嚕、左轉 90°、再前後嚕，朝北（第 2 次）', self.corner_turn),
            ('沿東牆往北', wall),
            ('轉角：慢速前後嚕、左轉 90°、再前後嚕，朝西（第 3 次）', self.corner_turn),
            ('沿北牆往西', wall),
            ('轉角：慢速前後嚕、左轉 90°、再前後嚕，朝南（第 4 次）', self.corner_turn),
            ('沿西牆往南找入口', self.drive_to_gap),
            ('右轉朝西（對準入口）', lambda: self.turn(-90.0, base=self.seg_heading)),
            ('朝西出場', self.step_exit),
        ]

    def run(self, first, steps):
        for i, (name, make) in enumerate(steps, 1):
            if i < first or i > self.last:
                continue
            self.step = (i, len(steps), name)
            self.get_logger().info(f'第 {i}/{len(steps)} 步：{name}（{time.monotonic() - self.t_start:.1f}s）')
            self.write_state(force=True)
            yield from make()
            if '轉' in name and self.fan_hold == 'turn':  # 路線上的 90° 轉彎（不含沿牆中途修正）
                self.fan_hold = 'front'
                self.fan_hits = 0
                self.get_logger().info(f'  轉完了，前方 ≤ {self.p.red_fan_front:.0f} cm 才開風扇')

    # ---------- 主迴圈 ----------
    def begin(self, first, last, steps=None, fan=True):
        steps = steps or self.route()
        n = len(steps)
        if not 1 <= first <= n or (last is not None and not first <= last <= n):
            self.get_logger().warn(f'沒有第 {first}～{last or n} 步（1~{n}）')
            return
        self.last = last or n
        missing = [k for k in SENSORS if not self.us[k]]
        if missing and self.pending is None:
            # bridge 剛連上 Arduino 時前 0.5 秒左右還沒有 D，先等最多 5 秒，不要直接拒絕
            self.pending = ((first, last, steps, fan), time.monotonic() + 5.0)
            self.get_logger().info(f'等超音波資料：{missing}（最多 5 秒）')
            self.set_state(f'waiting 等超音波資料 {missing}')
            return
        self.pending = None
        if missing:
            self.get_logger().warn(f'還沒收到超音波資料：{missing}（bridge 沒連上 Arduino？）')
            self.set_state(f'stopped 沒有超音波資料 {missing}')
            return
        if not self.imu_ok():
            self.get_logger().warn('IMU 不能用（/imu/status 不是 0 或沒資料）：轉彎改照時間、沿牆只用兩顆超音波')
        self.reset_run_state()
        self.get_logger().info(f'開始（第 {first}～{self.last} 步）')
        self.t_start = time.monotonic()
        self.fan = fan
        if fan and self.vision_near:  # 一開始就看到紅圈
            self.fan_hold = 'turn'
            self.pub_vac.publish(Bool(data=False))
        elif fan:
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
            self.trace.write('t,step,front,right,rear,side,src,wall_d,rel,pair,want,lin,ang,yaw,yaw_rate,diag\n')
        except OSError as e:
            self.get_logger().warn(f'trace 檔開不了：{e}')

    def log_trace(self, now, lin, ang):
        if self.trace is None:
            return
        f = lambda v: '' if v is None else f'{v:.1f}'
        side, src = self.side()
        d = self.dbg
        self.trace.write(
            f'{now - self.t_start:.2f},{self.step[0]},{f(self.cur("front"))},{f(self.cur("right"))},'
            f'{f(self.cur("rear"))},{f(side)},{int(src == "rear")},{f(d.get("wall_d"))},{f(d.get("rel"))},'
            f'{f(d.get("pair"))},{f(d.get("want"))},{lin:.3f},{ang:.3f},'
            f'{"" if self.heading() is None else f"{self.heading():.2f}"},{self.yaw_rate:.1f},{self.diag_state}\n')

    def finish(self, state):
        self.gen = None
        self.pub_cmd.publish(Twist())
        self.arm_guard(0.0)
        if self.p.fan_off_at_end and getattr(self, 'fan', True):
            self.pub_vac.publish(Bool(data=False))
        if self.prev_accel is not None:
            self.pub_accel.publish(UInt16(data=self.prev_accel))
        if self.trace is not None:
            self.trace.close()
            self.trace = None
            try:
                d = os.path.join(os.path.dirname(self.p.trace_file), 'traces')
                os.makedirs(d, exist_ok=True)
                shutil.copy(self.p.trace_file, os.path.join(d, time.strftime('mission_trace_%Y%m%d-%H%M%S.csv')))
            except OSError:
                pass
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
        if self.pending is not None and self.gen is None:
            args, deadline = self.pending
            if all(self.us[k] for k in SENSORS) or time.monotonic() > deadline:
                self.begin(*args)
        if self.gen is None:
            return
        now = time.monotonic()
        stale = [k for k in SENSORS if not self.us[k] or now - self.us[k][-1][0] > self.p.sensor_timeout_s]
        if self.mcu_status == 255:
            return self.finish('stopped Arduino 斷線')
        if stale:
            # 12-06 第 12 步 Arduino 看門狗重開（馬達用力時），資料斷 0.7 秒左右又回來：
            # 先停車等，不要整趟放棄；步驟的 generator 暫停不往下跑
            if self.lost_since is None:
                self.lost_since = now
                self.get_logger().warn(f'  超音波沒有資料 {stale}，停車等恢復（最多 {self.p.sensor_lost_s:.0f}s）')
            if now - self.lost_since > self.p.sensor_lost_s:
                return self.finish(f'stopped 超音波沒有資料 {stale}')
            self.pub_cmd.publish(Twist())
            self.log_trace(now, 0.0, 0.0)
            self.write_state()
            return
        if self.lost_since is not None:
            self.get_logger().info(f'  超音波恢復（斷了 {now - self.lost_since:.1f}s），繼續')
            self.lost_since = None
            if self.guard_cm > 0 and self.guard_hit is None:
                self.pub_guard.publish(Float32(data=float(self.guard_cm)))
        try:
            lin, ang = next(self.gen)
        except StopIteration:
            note = f' {self.stop_note}' if self.stop_note else ''
            return self.finish(f'done {now - self.t_start:.1f}s{note}')
        except Abort as e:
            return self.finish(f'stopped {e}')
        except Exception as e:  # 程式錯誤也要停車
            self.get_logger().error(traceback.format_exc())
            return self.finish(f'stopped 程式錯誤 {type(e).__name__}: {e}')
        msg = Twist()
        msg.linear.x = float(lin)
        msg.angular.z = float(ang)
        self.pub_cmd.publish(msg)
        self.log_trace(now, lin, ang)
        # 網頁關掉時 teleop 會關風扇，這裡定期補開；紅圈關風扇中不補開
        self.fan_hold_update()
        if self.fan and self.fan_hold is None and now - self.last_fan > 2.0:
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
