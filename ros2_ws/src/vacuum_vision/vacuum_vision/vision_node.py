"""紅色圓形標的（直徑 20 cm 直立看板）辨識：估距離，夠近就關風扇。

辨識演算法沿用專案根目錄的 red_dot_switch.py（複製在 red_dot.py）：HSV 紅色遮罩 → 橢圓擬合 → 形狀/顏色過濾。
不同的地方：
  - 畫面從 MediaMTX 的 RTSP（rtsp://127.0.0.1:8554/cam）讀，不直接開攝影機（不然串流會斷）。
  - 「夠近」改用距離判斷：標的直徑已知（target_cm），針孔模型 距離 = f × 直徑 / 畫面上的直徑（px），
    f = (畫面寬/2) / tan(水平視角/2)。cam_offset_cm = 相機在車頭後面多少 cm（回報的是車頭到看板的距離）。
  - 紅圈太近會超出畫面（C310 水平視角約 50°，相機離看板 ≈ 21 cm 時直徑就等於畫面寬）。被畫面邊緣切到的區塊
    形狀檢查不可靠，改用它看得到的寬/高當「直徑下限」→ 得到「距離上限」；上限 ≤ trigger_cm，或切到的紅色區塊
    佔畫面 ≥ clip_near_area（0.72 ≈ 正對 22 cm、斜一點 20 cm，合成圖量的），都算夠近。
  - 最近 confirm_window 幀有 confirm_hits 幀夠近 → /vacuum/cmd false（關風扇），存一張標註圖到 log/vision/。
    連續 release_sec 秒沒有夠近 → 如果風扇是這個節點關的，而且 restore_fan 為 true，再打開。

發布：
  /vision/red   std_msgs/String  JSON，約 10 Hz：
                {"st": "none|far|near|nostream", "d": 距離 cm 或 null, "le": 距離是不是上限（被畫面切到）,
                 "x": 水平位置 -1(左)..1(右) 或 null, "fps": 處理幀率, "off": 風扇是不是被這個節點關掉的}
  /vision/near  std_msgs/Bool    確認夠近（latched）
訂閱：/vacuum/state（風扇實際狀態，決定要不要恢復）
"""
import json
import math
import os
import threading
import time
import collections

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import Bool, String

from .red_dot import Params, analyze, draw_result

LOG_DIR = '/ws/log/vision'


class Grabber(threading.Thread):
    """一直讀 RTSP，只留最新一幀（處理比較慢時不會越積越多延遲）。斷線自動重連。"""

    def __init__(self, url, logger):
        super().__init__(daemon=True)
        self.url, self.log = url, logger
        self.lock = threading.Lock()
        self.frame, self.seq, self.t = None, 0, 0.0
        self.alive = False

    def run(self):
        os.environ.setdefault('OPENCV_FFMPEG_CAPTURE_OPTIONS', 'rtsp_transport;tcp')
        warned = False
        while True:
            if self.url.startswith('/dev/'):  # 測試用：串流沒開時直接開攝影機（容器要 --device）
                cap = cv2.VideoCapture(self.url, cv2.CAP_V4L2)
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            else:
                cap = cv2.VideoCapture(self.url, cv2.CAP_FFMPEG)
            if not cap.isOpened():
                if not warned:
                    self.log.warn(f'打不開串流 {self.url}（串流沒開？menu.sh 按 1），每 2 秒重試')
                    warned = True
                self.alive = False
                time.sleep(2.0)
                continue
            self.log.info(f'串流已連上 {self.url}')
            warned = False
            while True:
                ok, f = cap.read()
                if not ok or f is None:
                    break
                with self.lock:
                    self.frame, self.seq, self.t = f, self.seq + 1, time.monotonic()
                self.alive = True
            cap.release()
            self.alive = False
            self.log.warn('串流斷了，重新連線')
            time.sleep(1.0)

    def latest(self):
        with self.lock:
            return self.frame, self.seq, self.t


class Vision(Node):
    def __init__(self):
        super().__init__('vision')
        P = self.declare_parameter
        # 正式一律讀串流；url:=/dev/video0 只在串流關著時測試用（會搶走攝影機）
        self.url = P('url', 'rtsp://127.0.0.1:8554/cam').value
        self.target_cm = P('target_cm', 20.0).value         # 紅圈直徑
        self.hfov_deg = P('hfov_deg', 50.0).value           # C310 640x480 水平視角約 50°（跟網頁吸嘴線的 fov 一樣）
        self.cam_offset_cm = P('cam_offset_cm', 0.0).value  # 相機在車頭後面幾 cm（還沒量）
        self.trigger_cm = P('trigger_cm', 75.0).value       # 網頁「紅圈」讀數 ≤ 這個距離 → 關風扇（12-06 使用者：45 → 60 → 75）
        self.clip_near_area = P('clip_near_area', 0.72).value
        self.clip_min_area = P('clip_min_area', 0.02).value  # 被切到的區塊至少佔畫面多少才拿來估距離
        self.confirm_window = P('confirm_window', 5).value
        self.confirm_hits = P('confirm_hits', 3).value
        self.release_sec = P('release_sec', 3.0).value
        self.fan_off = P('fan_off', True).value             # false = 只辨識不關風扇
        self.restore_fan = P('restore_fan', True).value     # 紅圈離開後把風扇開回來（只在是本節點關掉的時候）
        self.save_snap = P('save_snapshots', True).value
        self.max_fps = P('max_fps', 10.0).value             # 每秒最多處理幾幀（串流 30 幀全做會吃滿 CPU，拖慢 bridge）
        self.p = Params()
        self.p.s_min = P('s_min', self.p.s_min).value
        self.p.v_min = P('v_min', self.p.v_min).value
        self.p.min_mean_s = P('min_mean_s', self.p.min_mean_s).value

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_red = self.create_publisher(String, 'vision/red', 10)
        self.pub_near = self.create_publisher(Bool, 'vision/near', latched)
        self.pub_vac = self.create_publisher(Bool, 'vacuum/cmd', 10)
        self.vac_state = None
        self.create_subscription(Bool, 'vacuum/state', lambda m: setattr(self, 'vac_state', m.data), latched)
        # 自走中風扇何時開回來由自走決定（轉完 90° 後前方 ≤ 240 cm），這裡不要 3 秒後自己開
        self.mission_running = False
        self.create_subscription(String, 'mission/state',
                                 lambda m: setattr(self, 'mission_running', m.data.startswith('running')), latched)
        self.pub_near.publish(Bool(data=False))

        self.hist = collections.deque(maxlen=self.confirm_window)
        self.tripped = False
        self.we_turned_off = False
        self.last_near = 0.0
        self.last_info = 0.0
        self.last_latest = 0.0
        self.last_proc = 0.0

        if self.save_snap:
            os.makedirs(LOG_DIR, exist_ok=True)
        self.grab = Grabber(self.url, self.get_logger())
        self.grab.start()
        threading.Thread(target=self.loop, daemon=True).start()
        self.get_logger().info(
            f'紅圈辨識：直徑 {self.target_cm} cm、視角 {self.hfov_deg}°、相機在車頭後 {self.cam_offset_cm} cm，'
            f'≤ {self.trigger_cm} cm 關風扇（fan_off={self.fan_off}）')

    # ------------------------------------------------------------------
    def measure(self, frame):
        """回傳 (res, 狀態, 距離 cm 或 None, 是否為上限, 水平位置)。"""
        res = analyze(frame, self.p)
        H, W = frame.shape[:2]
        f_px = (W / 2) / math.tan(math.radians(self.hfov_deg) / 2)

        def dist(diam_px):
            return f_px * self.target_cm / max(1.0, diam_px) - self.cam_offset_cm

        best = None  # (距離, 是上限, 夠近, x)
        for d in res.cands:
            x, y, bw, bh = d.bbox
            m = 2.0
            clipped = x <= m or y <= m or x + bw >= W - m or y + bh >= H - m
            xn = (d.center[0] / W) * 2 - 1
            if d.ok and not clipped:
                dd = dist(d.size * W)
                cand = (dd, False, dd <= self.trigger_cm, xn)
            elif clipped and d.area_ratio >= self.clip_min_area and \
                    not set(filter(None, d.reason.split(','))) & {'pale', 'dark', 'hollow'}:
                # 形狀被邊緣切壞了，只信顏色；看得到的寬/高 ≤ 真正直徑 → 算出來的是距離上限
                dd = dist(max(bw, bh, d.size * W if d.ok else 0.0))
                cand = (dd, True, dd <= self.trigger_cm or d.area_ratio >= self.clip_near_area, xn)
            else:
                continue
            if best is None or cand[0] < best[0]:
                best = cand
        if best is None:
            return res, 'none', None, False, None
        return res, ('near' if best[2] else 'far'), best[0], best[1], best[3]

    def loop(self):
        seen, n, t_fps, fps = 0, 0, time.monotonic(), 0.0
        while rclpy.ok():
            frame, seq, t = self.grab.latest()
            now = time.monotonic()
            if frame is None or seq == seen or now - t > 1.0:
                if now - self.last_info > 0.5 and (frame is None or now - t > 1.0):
                    self.publish('nostream', None, False, None, 0.0)
                time.sleep(0.01)
                continue
            if self.max_fps > 0 and now - self.last_proc < 1.0 / self.max_fps:
                time.sleep(0.01)
                continue
            self.last_proc = now
            seen = seq
            res, st, d, le, xn = self.measure(frame)
            self.update_trigger(st == 'near', now, frame, res, d, le)
            n += 1
            if now - t_fps >= 1.0:
                fps, n, t_fps = n / (now - t_fps), 0, now
            if now - self.last_info >= 0.1:
                self.publish(st, d, le, xn, fps)
            if self.save_snap and now - self.last_latest >= 1.0:
                self.last_latest = now
                self.snapshot(frame, res, d, le, 'latest.jpg')

    def update_trigger(self, near, now, frame, res, d, le):
        self.hist.append(near)
        if near:
            self.last_near = now
        if not self.tripped and sum(self.hist) >= self.confirm_hits:
            self.tripped = True
            self.pub_near.publish(Bool(data=True))
            txt = ('≤ ' if le else '') + (f'{d:.0f} cm' if d is not None else '?')
            msg = f'紅圈夠近（{txt}）'
            if self.fan_off and self.vac_state is not False:
                self.pub_vac.publish(Bool(data=False))
                self.we_turned_off = True
                msg += ' → 關風扇'
            self.get_logger().info(msg)
            if self.save_snap:
                self.snapshot(frame, res, d, le, time.strftime('near_%m%d_%H%M%S.jpg'))
        elif self.tripped and now - self.last_near > self.release_sec:
            self.tripped = False
            self.hist.clear()
            self.pub_near.publish(Bool(data=False))
            msg = f'紅圈離開 {self.release_sec:.0f} 秒'
            if self.we_turned_off and self.restore_fan and not self.mission_running:
                self.pub_vac.publish(Bool(data=True))
                msg += ' → 風扇開回來'
            elif self.we_turned_off and self.mission_running:
                msg += '（自走中：轉完 90° 後前方 ≤ 240 cm 才開風扇）'
            self.we_turned_off = False
            self.get_logger().info(msg)

    def publish(self, st, d, le, xn, fps):
        self.last_info = time.monotonic()
        self.pub_red.publish(String(data=json.dumps({
            'st': st, 'd': None if d is None else round(d, 1), 'le': le,
            'x': None if xn is None else round(xn, 2), 'fps': round(fps, 1), 'off': self.we_turned_off})))

    def snapshot(self, frame, res, d, le, name):
        try:
            img = draw_result(frame, res, self.p, banner=False)
            txt = 'no red' if d is None else ('<= ' if le else '') + f'{d:.0f} cm'
            cv2.putText(img, txt, (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 0, 0), 5, cv2.LINE_AA)
            cv2.putText(img, txt, (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 255), 2, cv2.LINE_AA)
            tmp = os.path.join(LOG_DIR, '.tmp.jpg')
            cv2.imwrite(tmp, img)
            os.replace(tmp, os.path.join(LOG_DIR, name))
        except Exception as e:  # 存圖失敗不影響辨識
            self.get_logger().warn(f'存圖失敗：{e}', throttle_duration_sec=10.0)


def main():
    rclpy.init()
    node = Vision()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
