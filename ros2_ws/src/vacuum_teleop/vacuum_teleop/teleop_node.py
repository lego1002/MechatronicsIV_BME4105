"""網頁遙控：http://<Pi的IP>:8080
同一個 port 提供網頁（index.html）和 WebSocket（/ws）。
影像由 MediaMTX（:8889/cam）提供，網頁用 iframe 嵌進來；這裡只處理遙測和控制，
所以控制延遲不會被影像拖慢。

密碼：參數 password（預設讀環境變數 TELEOP_PASSWORD，run.sh 從 ros2_ws/teleop_password 帶進來）。
網頁用 HTTP Basic Auth（帳號隨意，只檢查密碼）；通過後伺服器把這次啟動產生的 token 塞進網頁，
WebSocket 要帶 ?k=<token> 才接受，所以沒密碼的人不能直接連 /ws 控制馬達。密碼留空 = 不檢查。

瀏覽器 -> 伺服器  {"t":"cmd","v":-1~1,"w":-1~1}（自走執行中推搖桿 = 停止自走）   {"t":"mission_stop"}   {"t":"zero"}   {"t":"vacuum","on":bool}   {"t":"ping","id":n}
                  {"t":"accel","ms":n}（加速時間，PWM 0→255 的毫秒數）
                  {"t":"cam","deg":n}（相機搖臂角度 0~180）  {"t":"cam_preset","name":"cruise|paper|red"}
                  {"t":"cam_save","name":...}（把目前角度存成這個模式）
                  {"t":"guide","cfg":{...}}（看紙片模式的吸嘴參考線參數，見 GUIDE）
相機搖臂模式的角度存在 presets_file（預設 /ws/camera_presets.json = ros2_ws/camera_presets.json，不進 git），
啟動時自動轉到「巡航」。
伺服器 -> 瀏覽器  {"t":"tel",...} 25Hz（us = 超音波 {front,right,rear}（前、右前、右後）cm，-1 沒回波、null 沒資料；mis = 自走狀態）           {"t":"pong","id":n}   {"t":"log","msg":...}
"""
import asyncio
import base64
import binascii
import hmac
import json
import math
import os
import secrets
import threading
import time
from http import HTTPStatus

import rclpy
import websockets
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, Float32, Int16, String, UInt8, UInt16
from std_srvs.srv import Trigger


# 相機搖臂預設模式（角度 0~180），網頁上可以改並存檔。實際角度要看搖臂怎麼裝，第一次用請在網頁上校正
CAM_PRESETS = {'cruise': 90, 'paper': 60, 'red': 120}
# 看紙片模式的吸嘴參考線（網頁把地面上兩條平行線投影到畫面上）：
#   w 吸嘴寬度 mm、off 吸嘴中心相對鏡頭的左右偏移 mm（+ = 右）、h 鏡頭離地高度 cm、
#   tilt 搖臂在「看紙片」角度時鏡頭往下的俯角（度）、sign 舵機角度變大時鏡頭往上 = 1 / 往下 = -1、
#   fov 鏡頭水平視角（C310 640x480 約 50 度）
GUIDE = {'w': 20, 'off': 0, 'h': 10, 'tilt': 15, 'sign': 1, 'fov': 50}
GUIDE_RANGE = {'w': (1, 500), 'off': (-300, 300), 'h': (1, 100), 'tilt': (-30, 90), 'sign': (-1, 1), 'fov': (20, 120)}


class Teleop(Node):
    def __init__(self):
        super().__init__('teleop')
        self.web_port = self.declare_parameter('web_port', 8080).value
        self.cmd_timeout = self.declare_parameter('cmd_timeout', 0.3).value
        self.password = self.declare_parameter('password', os.environ.get('TELEOP_PASSWORD', '')).value

        self.presets_file = self.declare_parameter('presets_file', '/ws/camera_presets.json').value
        self.presets = dict(CAM_PRESETS)
        self.guide = dict(GUIDE)
        try:
            with open(self.presets_file) as f:
                saved = json.load(f)
            self.presets.update({k: int(v) for k, v in saved.items() if k in CAM_PRESETS})
            self.set_guide(saved.get('guide', {}), save=False)
        except (OSError, ValueError, TypeError, AttributeError):
            pass
        self.cam_target = self.presets['cruise']
        self.cam_mode = 'cruise'  # 最後選的模式；微調角度不會改變模式（看紙片模式才顯示吸嘴線）

        # cam = 韌體回報的搖臂角度（-1 放鬆、None 未知），camp = 各模式角度
        self.state = {'yaw': 0.0, 'rate': 0.0, 'st': 255, 'rtt': None, 'vac': False, 'acc': None,
                      'cam': None, 'camt': self.cam_target, 'camp': self.presets, 'camm': self.cam_mode,
                      'guide': self.guide, 'us': {'front': None, 'right': None, 'rear': None},
                      'mis': None, 'red': None}
        self.us_time = {k: 0.0 for k in self.state['us']}
        self.logs = []
        self.cmd = (0.0, 0.0)
        self.cmd_time = 0.0
        self.cmd_fresh = False  # 上一輪有沒有在發 cmd_vel（過期時補一個 0，之後就不發，讓自走任務可以用）

        self.create_subscription(Float32, 'imu/yaw', lambda m: self.state.update(yaw=m.data), 10)
        self.create_subscription(Float32, 'imu/yaw_rate', lambda m: self.state.update(rate=m.data), 10)
        # 狀態：Arduino 斷線（255）優先，不然看 Pi 上 imu_node 的 /imu/status（12-05 起 IMU 接 Pi）
        self.mcu_st, self.imu_st = 255, 2
        self.create_subscription(UInt8, 'mcu/status', lambda m: self.on_st(mcu=m.data), 10)
        self.create_subscription(UInt8, 'imu/status', lambda m: self.on_st(imu=m.data),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Float32, 'mcu/rtt_ms', lambda m: self.state.update(rtt=m.data), 10)
        self.create_subscription(String, 'mcu/log', lambda m: self.logs.append(m.data), 10)
        for name in self.state['us']:
            self.create_subscription(Range, f'range/{name}', lambda m, n=name: self.on_range(n, m), 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, 'vacuum/state', lambda m: self.state.update(vac=m.data), latched)
        self.create_subscription(UInt16, 'motor/accel_state', lambda m: self.state.update(acc=m.data), latched)
        self.create_subscription(String, 'mission/state', lambda m: self.state.update(mis=m.data), latched)
        self.create_subscription(String, 'vision/red', self.on_red, 10)
        self.pub_mission = self.create_publisher(String, 'mission/cmd', 10)
        self.pub_accel = self.create_publisher(UInt16, 'motor/accel_ms', 10)
        self.create_subscription(Int16, 'camera/tilt', lambda m: self.state.update(cam=m.data), latched)
        self.pub_cam = self.create_publisher(Int16, 'camera/tilt_cmd', 10)
        # 啟動時轉到巡航角度（等 1 秒讓 bridge 的訂閱連上；bridge 會記住，Nano 重開後自動補送）
        self.cam_init_timer = self.create_timer(1.0, self.cam_init)
        self.pub_cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.pub_vacuum = self.create_publisher(Bool, 'vacuum/cmd', 10)
        self.zero_client = self.create_client(Trigger, 'imu/zero')
        self.create_timer(0.05, self.publish_cmd)

    def on_st(self, mcu=None, imu=None):
        if mcu is not None:
            self.mcu_st = mcu
        if imu is not None:
            self.imu_st = imu
        self.state['st'] = 255 if self.mcu_st == 255 else self.imu_st

    def on_range(self, name, m):
        # 網頁收到的是 cm；-1 = 沒回波（太遠、沒接），None = 沒有資料
        self.state['us'][name] = -1 if math.isinf(m.range) or math.isnan(m.range) else round(m.range * 100, 1)
        self.us_time[name] = time.monotonic()

    def on_red(self, m):
        # vacuum_vision 的 JSON（st/d/le/x/fps/off），原樣轉給網頁
        try:
            self.state['red'] = json.loads(m.data)
        except ValueError:
            pass

    def mission_running(self):
        return (self.state['mis'] or '').startswith('running')

    def stop_mission(self):
        if self.mission_running():
            self.pub_mission.publish(String(data='stop'))
            self.logs.append('網頁：停止自走')

    def set_cmd(self, v, w):
        self.cmd = (max(-1.0, min(1.0, float(v))), max(-1.0, min(1.0, float(w))))
        self.cmd_time = time.monotonic()
        if self.cmd != (0.0, 0.0):
            self.stop_mission()  # 有人在網頁上開車：自走讓位

    def publish_cmd(self):
        # 只在網頁有送指令時發 cmd_vel；過期（瀏覽器斷線、分頁切走）補一個 0 就停發，
        # 不然一直發 0 會跟自走任務搶 /cmd_vel。bridge 自己 0.3 秒沒指令也會停車。
        fresh = time.monotonic() - self.cmd_time < self.cmd_timeout
        if not fresh and not self.cmd_fresh:
            return
        self.cmd_fresh = fresh
        v, w = self.cmd if fresh else (0.0, 0.0)
        if v == 0.0 and w == 0.0 and self.mission_running():
            return  # 網頁剛打開會送幾個 0，不要打斷自走
        msg = Twist()
        msg.linear.x = v
        msg.angular.z = w
        self.pub_cmd.publish(msg)

    def set_vacuum(self, on):
        self.pub_vacuum.publish(Bool(data=on))

    def set_accel(self, ms):
        self.pub_accel.publish(UInt16(data=max(0, min(5000, int(ms)))))

    def cam_init(self):
        self.cam_init_timer.cancel()
        self.set_cam(self.cam_target)

    def set_cam(self, deg):
        self.cam_target = max(0, min(180, int(deg)))
        self.state['camt'] = self.cam_target
        self.pub_cam.publish(Int16(data=self.cam_target))

    def set_mode(self, name):
        self.cam_mode = name
        self.state['camm'] = name
        self.set_cam(self.presets[name])

    def save_preset(self, name):
        self.presets[name] = self.cam_target
        self.cam_mode = self.state['camm'] = name
        self.save()

    def set_guide(self, cfg, save=True):
        for k, (lo, hi) in GUIDE_RANGE.items():
            v = cfg.get(k)
            if isinstance(v, (int, float)) and not isinstance(v, bool) and v == v:
                self.guide[k] = max(lo, min(hi, float(v)))
        self.guide['sign'] = -1 if self.guide['sign'] < 0 else 1
        if save:
            self.save()

    def save(self):
        try:
            with open(self.presets_file, 'w') as f:
                json.dump({**self.presets, 'guide': self.guide}, f, indent=1)
        except OSError as e:
            self.get_logger().warn(f'存相機設定失敗：{e}')

    def zero(self):
        if self.zero_client.service_is_ready():
            self.zero_client.call_async(Trigger.Request())


def serve(node):
    web_dir = os.path.join(get_package_share_directory('vacuum_teleop'), 'web')
    clients = set()
    token = secrets.token_urlsafe(16)  # 每次啟動都換，重開後網頁會要求重新登入
    if not node.password:
        node.get_logger().warn('沒有設定密碼（TELEOP_PASSWORD），任何人都能控制馬達')

    def password_ok(headers):
        try:
            scheme, cred = headers.get('Authorization', '').split(' ', 1)
            pw = base64.b64decode(cred).decode().split(':', 1)[1]
        except (ValueError, IndexError, binascii.Error, UnicodeDecodeError):
            return False
        return scheme.lower() == 'basic' and hmac.compare_digest(pw.encode(), node.password.encode())

    async def process_request(path, headers):
        if path.startswith('/ws'):
            if node.password and not hmac.compare_digest(path, f'/ws?k={token}'):
                return HTTPStatus.FORBIDDEN, [], b'bad token\n'
            return None  # 交給 WebSocket
        if node.password and not password_ok(headers):
            return HTTPStatus.UNAUTHORIZED, [('WWW-Authenticate', 'Basic realm="vacuum", charset="UTF-8"')], \
                '需要密碼\n'.encode()
        with open(os.path.join(web_dir, 'index.html'), 'rb') as f:
            body = f.read().replace(b'__WS_TOKEN__', token.encode())
        return HTTPStatus.OK, [('Content-Type', 'text/html; charset=utf-8'),
                               ('Cache-Control', 'no-cache')], body

    async def handler(ws, path):
        clients.add(ws)
        try:
            async for raw in ws:
                try:
                    m = json.loads(raw)
                except ValueError:
                    continue
                t = m.get('t')
                if t == 'cmd':
                    node.set_cmd(m.get('v', 0), m.get('w', 0))
                elif t == 'ping':
                    await ws.send(json.dumps({'t': 'pong', 'id': m.get('id')}))
                elif t == 'mission_stop':
                    node.stop_mission()
                elif t == 'zero':
                    node.zero()
                elif t == 'vacuum':
                    node.set_vacuum(m.get('on') is True)
                elif t == 'accel' and isinstance(m.get('ms'), (int, float)):
                    node.set_accel(m['ms'])
                elif t == 'cam' and isinstance(m.get('deg'), (int, float)):
                    node.set_cam(m['deg'])
                elif t == 'cam_preset' and m.get('name') in node.presets:
                    node.set_mode(m['name'])
                elif t == 'cam_save' and m.get('name') in node.presets:
                    node.save_preset(m['name'])
                elif t == 'guide' and isinstance(m.get('cfg'), dict):
                    node.set_guide(m['cfg'])
        finally:
            clients.discard(ws)
            if not clients and not node.mission_running():  # 沒有人在看了：停車、關吸塵器（自走中不管）
                node.set_cmd(0, 0)
                node.set_vacuum(False)

    async def broadcast():
        while rclpy.ok():
            await asyncio.sleep(0.04)  # 25Hz
            if not clients:
                node.logs.clear()
                continue
            now = time.monotonic()
            for k, t in node.us_time.items():  # 超過 1 秒沒更新就當作沒有資料
                if now - t > 1.0:
                    node.state['us'][k] = None
            msgs = [json.dumps({'t': 'tel', **node.state})]
            while node.logs:
                msgs.append(json.dumps({'t': 'log', 'msg': node.logs.pop(0)}))
            # 每個連線分開送、限時：12-06 有個舊分頁不讀資料（送出佇列卡 99 KB），
            # 原本依序 await send 就整個卡住，所有網頁都收不到讀數
            await asyncio.gather(*(send_all(ws, msgs) for ws in list(clients)))

    async def send_all(ws, msgs):
        try:
            for msg in msgs:
                await asyncio.wait_for(ws.send(msg), 0.5)
        except websockets.ConnectionClosed:
            pass
        except asyncio.TimeoutError:
            node.get_logger().warn(f'網頁連線 {ws.remote_address} 0.5 秒送不出去，斷開')
            clients.discard(ws)
            ws.transport.abort()

    async def main():
        async with websockets.serve(handler, '0.0.0.0', node.web_port,
                                    process_request=process_request, compression=None):
            node.get_logger().info(f'web teleop on http://<Pi IP>:{node.web_port}')
            await broadcast()

    asyncio.run(main())


def main():
    rclpy.init()
    node = Teleop()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    try:
        serve(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
