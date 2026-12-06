"""Arduino Nano <-> ROS2 序列埠橋接。協定見 firmware/README.md。

訂閱  /cmd_vel        geometry_msgs/Twist   linear.x、angular.z 範圍 -1~1（滿速的比例，angular 正 = 左轉）
      /vacuum/cmd    std_msgs/Bool         吸塵器開關
      /motor/accel_ms std_msgs/UInt16      加速時間（PWM 0→255 的 ms，0 = 不限制）；Nano 重開後會自動補送
      /camera/tilt_cmd std_msgs/Int16      相機搖臂角度 0~180（-1 = 放鬆）；Nano 重開後會自動補送
      /motor/front_guard std_msgs/Float32  前方急煞距離 cm（→ W mm，0 = 關）：Arduino 看到前方 ≤ 這個就自己煞車
      /motor/brake    std_msgs/Empty        短路煞車（→ X）
發布  /imu/yaw        std_msgs/Float32      航向角（只有 imu_from_mcu = true 才發；12-05 起 IMU 接 Pi，由 imu_node 發）
      /imu/yaw_rate   std_msgs/Float32      角速度（同上）
      /mcu/status     std_msgs/UInt8        0 正常 / 1 IMU 校正中 / 2 IMU 錯誤 / 255 序列埠斷線（IMU 在 Pi 上時只有 0 / 255）
      /motor/guard_stop std_msgs/Float32    Arduino 前方急煞了（當時前方 cm，韌體「L guard stop 24.7」）
      /mcu/log        std_msgs/String       韌體的 L 訊息
      /mcu/rtt_ms     std_msgs/Float32      Pi <-> Nano 來回延遲
      /vacuum/state   std_msgs/Bool         吸塵器實際狀態（以韌體回報為準，latched）
      /motor/accel_state std_msgs/UInt16    韌體回報的實際加速時間 ms（latched）
      /camera/tilt    std_msgs/Int16        韌體回報的相機搖臂目標角度（-1 = 放鬆，latched）
      /range/front、/range/right、/range/rear  sensor_msgs/Range  超音波 前、右前、右後（公尺，沒回波 = +inf）
服務  /imu/zero       std_srvs/Trigger      航向角歸零（只有 imu_from_mcu = true；不然是 imu_node 提供）
"""
import threading
import time

import math

import rclpy
import serial
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, Empty, Float32, Int16, String, UInt8, UInt16
from std_srvs.srv import Trigger


class Bridge(Node):
    def __init__(self):
        super().__init__('bridge')
        self.port = self.declare_parameter('port', '/dev/ttyACM0').value
        self.baud = self.declare_parameter('baud', 115200).value
        self.cmd_timeout = self.declare_parameter('cmd_timeout', 0.3).value
        self.silence_timeout = self.declare_parameter('silence_timeout', 3.0).value
        # 梯形加減速（韌體 A 指令）；網頁改的加速值存在這裡，Nano 重開後補送
        self.accel_ms = self.declare_parameter('accel_ms', 800).value
        self.decel_ms = self.declare_parameter('decel_ms', 300).value
        self.cam_deg = None  # 最後一次要求的相機搖臂角度，Nano 重開後補送
        # 12-05 起 MPU6050 接 Pi（imu_node），韌體 D 的航向／角速度是 0，不要發，不然會跟 imu_node 打架
        self.imu_from_mcu = self.declare_parameter('imu_from_mcu', False).value

        if self.imu_from_mcu:
            self.pub_yaw = self.create_publisher(Float32, 'imu/yaw', 10)
            self.pub_rate = self.create_publisher(Float32, 'imu/yaw_rate', 10)
        self.pub_status = self.create_publisher(UInt8, 'mcu/status', 10)
        self.pub_log = self.create_publisher(String, 'mcu/log', 10)
        self.pub_rtt = self.create_publisher(Float32, 'mcu/rtt_ms', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_vacuum = self.create_publisher(Bool, 'vacuum/state', latched)
        self.pub_vacuum.publish(Bool(data=False))
        self.pub_accel = self.create_publisher(UInt16, 'motor/accel_state', latched)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.create_subscription(UInt16, 'motor/accel_ms', self.on_accel, 10)
        self.create_subscription(Bool, 'vacuum/cmd', self.on_vacuum, 10)
        self.pub_cam = self.create_publisher(Int16, 'camera/tilt', latched)
        self.create_subscription(Int16, 'camera/tilt_cmd', self.on_cam, 10)
        if self.imu_from_mcu:
            self.create_service(Trigger, 'imu/zero', self.on_zero)
        self.create_subscription(Float32, 'motor/front_guard', self.on_guard, 10)
        self.create_subscription(Empty, 'motor/brake', lambda m: self.write('X'), 10)
        self.pub_guard_stop = self.create_publisher(Float32, 'motor/guard_stop', 10)
        # 超音波：D 訊息的欄位位置（前 2、右前 3、右後 6；第 6 欄 12-05 前是左側，wiring.pdf 改成右後）
        self.pub_range = {name: (idx, self.create_publisher(Range, f'range/{name}', 10))
                          for name, idx in (('front', 2), ('right', 3), ('rear', 6))}

        self.ser = None
        self.write_lock = threading.Lock()
        self.cmd = (0, 0)
        self.cmd_time = 0.0
        self.ping_sent = {}

        self.create_timer(0.05, self.send_cmd)    # 20Hz 送馬達指令（兼心跳）
        self.create_timer(1.0, self.send_ping)
        threading.Thread(target=self.reader, daemon=True).start()

    # ---------- 序列埠 ----------
    def write(self, line):
        with self.write_lock:
            if self.ser is None:
                return
            try:
                self.ser.write((line + '\n').encode())
            except (serial.SerialException, OSError) as e:
                # reader 執行緒會負責重連
                self.get_logger().warn(f'寫序列埠失敗：{e}', throttle_duration_sec=1.0)

    def reader(self):
        while rclpy.ok():
            try:
                with self.write_lock:
                    self.ser = serial.Serial(self.port, self.baud, timeout=0.5)
                self.get_logger().info(f'connected {self.port}')
                self.ser.reset_input_buffer()
                # 打開序列埠不一定會重開 Nano（見 CLAUDE.md 的 -hupcl），這裡明確關掉，狀態才會一致
                self.write('F 0')
                self.send_ramp()
                self.send_cam()
                self.pub_vacuum.publish(Bool(data=False))
                last_rx = time.monotonic()
                while rclpy.ok():
                    raw = self.ser.readline()
                    if raw:
                        last_rx = time.monotonic()
                        self.on_line(raw.decode(errors='replace').strip())
                    elif time.monotonic() - last_rx > self.silence_timeout:
                        self.reset_mcu()
                        # CH340 被雜訊打到時 kernel 會停掉讀取（dmesg「urb stopped: -32」），
                        # 之後只有關掉重開序列埠才收得到資料，所以一律重開
                        raise serial.SerialException('沒資料，重開序列埠')
            except (serial.SerialException, OSError) as e:
                self.get_logger().warn(f'serial: {e}，1 秒後重試', throttle_duration_sec=10)
                with self.write_lock:
                    if self.ser is not None:
                        self.ser.close()
                    self.ser = None
                self.pub_status.publish(UInt8(data=255))
                self.pub_vacuum.publish(Bool(data=False))
                time.sleep(1.0)

    def publish_ranges(self, f):
        stamp = self.get_clock().now().to_msg()
        for name, (idx, pub) in self.pub_range.items():
            if idx >= len(f):
                continue  # 舊韌體沒有這一欄
            try:
                cm = float(f[idx])  # 12-05 起韌體送 cm 一位小數（以前是整數）
            except ValueError:
                continue
            msg = Range()
            msg.header.stamp = stamp
            msg.header.frame_id = f'us_{name}'
            msg.radiation_type = Range.ULTRASOUND
            msg.field_of_view = 0.26  # HC-SR04 約 15 度
            msg.min_range = 0.02
            msg.max_range = 4.0
            msg.range = math.inf if cm < 0 else cm / 100.0  # REP 117：沒回波 = +inf
            pub.publish(msg)

    def reset_mcu(self):
        # Nano 平常每秒回報 50 次，完全沒資料就是當機了（韌體看門狗也沒救回來），用 DTR 硬體重置
        msg = f'Nano 超過 {self.silence_timeout:g} 秒沒有資料，自動硬體重置'
        self.get_logger().warn(msg)
        self.pub_log.publish(String(data=msg))
        self.pub_status.publish(UInt8(data=255))
        with self.write_lock:
            self.ser.dtr = False
            time.sleep(0.1)
            self.ser.reset_input_buffer()
            self.ser.dtr = True

    def on_line(self, line):
        parts = line.split(' ', 1)
        if parts[0] == 'D' and len(parts) == 2:
            f = parts[1].split()
            if len(f) < 5:
                return
            try:
                if self.imu_from_mcu:
                    self.pub_yaw.publish(Float32(data=float(f[0])))
                    self.pub_rate.publish(Float32(data=float(f[1])))
                self.pub_status.publish(UInt8(data=int(f[4])))
            except ValueError:
                pass
            self.publish_ranges(f)
        elif parts[0] == 'L' and len(parts) == 2:
            self.get_logger().info(f'mcu: {parts[1]}')
            self.pub_log.publish(String(data=parts[1]))
            # 「L vacuum on|off」「L cmd timeout, vacuum off」「L boot ...」（重開後一定是關的）
            if parts[1].endswith('vacuum on'):
                self.pub_vacuum.publish(Bool(data=True))
            elif parts[1].endswith('vacuum off') or parts[1].startswith('boot'):
                self.pub_vacuum.publish(Bool(data=False))
            if parts[1].startswith('boot'):
                self.send_ramp()  # Nano 重開會回到韌體預設值，補送目前設定
                self.send_cam()
            elif parts[1].startswith('ramp accel '):  # 「L ramp accel 800 decel 300 ms」
                try:
                    self.pub_accel.publish(UInt16(data=int(parts[1].split()[2])))
                except (ValueError, IndexError):
                    pass
            elif parts[1].startswith('guard stop '):  # 「L guard stop 24.7」
                try:
                    self.pub_guard_stop.publish(Float32(data=float(parts[1].split()[2])))
                except (ValueError, IndexError):
                    pass
            elif parts[1].startswith('cam '):  # 「L cam 90」「L cam off」
                v = parts[1][4:]
                try:
                    self.pub_cam.publish(Int16(data=-1 if v == 'off' else int(v)))
                except ValueError:
                    pass
        elif parts[0] == 'P' and len(parts) == 2:
            t0 = self.ping_sent.pop(parts[1], None)
            if t0 is not None:
                self.pub_rtt.publish(Float32(data=(time.monotonic() - t0) * 1000))

    # ---------- ROS ----------
    def on_cmd(self, msg):
        def scale(x):
            return int(round(max(-1.0, min(1.0, x)) * 255))
        self.cmd = (scale(msg.linear.x), scale(msg.angular.z))
        self.cmd_time = time.monotonic()

    def on_vacuum(self, msg):
        self.write('F 1' if msg.data else 'F 0')

    def on_accel(self, msg):
        self.accel_ms = max(0, min(5000, msg.data))
        self.send_ramp()

    def send_ramp(self):
        self.write(f'A {self.accel_ms} {self.decel_ms}')

    def on_cam(self, msg):
        self.cam_deg = -1 if msg.data < 0 else min(180, msg.data)
        self.send_cam()

    def send_cam(self):
        if self.cam_deg is not None:
            self.write(f'C {self.cam_deg}')

    def on_guard(self, msg):
        cm = msg.data if math.isfinite(msg.data) else 0.0
        self.write(f'W {int(round(max(0.0, min(400.0, cm)) * 10))}')

    def send_cmd(self):
        # Arduino 300 ms 沒收到 V 就停車、2 s 沒收到任何指令就關風扇：計時器被拖慢時記下來
        now = time.monotonic()
        gap = now - getattr(self, 'last_send', now)
        self.last_send = now
        if gap > 0.2:
            self.get_logger().warn(f'送指令的計時器慢了 {gap * 1000:.0f} ms（Pi 太忙？）')
        v, w = self.cmd if time.monotonic() - self.cmd_time < self.cmd_timeout else (0, 0)
        self.write(f'V {v} {w}')

    def send_ping(self):
        n = str(int(time.monotonic() * 1000) % 1000000)
        self.ping_sent = {n: time.monotonic()}
        self.write(f'P {n}')

    def on_zero(self, req, res):
        self.write('Z')
        res.success = self.ser is not None
        res.message = 'calibrating, keep still 2s' if res.success else 'serial not connected'
        return res


def main():
    rclpy.init()
    node = Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.write('S')
        node.write('F 0')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
