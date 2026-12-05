"""MPU6050 接在 Pi 的 I2C（2026-12-05 起，wiring.pdf：SDA/SCL = Pi GPIO2/GPIO3），這個節點讀陀螺儀 z 軸積分出航向。

  發布  /imu/yaw       std_msgs/Float32  航向（度，[-180, 180)，+ = 往左轉／逆時針）
        /imu/yaw_rate  std_msgs/Float32  角速度（度/秒）
        /imu/status    std_msgs/UInt8    0 正常 / 1 校正中 / 2 讀不到（latched）
  服務  /imu/zero      std_srvs/Trigger  航向歸零並重新估計偏移（車子要靜止 calib_s 秒）

跟以前 Arduino 韌體裡的做法一樣：±500 dps、DLPF 42Hz、200Hz 取樣；開機靜止 calib_s 秒估偏移；
車子沒在動（/cmd_vel 是 0 超過 1 秒）時慢慢追蹤偏移；偶發讀取失敗跳過，連續 10 次才當作斷線，每秒重試，
重連後沿用舊的偏移和航向。不用 smbus 套件，直接用 /dev/i2c-N 的 ioctl（容器要 --device /dev/i2c-1）。
"""
import fcntl
import os
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float32, UInt8
from std_srvs.srv import Trigger

I2C_SLAVE = 0x0703
LSB_PER_DPS = 65.5  # ±500 dps


class Imu(Node):
    def __init__(self):
        super().__init__('imu')
        self.bus = self.declare_parameter('bus', 1).value
        self.addr = self.declare_parameter('addr', 0x68).value
        self.rate_hz = float(self.declare_parameter('rate_hz', 200.0).value)
        self.calib_s = float(self.declare_parameter('calib_s', 2.0).value)
        self.sign = float(self.declare_parameter('yaw_sign', 1.0).value)  # 晶片正面朝上 = +1；裝反了改 -1

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_yaw = self.create_publisher(Float32, 'imu/yaw', 10)
        self.pub_rate = self.create_publisher(Float32, 'imu/yaw_rate', 10)
        self.pub_status = self.create_publisher(UInt8, 'imu/status', latched)
        self.create_service(Trigger, 'imu/zero', self.on_zero)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)

        self.lock = threading.Lock()
        self.fd = None
        self.yaw = 0.0
        self.rate = 0.0
        self.bias = 0.0           # raw
        self.bias_valid = False
        self.calib = None         # 校正中：[開始時間, 總和, 筆數]
        self.status = None
        self.last_move = time.monotonic()
        self.errors = 0           # 每秒回報一次
        self.set_status(2)
        threading.Thread(target=self.loop, daemon=True).start()
        self.create_timer(0.02, self.publish)  # 50Hz，跟以前 Arduino 的 D 一樣

    # ---------- I2C ----------
    def write(self, reg, val):
        os.write(self.fd, bytes([reg, val]))

    def read(self, reg, n):
        os.write(self.fd, bytes([reg]))
        return os.read(self.fd, n)

    def open(self):
        if self.fd is not None:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = None
        try:
            self.fd = os.open(f'/dev/i2c-{self.bus}', os.O_RDWR)
            fcntl.ioctl(self.fd, I2C_SLAVE, self.addr)
            who = self.read(0x75, 1)[0]
            self.write(0x6B, 0x01)  # 喚醒，時脈用陀螺儀 PLL
            self.write(0x1A, 0x03)  # DLPF ~42Hz
            self.write(0x19, 0x04)  # 1kHz / (1 + 4) = 200Hz
            self.write(0x1B, 0x08)  # ±500 dps
            time.sleep(0.05)
        except OSError as e:
            self.get_logger().warn(f'IMU 讀不到（/dev/i2c-{self.bus} 0x{self.addr:02x}）：{e}', throttle_duration_sec=10)
            return False
        self.get_logger().info(f'IMU ok（WHO_AM_I 0x{who:02x}）')
        if not self.bias_valid:
            self.start_calib()
        else:
            self.set_status(0)
        return True

    # ---------- 主迴圈（自己的執行緒，200Hz） ----------
    def loop(self):
        period = 1.0 / self.rate_hz
        while rclpy.ok():
            if not self.open():
                time.sleep(1.0)
                continue
            fails = 0
            t_last = time.monotonic()
            t_next = t_last
            while rclpy.ok():
                t_next += period
                delay = t_next - time.monotonic()
                if delay > 0:
                    time.sleep(delay)
                else:
                    t_next = time.monotonic()
                try:
                    b = self.read(0x47, 2)  # GYRO_ZOUT_H/L
                except OSError:
                    fails += 1
                    self.errors += 1
                    if fails >= 10:
                        self.get_logger().warn('IMU 連續 10 次讀不到，當作斷線，每秒重試')
                        self.set_status(2)
                        break
                    continue
                fails = 0
                now = time.monotonic()
                dt = min(now - t_last, 0.05)  # 卡住時不要一次積分太多
                t_last = now
                raw = int.from_bytes(b, 'big', signed=True)
                self.step(raw, dt, now)
            time.sleep(1.0)

    def step(self, raw, dt, now):
        with self.lock:
            if self.calib is not None:
                c = self.calib
                c[1] += raw
                c[2] += 1
                self.rate = 0.0
                if now - c[0] >= self.calib_s and c[2] > 0:
                    self.bias = c[1] / c[2]
                    self.yaw = 0.0
                    self.calib = None
                    self.bias_valid = True
                    self.get_logger().info(f'IMU 校正完成，偏移 {self.bias / LSB_PER_DPS:.3f} dps')
                    self.set_status(0)
                return
            err = raw - self.bias
            # 靜止時慢慢追蹤偏移（溫度漂移）
            if now - self.last_move > 1.0 and abs(err) < 0.3 * LSB_PER_DPS:
                self.bias += 0.002 * err
            self.rate = self.sign * (raw - self.bias) / LSB_PER_DPS
            y = self.yaw + self.rate * dt
            self.yaw = (y + 180.0) % 360.0 - 180.0

    def start_calib(self):
        with self.lock:
            self.calib = [time.monotonic(), 0.0, 0]
        self.set_status(1)
        self.get_logger().info(f'IMU 校正中（{self.calib_s:.0f} 秒，車子不要動）')

    # ---------- ROS ----------
    def on_cmd(self, m):
        if abs(m.linear.x) > 1e-3 or abs(m.angular.z) > 1e-3:
            self.last_move = time.monotonic()

    def on_zero(self, req, res):
        if self.status == 2:
            res.success = False
            res.message = 'IMU 讀不到'
            return res
        self.start_calib()
        res.success = True
        res.message = f'校正 {self.calib_s:.0f} 秒（車子不要動）'
        return res

    def set_status(self, s):
        if s != self.status:
            self.status = s
            self.pub_status.publish(UInt8(data=s))

    def publish(self):
        if self.status == 2:
            return  # 讀不到就不發航向，任務看「資料太舊」就知道
        with self.lock:
            yaw, rate = self.yaw, self.rate
        self.pub_yaw.publish(Float32(data=float(yaw)))
        self.pub_rate.publish(Float32(data=float(rate)))
        if self.errors:
            self.get_logger().info(f'IMU 讀取失敗 {self.errors} 次（跳過）', throttle_duration_sec=5)
            self.errors = 0


def main():
    rclpy.init()
    node = Imu()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
