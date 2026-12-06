#!/bin/bash
# 在 Docker 裡編譯並執行 ROS2（Pi 上不用裝 ROS2）
#   ./run.sh          編譯 + 啟動 bridge 和網頁遙控（http://<Pi的IP>:8080）
#   ./run.sh -d       同上但在背景執行（log：docker logs -f vacuum-ros2，關閉：docker stop vacuum-ros2）
#   ./run.sh shell    進入容器的 bash（可以用 ros2 topic echo /imu/yaw 等指令）
set -e
cd "$(dirname "$0")"
IMG=vacuum-ros2
docker image inspect $IMG >/dev/null 2>&1 || docker build -t $IMG ../docker/ros2

# 微控制器：Arduino UNO/Nano（FT232R / CH340 / 原廠 UNO 16U2）或 Nucleo（ST-LINK），容器裡一律對應到 /dev/ttyACM0
DEV=$(ls /dev/serial/by-id/usb-FTDI_* /dev/serial/by-id/usb-1a86_* /dev/serial/by-id/usb-Arduino* /dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_* 2>/dev/null | head -1)
DEV_ARGS=()
if [ -n "$DEV" ]; then
  DEV_ARGS=(--device="$(readlink -f "$DEV")":/dev/ttyACM0 --group-add "$(getent group dialout | cut -d: -f3)")
else
  echo "⚠ 找不到 Arduino Nano / Nucleo，bridge 會一直重試連線"
fi

# MPU6050 接在 Pi 的 I2C（12-05 起）：/dev/i2c-1 群組是 dialout
if [ -e /dev/i2c-1 ]; then
  DEV_ARGS+=(--device=/dev/i2c-1 --group-add "$(getent group "$(stat -c %G /dev/i2c-1)" | cut -d: -f3)")
else
  echo "⚠ 沒有 /dev/i2c-1（Pi 的 I2C 沒開？），IMU 讀不到"
fi

# 網頁遙控密碼：存在 ros2_ws/teleop_password（不進 git），第一次執行自動產生，要改就直接編輯這個檔
[ -f teleop_password ] || { (umask 077; head -c 6 /dev/urandom | base64 | tr -d '/+=' > teleop_password); }
export TELEOP_PASSWORD=$(tr -d '\n' < teleop_password)

TTY=(-i); [ -t 0 ] && TTY=(-it)
[ "$1" = "-d" ] && TTY=(-d)
RUN=(docker run --rm "${TTY[@]}" --net=host --ipc=host --name vacuum-ros2
     --user "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_LOG_DIR=/ws/log -e TELEOP_PASSWORD
     -v "$PWD":/ws "${DEV_ARGS[@]}" $IMG)
BUILD='source /opt/ros/humble/setup.bash && colcon build --symlink-install && source install/setup.bash'

if [ "$1" = "shell" ]; then
  if docker ps -q -f name=^vacuum-ros2$ | grep -q .; then
    exec docker exec "${TTY[@]}" --user "$(id -u):$(id -g)" -e HOME=/tmp vacuum-ros2 bash -c "source /opt/ros/humble/setup.bash && source install/setup.bash && exec bash"
  fi
  exec "${RUN[@]}" bash -c "$BUILD && exec bash"
fi
if docker ps -q -f name=^vacuum-ros2$ | grep -q .; then
  echo "vacuum-ros2 已經在跑了（要重開請先 docker stop vacuum-ros2）"; exit 1
fi
# 上次留下的自走狀態（例如「stopped 沒有超音波資料」）會讓 menu 在 build 那十幾秒裡誤以為自走節點回應了
rm -f "$(dirname "$0")/log/mission_state"
echo "網頁遙控：http://$(tailscale ip -4 2>/dev/null || hostname -I | cut -d' ' -f1):8080（密碼：$TELEOP_PASSWORD，帳號隨意）"
exec "${RUN[@]}" bash -c "$BUILD && ros2 launch vacuum_bringup teleop.launch.py"
