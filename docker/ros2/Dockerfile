# ROS2 Humble 執行環境（Pi 上沒有裝 ROS2，全部跑在容器裡）
# python3-opencv：vacuum_vision 從串流的 RTSP 讀畫面找紅色圓（apt 版有 FFmpeg，讀得了 RTSP）
FROM ros:humble-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-serial python3-pip python3-opencv \
    && rm -rf /var/lib/apt/lists/*
# apt 版的 websockets 9.1 在 Python 3.10 上不能用
# qrcode：menu.sh 在終端機印網頁網址的 QR code，手機掃了就能連
RUN pip3 install --no-cache-dir "websockets==12.0" "qrcode==7.4.2"
RUN echo "source /opt/ros/humble/setup.bash" >> /etc/bash.bashrc
WORKDIR /ws
