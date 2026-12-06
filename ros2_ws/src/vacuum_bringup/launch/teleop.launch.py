"""序列埠橋接 + IMU（Pi I2C）+ 網頁遙控 + 紅圈辨識（讀串流 RTSP，串流沒開就一直重試）+ 自走任務（任務啟動後待命，menu.sh 按 3 或 /mission/cmd 才會開始跑）。
ros2 launch vacuum_bringup teleop.launch.py port:=/dev/ttyACM0 web_port:=8080
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    port = LaunchConfiguration('port')
    web_port = LaunchConfiguration('web_port')
    mission_cfg = os.path.join(get_package_share_directory('vacuum_mission'), 'config', 'mission.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('web_port', default_value='8080'),
        Node(package='vacuum_bridge', executable='bridge', output='screen',
             parameters=[{'port': port}]),
        # 12-05 起 MPU6050 接 Pi 的 I2C（/dev/i2c-1），run.sh 會把它接進容器
        Node(package='vacuum_bridge', executable='imu', name='imu', output='screen'),
        Node(package='vacuum_teleop', executable='teleop', output='screen',
             parameters=[{'web_port': web_port}]),
        # 紅圈辨識：讀 MediaMTX 的 RTSP，紅圈讀數 ≤ 45 cm 關風扇（參數見 vacuum_vision/vision_node.py）
        # nice 10：12-06 它吃滿一顆多 CPU，bridge 的 20 Hz 送指令被拖慢 → Arduino「cmd timeout」、風扇被關
        Node(package='vacuum_vision', executable='vision', name='vision', output='screen',
             prefix='nice -n 10'),
        Node(package='vacuum_mission', executable='mission', name='mission', output='screen',
             parameters=[mission_cfg]),
    ])
