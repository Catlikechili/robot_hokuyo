"""Kịch bản HRI AN TOÀN CHỈ DÙNG 2D LiDAR (bài báo "Safe and efficient HRI using 2D LiDAR").

Chạy 1 lệnh: publish_lidar + pose_camera (T265: /odom, /t265/imu, /t265/confidence -> chỉ để log)
             + hri_node (DBSCAN chân -> ghép cặp -> bám -> điều khiển 3 vùng) + tcp_client.
Không chạy final_ver_cam.py (T265 chỉ cho 1 tiến trình mở).

Ví dụ:
  ros2 launch robot_hokuyo hri.launch.py esp32_ip:=192.168.1.50:1234 trial:=S1_lan1
  ros2 launch robot_hokuyo hri.launch.py with_tcp:=false        # GUI đã chạy tcp_client
  ros2 launch robot_hokuyo hri.launch.py with_t265:=false       # chỉ LiDAR, không log odom
  ros2 launch robot_hokuyo hri.launch.py rviz:=true             # thêm URDF + RViz (display.launch.py)

Đánh dấu sự kiện vào CSV (~/hri_logs/hri_<ngày>_<giờ>_<trial>.csv):
  ros2 topic pub --once /hri_event std_msgs/msg/String "{data: 'S1_+30'}"
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('robot_hokuyo')

    lidar_port = LaunchConfiguration('lidar_port')
    esp32_ip = LaunchConfiguration('esp32_ip')
    with_tcp = LaunchConfiguration('with_tcp')
    with_t265 = LaunchConfiguration('with_t265')
    params_file = LaunchConfiguration('params_file')

    args = [
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('esp32_ip', default_value='',
                              description='IP[:PORT] của ESP32; để trống nếu nhập IP từ GUI'),
        DeclareLaunchArgument('with_tcp', default_value='true',
                              description='false nếu GUI đã chạy tcp_client'),
        DeclareLaunchArgument('with_t265', default_value='true',
                              description='false: không chạy pose_camera (không có odom trong log)'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(share, 'config', 'leg_detector.yaml'),
                              description='Mục hri_node: trong file này là tham số của bài báo'),
        DeclareLaunchArgument('trial', default_value='run', description='Tên lần chạy, ghi vào tên file CSV'),
        DeclareLaunchArgument('log_dir', default_value=os.path.join(os.path.expanduser('~'), 'hri_logs')),
        DeclareLaunchArgument('legacy', default_value='false',
                              description='true = dùng detectPersons cũ để so sánh'),
        DeclareLaunchArgument('cmd_timeout', default_value='0.5'),
    ]

    lidar = Node(
        package='robot_hokuyo', executable='publish_lidar', name='lidar_hokuyo_node',
        output='screen', respawn=True, respawn_delay=2.0,
        parameters=[{'port': lidar_port}],
    )

    t265 = Node(
        package='robot_hokuyo', executable='pose_camera', name='pose_odom_publisher',
        output='screen', respawn=True, respawn_delay=3.0,
        condition=IfCondition(with_t265),
    )

    hri = Node(
        package='robot_hokuyo', executable='hri_node', name='hri_node',
        output='screen', respawn=True, respawn_delay=1.0,
        parameters=[params_file, {
            'trial': LaunchConfiguration('trial'),
            'log_dir': LaunchConfiguration('log_dir'),
            'use_legacy_person_filter': PythonExpression(["'", LaunchConfiguration('legacy'), "' == 'true'"]),
        }],
    )

    # require_camera=False: robot chỉ dựa vào LiDAR, không bị chặn lệnh khi T265 mất/không chạy.
    # An toàn vẫn được giữ bởi watchdog /cmd_vel của tcp_client và watchdog /scan của hri_node.
    tcp = Node(
        package='robot_hokuyo', executable='tcp_client', name='tcp_client_node',
        output='screen', respawn=True, respawn_delay=1.0,
        parameters=[{'cmd_timeout': LaunchConfiguration('cmd_timeout'), 'require_camera': False}],
        condition=IfCondition(with_tcp),
    )

    # Gửi IP cho tcp_client (lặp 3 lần để chắc chắn tcp_client đã discovery xong)
    send_ip = TimerAction(period=4.0, actions=[ExecuteProcess(
        cmd=['ros2', 'topic', 'pub', '--times', '3', '--rate', '1',
             '/ip_connect', 'std_msgs/msg/String', ['{data: "', esp32_ip, '"}']],
        output='log',
        condition=IfCondition(PythonExpression(["'", esp32_ip, "' != '' and '", with_tcp, "' == 'true'"])),
    )])

    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'display.launch.py')),
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription(args + [lidar, t265, hri, tcp, send_ip, rviz])
