"""Kịch bản THEO DÕI NGƯỜI: LiDAR + Camera AI (T265) + person_tracker_node + tcp_client.

Mọi node đều respawn=True: nếu một node chết (rút cáp, lỗi driver), robot được dừng bởi các
watchdog (tracker: WAIT_LIDAR/WAIT_CAMERA, tcp_client: không có /cmd_vel -> "0,0") và node
được khởi động lại sau respawn_delay -> tự chạy tiếp khi tín hiệu về.

Ví dụ:
  ros2 launch robot_hokuyo person_follow.launch.py esp32_ip:=192.168.1.50:1234
  ros2 launch robot_hokuyo person_follow.launch.py with_tcp:=false   # GUI đã chạy tcp_client
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('robot_hokuyo')

    lidar_port = LaunchConfiguration('lidar_port')
    esp32_ip = LaunchConfiguration('esp32_ip')
    with_tcp = LaunchConfiguration('with_tcp')
    params_file = LaunchConfiguration('params_file')
    scripts_dir = LaunchConfiguration('scripts_dir')

    args = [
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('esp32_ip', default_value='',
                              description='IP[:PORT] của ESP32; để trống nếu nhập IP từ GUI'),
        DeclareLaunchArgument('with_tcp', default_value='true',
                              description='false nếu GUI đã chạy tcp_client'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(share, 'config', 'leg_detector.yaml')),
        DeclareLaunchArgument('scripts_dir', default_value=os.path.join(share, 'scripts'),
                              description='Thư mục chứa final_ver_cam.py + MobileNetSSD_*'),
        # Ngưỡng an toàn (giây)
        DeclareLaunchArgument('scan_timeout', default_value='0.5'),
        DeclareLaunchArgument('camera_timeout', default_value='1.0'),
        DeclareLaunchArgument('cmd_timeout', default_value='0.5'),
    ]

    lidar = Node(
        package='robot_hokuyo', executable='publish_lidar', name='lidar_hokuyo_node',
        output='screen', respawn=True, respawn_delay=2.0,
        parameters=[{'port': lidar_port}],
    )

    # Script Python không được install như executable -> chạy trực tiếp trong thư mục chứa model
    camera = ExecuteProcess(
        cmd=['python3', '-u', 'final_ver_cam.py'],
        cwd=scripts_dir, name='camera_person', output='screen',
        respawn=True, respawn_delay=3.0,
    )

    tracker = Node(
        package='robot_hokuyo', executable='person_tracker_node', name='person_detector',
        output='screen', respawn=True, respawn_delay=1.0,
        parameters=[params_file, {
            'scan_timeout': LaunchConfiguration('scan_timeout'),
            'camera_timeout': LaunchConfiguration('camera_timeout'),
        }],
    )

    tcp = Node(
        package='robot_hokuyo', executable='tcp_client', name='tcp_client_node',
        output='screen', respawn=True, respawn_delay=1.0,
        parameters=[{'cmd_timeout': LaunchConfiguration('cmd_timeout')}],
        condition=IfCondition(with_tcp),
    )

    # Gửi IP cho tcp_client (lặp 3 lần để chắc chắn tcp_client đã discovery xong)
    send_ip = TimerAction(period=4.0, actions=[ExecuteProcess(
        cmd=['ros2', 'topic', 'pub', '--times', '3', '--rate', '1',
             '/ip_connect', 'std_msgs/msg/String', ['{data: "', esp32_ip, '"}']],
        output='log',
        condition=IfCondition(PythonExpression(["'", esp32_ip, "' != '' and '", with_tcp, "' == 'true'"])),
    )])

    return LaunchDescription(args + [lidar, camera, tracker, tcp, send_ip])

