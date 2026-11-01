# Hướng dẫn cài đặt, build và chạy `robot_hokuyo`

> Môi trường đã kiểm chứng: **Ubuntu 22.04 + ROS 2 Humble** (x86_64 hoặc ARM64).
> Phần cứng: LiDAR Hokuyo (USB, `/dev/ttyACM0`), camera **Intel RealSense T265**, ESP32 điều khiển động cơ qua TCP/Wi-Fi.

---

## 1. Cài ROS 2 Humble và các gói ROS cần thiết

Nếu chưa có ROS 2 Humble, cài theo hướng dẫn chính thức: https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html (bản `ros-humble-desktop`).

```bash
sudo apt update
sudo apt install -y \
  ros-humble-desktop \
  ros-humble-slam-toolbox \
  ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-robot-state-publisher ros-humble-joint-state-publisher ros-humble-xacro \
  ros-humble-tf2-ros ros-humble-rviz-common ros-humble-rviz-default-plugins \
  ros-humble-rviz-rendering ros-humble-rviz-ogre-vendor \
  qtbase5-dev libopencv-dev python3-opencv python3-numpy \
  python3-colcon-common-extensions python3-rosdep git cmake build-essential
```

---

## 2. Thư viện cũ: librealsense **v2.53.1** (bắt buộc cho T265)

> [!IMPORTANT]
> Intel đã **bỏ hỗ trợ T265 từ librealsense v2.54**. Bản apt hiện tại (`librealsense2`, `ros-humble-librealsense2`) là bản mới → **không nhận T265**.
> Phải build từ source bản **v2.53.1** (bản cuối cùng còn hỗ trợ T265).

### 2.1. Gỡ bản librealsense mới (nếu đã cài)
```bash
dpkg -l | grep -i realsense            # kiểm tra
sudo apt remove --purge 'librealsense2*' 'ros-humble-librealsense2*'
```

### 2.2. Build librealsense v2.53.1 kèm Python binding
Thư mục build đặt ở `~/librealsense/build` vì `scripts/final_ver_cam.py` tìm `pyrealsense2` tại `.../librealsense/build/wrappers/python`.

```bash
sudo apt install -y libssl-dev libusb-1.0-0-dev libudev-dev pkg-config \
  libgtk-3-dev libglfw3-dev libgl1-mesa-dev libglu1-mesa-dev python3-dev

cd ~
git clone https://github.com/IntelRealSense/librealsense.git
cd librealsense
git checkout v2.53.1

# Quyền truy cập USB cho camera (rút - cắm lại T265 sau bước này)
sudo ./scripts/setup_udev_rules.sh

mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release \
         -DBUILD_PYTHON_BINDINGS=ON -DPYTHON_EXECUTABLE=$(which python3) \
         -DFORCE_RSUSB_BACKEND=ON \
         -DBUILD_EXAMPLES=ON -DBUILD_GRAPHICAL_EXAMPLES=OFF
make -j$(nproc)          # Jetson/RPi: dùng -j2 để tránh hết RAM
sudo make install        # cài librealsense2.so + header vào /usr/local (CMake của robot_hokuyo cần)
sudo ldconfig
```

### 2.3. Cho Python tìm thấy `pyrealsense2`
`final_ver_cam.py` đang thêm cứng đường dẫn `/home/lac/librealsense/build/wrappers/python`. Nếu user của bạn **không phải `lac`**, thêm vào `~/.bashrc`:
```bash
echo 'export PYTHONPATH=$PYTHONPATH:$HOME/librealsense/build/wrappers/python' >> ~/.bashrc
source ~/.bashrc
```
> Máy x86_64 có thể thay bước build Python bằng: `pip3 install pyrealsense2==2.53.1.4623` (vẫn cần `librealsense2.so` v2.53.1 từ bước 2.2 cho node C++ `pose_camera`).

### 2.4. Kiểm tra T265
```bash
lsusb | grep -Ei "8087:0b37|03e7:2150"     # thấy 1 trong 2 ID là OK
rs-enumerate-devices -s                     # phải liệt kê "Intel RealSense T265"
python3 -c "import pyrealsense2 as rs; print(rs.__file__)"
```

---

## 3. LiDAR Hokuyo

Thư viện `urg_c` đã nằm sẵn trong `include/lidar_hokuyo/c` → **không cần cài thêm**. Chỉ cần cấp quyền cổng serial:

```bash
sudo usermod -aG dialout $USER      # đăng xuất / đăng nhập lại để có hiệu lực
ls -l /dev/ttyACM*                  # LiDAR thường là /dev/ttyACM0
```

(Tuỳ chọn) đặt tên cố định `/dev/hokuyo` để không bị đổi số khi cắm nhiều thiết bị:
```bash
echo 'SUBSYSTEM=="tty", ATTRS{idVendor}=="15d1", MODE="0666", SYMLINK+="hokuyo"' | \
  sudo tee /etc/udev/rules.d/99-hokuyo.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
# sau đó chạy với lidar_port:=/dev/hokuyo
```

### Chống mất kết nối USB (khuyến nghị mạnh)
T265 và Hokuyo đều tốn dòng; hay rớt kết nối khi cắm chung hub không nguồn hoặc khi Linux cho USB "ngủ".
```bash
# Tắt USB autosuspend vĩnh viễn
sudo sed -i 's/GRUB_CMDLINE_LINUX_DEFAULT="\(.*\)"/GRUB_CMDLINE_LINUX_DEFAULT="\1 usbcore.autosuspend=-1"/' /etc/default/grub
sudo update-grub && sudo reboot
# Sau reboot kiểm tra (phải ra -1)
cat /sys/module/usbcore/parameters/autosuspend
```
- Dùng **hub USB có nguồn riêng** hoặc cắm LiDAR và T265 vào 2 cổng khác controller.
- Khi bị rớt, xem nguyên nhân: `sudo dmesg -w` (tìm `USB disconnect`, `over-current`).

---

## 4. Tạo workspace và build

> [!NOTE]
> Thư mục package **phải tên `robot_hokuyo`**, workspace mặc định là `~/ros2_ws2` (GUI dùng các đường dẫn này).
> Nếu dùng user/workspace khác, sửa `user_name` và `work_space` trong `QTApp/robot_gui/config_path.h` trước khi build.

```bash
mkdir -p ~/ros2_ws2/src && cd ~/ros2_ws2/src
git clone https://github.com/Catlikechili/robot_hokuyo.git robot_hokuyo

cd ~/ros2_ws2
sudo rosdep init 2>/dev/null; rosdep update
rosdep install --from-paths src --ignore-src -r -y     # librealsense đã cài tay ở bước 2

source /opt/ros/humble/setup.bash
colcon build --packages-select robot_hokuyo             # mặc định Release (-O3)
source install/setup.bash
echo "source ~/ros2_ws2/install/setup.bash" >> ~/.bashrc
```

Build lại sau khi sửa code: `cd ~/ros2_ws2 && colcon build --packages-select robot_hokuyo && source install/setup.bash`

---

## 5. Lệnh chạy

### 5.1. Giao diện (chạy mọi chức năng bằng nút bấm)
```bash
ros2 run robot_hokuyo robot_gui
```

### 5.2. Kịch bản theo dõi người (không cần GUI)
```bash
cd ~/ros2_ws2/src/robot_hokuyo/scripts
chmod +x person_follow.sh
./person_follow.sh 192.168.1.50:1234            # IP[:PORT] của ESP32
# hoặc LiDAR ở cổng khác:
./person_follow.sh 192.168.1.50:1234 /dev/hokuyo
```
Script tự kiểm tra phần cứng, tắt tiến trình xung đột (`pose_camera`, `leg_follower_node`, …) rồi chạy launch.
Tương đương chạy trực tiếp launch:
```bash
ros2 launch robot_hokuyo person_follow.launch.py esp32_ip:=192.168.1.50:1234
ros2 launch robot_hokuyo person_follow.launch.py with_tcp:=false   # khi GUI đã chạy tcp_client
```
Theo dõi trạng thái an toàn:
```bash
ros2 topic echo /person_tracker/state   # TRACKING | SEARCHING | WAIT_LIDAR | WAIT_CAMERA | WAIT_LIDAR_CAMERA
```

| Tình huống | Robot làm gì |
|---|---|
| Mất LiDAR > 0.5 s | Dừng, `WAIT_LIDAR`, tự chạy lại khi có scan |
| Mất camera > 1.0 s | Dừng, `WAIT_CAMERA`, tự chạy lại khi có camera |
| Không thấy người | Dừng, `SEARCHING` |
| Node tracker/GUI chết (không có `/cmd_vel` > 0.5 s) | `tcp_client` gửi `0,0` cho ESP32 |
| ESP32 rớt Wi-Fi | `tcp_client` tự kết nối lại mỗi 2 s |
| Tắt `tcp_client` (Ctrl+C) | Gửi `0,0` trước khi đóng kết nối |

Các ngưỡng chỉnh qua tham số launch: `scan_timeout`, `camera_timeout`, `cmd_timeout`.

### 5.3. Kiểm thử kịch bản lỗi (không cần phần cứng)
```bash
python3 ~/ros2_ws2/src/robot_hokuyo/scripts/fault_injection_test.py
```
Dùng `ROS_DOMAIN_ID=87` riêng nên không ảnh hưởng robot đang chạy. Log các node: `/tmp/fault_test_logs/`.

### 5.4. Chạy từng node riêng lẻ
```bash
ros2 run robot_hokuyo publish_lidar --ros-args -p port:=/dev/ttyACM0
ros2 run robot_hokuyo pose_camera              # odom từ T265 (KHÔNG chạy cùng final_ver_cam.py)
ros2 run robot_hokuyo tcp_client
ros2 topic pub --once /ip_connect std_msgs/msg/String "{data: '192.168.1.50:1234'}"
cd ~/ros2_ws2/src/robot_hokuyo/scripts && python3 final_ver_cam.py
ros2 run robot_hokuyo person_tracker_node --ros-args \
  --params-file ~/ros2_ws2/src/robot_hokuyo/leg_detector.yaml
ros2 launch robot_hokuyo display.launch.py     # RViz + mô hình robot
```

### 5.5. SLAM và Nav2
```bash
# Xây map
ros2 launch slam_toolbox online_async_launch.py \
  slam_params_file:=$HOME/ros2_ws2/src/robot_hokuyo/mapper_params_online_sync.yaml
# Lưu map
ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws2/src/robot_hokuyo/maps/my_map_save

# Dẫn đường với map đã lưu
ros2 run nav2_map_server map_server --ros-args \
  -p yaml_filename:=$HOME/ros2_ws2/src/robot_hokuyo/maps/my_map_save.yaml -p use_sim_time:=false
ros2 lifecycle set /map_server configure && ros2 lifecycle set /map_server activate
ros2 run nav2_amcl amcl --ros-args -p use_sim_time:=false -p transform_tolerance:=2.0 \
  -p base_frame_id:=base_footprint -p odom_frame_id:=odom -p map_frame_id:=map
ros2 lifecycle set /amcl configure && ros2 lifecycle set /amcl activate
ros2 launch nav2_bringup navigation_launch.py \
  params_file:=$HOME/ros2_ws2/src/robot_hokuyo/nav2_params.yaml
```

---

## 6. Lỗi thường gặp

| Hiện tượng | Cách xử lý |
|---|---|
| `RealSense2 not found` khi build | Chưa `sudo make install` librealsense (bước 2.2) |
| `No module named pyrealsense2` | Thiết lập `PYTHONPATH` (bước 2.3) |
| T265 báo busy / `Device or resource busy` | `pose_camera` và `final_ver_cam.py` đang mở cùng lúc → chỉ chạy 1 trong 2: `pkill -f final_ver_cam.py; pkill -f lib/robot_hokuyo/pose_camera` |
| `Cannot open LiDAR at /dev/ttyACM0` | Sai cổng hoặc thiếu quyền `dialout` (mục 3) |
| LiDAR/camera rớt kết nối cùng lúc | Nguồn USB: hub có nguồn + tắt autosuspend (mục 3), xem `dmesg -w` |
| Robot không chạy dù tracker `TRACKING` | Chưa gửi IP cho `tcp_client` hoặc `/camera_status` = False: `ros2 topic echo /camera_status` |
| Còn tiến trình cũ sau khi tắt GUI | `pkill -f lib/robot_hokuyo/` rồi `pkill -f final_ver_cam.py` |

> [!WARNING]
> Firmware ESP32 nên có **watchdog**: không nhận lệnh trong ~1 s thì tự dừng motor. Nếu không, khi Wi-Fi rớt hẳn, ESP32 sẽ giữ tốc độ cuối cùng.

