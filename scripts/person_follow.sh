#!/usr/bin/env bash
# =====================================================================
#  Kịch bản THEO DÕI NGƯỜI (LiDAR + Camera AI + Tracker + TCP ESP32)
#  - Kiểm tra phần cứng & tiến trình xung đột trước khi chạy
#  - Chạy launch/person_follow.launch.py (các node tự respawn)
#  - Ctrl+C: dừng toàn bộ, tcp_client gửi "0,0" cho ESP32 trước khi thoát
#
#  Dùng:  ./person_follow.sh [ESP32_IP[:PORT]] [LIDAR_PORT]
#  Biến môi trường: WS (mặc định ~/ros2_ws2), WITH_TCP (auto|true|false)
# =====================================================================
set -u

WS="${WS:-$HOME/ros2_ws2}"
ESP32_IP="${1:-}"
LIDAR_PORT="${2:-/dev/ttyACM0}"
WITH_TCP="${WITH_TCP:-auto}"

ok()   { echo -e "  [\e[32mOK\e[0m]   $*"; }
warn() { echo -e "  [\e[33mWARN\e[0m] $*"; }
err()  { echo -e "  [\e[31mERR\e[0m]  $*"; }

# ---------- 0. Môi trường ROS ----------
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if ! source "$WS/install/setup.bash" 2>/dev/null; then
    err "Không tìm thấy $WS/install/setup.bash -> hãy colcon build trước"; exit 1
fi

echo "== 1. Kiểm tra phần cứng =="
if [ -e "$LIDAR_PORT" ]; then
    if [ -r "$LIDAR_PORT" ] && [ -w "$LIDAR_PORT" ]; then ok "LiDAR $LIDAR_PORT"
    else warn "Không có quyền đọc/ghi $LIDAR_PORT -> sudo usermod -aG dialout \$USER (rồi đăng nhập lại)"; fi
else
    warn "Chưa thấy $LIDAR_PORT (publish_lidar sẽ chờ và tự kết nối khi cắm)"
fi

if command -v lsusb >/dev/null; then
    if lsusb -d 8087:0b37 >/dev/null 2>&1 || lsusb -d 03e7:2150 >/dev/null 2>&1; then ok "Camera T265"
    else warn "Chưa thấy T265 trên USB (camera sẽ chờ và tự kết nối khi cắm)"; fi
fi

AUTOSUSPEND="$(cat /sys/module/usbcore/parameters/autosuspend 2>/dev/null || echo '?')"
if [ "$AUTOSUSPEND" != "-1" ]; then
    warn "USB autosuspend = $AUTOSUSPEND s -> thiết bị USB có thể bị ngắt khi rảnh."
    warn "  Tạm thời: echo -1 | sudo tee /sys/module/usbcore/parameters/autosuspend"
fi

echo "== 2. Dọn tiến trình xung đột =="
kill_pattern() {
    if pgrep -f "$1" >/dev/null; then
        warn "Đang chạy '$1' -> dừng"
        pkill -INT -f "$1"; sleep 1.5
        pgrep -f "$1" >/dev/null && pkill -KILL -f "$1"
    fi
}
# pose_camera giữ T265 -> final_ver_cam.py không mở được; leg_follower_node cũng publish /cmd_vel
for p in lib/robot_hokuyo/pose_camera lib/robot_hokuyo/leg_follower_node \
         final_ver_cam.py lib/robot_hokuyo/person_tracker_node lib/robot_hokuyo/publish_lidar; do
    kill_pattern "$p"
done

if [ "$WITH_TCP" = "auto" ]; then
    if pgrep -f "lib/robot_hokuyo/robot_gui" >/dev/null; then
        WITH_TCP=false; warn "GUI đang chạy (đã có tcp_client) -> không chạy tcp_client thứ 2"
    else
        WITH_TCP=true; kill_pattern lib/robot_hokuyo/tcp_client
    fi
fi
ok "with_tcp=$WITH_TCP"
[ "$WITH_TCP" = "true" ] && [ -z "$ESP32_IP" ] && warn "Chưa truyền IP ESP32 -> robot sẽ không chạy cho tới khi có /ip_connect"

echo "== 3. Chạy kịch bản (Ctrl+C để dừng) =="
ros2 launch robot_hokuyo person_follow.launch.py \
    lidar_port:="$LIDAR_PORT" esp32_ip:="$ESP32_IP" with_tcp:="$WITH_TCP" &
LAUNCH_PID=$!

cleanup() {
    echo; echo "== Dừng kịch bản =="
    kill -INT "$LAUNCH_PID" 2>/dev/null
    for _ in $(seq 1 10); do kill -0 "$LAUNCH_PID" 2>/dev/null || break; sleep 0.5; done
    kill -KILL "$LAUNCH_PID" 2>/dev/null
    # Phòng orphan (ros2 run/launch không chuyển tiếp tín hiệu kịp)
    for p in final_ver_cam.py lib/robot_hokuyo/person_tracker_node lib/robot_hokuyo/publish_lidar; do
        pkill -INT -f "$p" 2>/dev/null
    done
    [ "$WITH_TCP" = "true" ] && pkill -INT -f lib/robot_hokuyo/tcp_client 2>/dev/null
    exit 0
}
trap cleanup INT TERM
wait "$LAUNCH_PID"

