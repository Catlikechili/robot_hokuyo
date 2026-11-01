import sys
sys.path.append('/home/lac/librealsense/build/wrappers/python')

import pyrealsense2 as rs
import cv2
import numpy as np
import os
import time
import threading
from datetime import datetime
from geometry_msgs.msg import Point
from std_msgs.msg import Bool
import rclpy
from rclpy.node import Node

# ==================================================
# KHỞI TẠO NODE
# ==================================================
rclpy.init()
node = Node("camera_person")
pub = node.create_publisher(
    Point,
    "/person_detection",
    10)
status_pub = node.create_publisher(
    Bool,
    "/camera_status",
    10)


def publish_camera_status(is_ready: bool) -> None:
    msg = Bool()
    msg.data = is_ready
    status_pub.publish(msg)
    # Lưu ý: rclpy publish() gửi ngay, không cần spin_once (node này không có subscription/timer)

# ==================================================
# 0. KHỞI TẠO MÔ HÌNH AI
# ==================================================
prototxt_path = 'MobileNetSSD_deploy.prototxt'
caffemodel_path = 'MobileNetSSD_deploy.caffemodel'

if not os.path.exists(prototxt_path) or not os.path.exists(caffemodel_path):
    raise FileNotFoundError("Thiếu file mô hình MobileNet-SSD!")

net = cv2.dnn.readNetFromCaffe(prototxt_path, caffemodel_path)
net.setPreferableBackend(cv2.dnn.DNN_BACKEND_OPENCV)
net.setPreferableTarget(cv2.dnn.DNN_TARGET_CPU)

orig_w, orig_h = 848, 800
SCALE_FACTOR = 0.5
new_w, new_h = int(orig_w * SCALE_FACTOR), int(orig_h * SCALE_FACTOR)  # 424x400
image_size = (new_w, new_h)

# ==================================================
# 2. THAM SỐ NỘI THAM, MÉO (GỐC VÀ SCALE)
# ==================================================
# --- Ma trận nội tham gốc (dùng cho undistort) ---
K1_raw = np.array([[284.611786, 0.0, 420.233612],
                   [0.0, 285.758209, 407.466888],
                   [0.0, 0.0, 1.0]], dtype=np.float64)
K2_raw = np.array([[284.981995, 0.0, 428.147308],
                   [0.0, 286.101807, 405.857910],
                   [0.0, 0.0, 1.0]], dtype=np.float64)
D1 = np.array([-0.005314, 0.041641, -0.039234, 0.007532], dtype=np.float64)
D2 = np.array([-0.005123, 0.040124, -0.037531, 0.007122], dtype=np.float64)

# --- Ma trận nội tham đã scale (cho rectify) và coi méo = 0 ---
K1_scaled = K1_raw * SCALE_FACTOR
K1_scaled[2, 2] = 1.0
K2_scaled = K2_raw * SCALE_FACTOR
K2_scaled[2, 2] = 1.0
D1_zero = np.zeros(5, dtype=np.float64)
D2_zero = np.zeros(5, dtype=np.float64)

R_stereo = np.eye(3, dtype=np.float64)
T_stereo = np.array([[-0.064], [0.0], [0.0]], dtype=np.float64)

# ==================================================
# 3. TÍNH TOÁN BẢN ĐỒ GỘP (UNDISTORT + RESIZE + RECTIFY) 1 LẦN DUY NHẤT
# ==================================================
print("[INFO] Tính toán bản đồ gộp (Undistort + Resize + Rectification)...")
R1, R2, P1, P2, Q, roi1, roi2 = cv2.stereoRectify(
    K1_scaled, D1_zero, K2_scaled, D2_zero,
    image_size, R_stereo, T_stereo,
    flags=cv2.CALIB_ZERO_DISPARITY,
    alpha=0.0
)
rect_map1x, rect_map1y = cv2.initUndistortRectifyMap(K1_scaled, D1_zero, R1, P1, image_size, cv2.CV_32FC1)
rect_map2x, rect_map2y = cv2.initUndistortRectifyMap(K2_scaled, D2_zero, R2, P2, image_size, cv2.CV_32FC1)

# Tính trước bản đồ fisheye undistort ở kích thước gốc 848x800 (thay vì gọi fisheye.undistortImage mỗi frame)
undist_map1x, undist_map1y = cv2.fisheye.initUndistortRectifyMap(
    K1_raw, D1, np.eye(3), K1_raw, (orig_w, orig_h), cv2.CV_32FC1
)
undist_map2x, undist_map2y = cv2.fisheye.initUndistortRectifyMap(
    K2_raw, D2, np.eye(3), K2_raw, (orig_w, orig_h), cv2.CV_32FC1
)

# Gộp (compose) 3 phép biến đổi (undistort 848x800 -> resize 424x400 -> rectify 424x400)
# thành 1 cặp map CV_16SC2 duy nhất.
# Lúc chạy: thu nhỏ ảnh raw xuống 424x400 bằng INTER_AREA (khử răng cưa, tương đương bước resize gốc)
# rồi remap 1 lần trên ảnh nhỏ -> nhanh hơn và đọc ít bộ nhớ hơn so với remap trên ảnh 848x800.
def _compose_maps(undist_x, undist_y, rect_x, rect_y):
    # Toạ độ ảnh 424 -> ảnh 848 theo đúng quy ước tâm pixel của cv2.resize: src = (dst + 0.5) * 2 - 0.5
    sx = (rect_x + 0.5) * inv_scale - 0.5
    sy = (rect_y + 0.5) * inv_scale - 0.5
    # Ngoài vùng ảnh -> toạ độ âm lớn để lần remap cuối trả về pixel đen (giống undistortImage gốc)
    raw_x = cv2.remap(undist_x, sx, sy, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=-1000.0)
    raw_y = cv2.remap(undist_y, sx, sy, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=-1000.0)
    # Toạ độ ảnh raw 848 -> ảnh raw đã thu nhỏ 424: dst = (src + 0.5) / 2 - 0.5
    small_x = (raw_x + 0.5) * SCALE_FACTOR - 0.5
    small_y = (raw_y + 0.5) * SCALE_FACTOR - 0.5
    return small_x.astype(np.float32), small_y.astype(np.float32)

inv_scale = 1.0 / SCALE_FACTOR
combined_map1_x, combined_map1_y = _compose_maps(undist_map1x, undist_map1y, rect_map1x, rect_map1y)
combined_map2_x, combined_map2_y = _compose_maps(undist_map2x, undist_map2y, rect_map2x, rect_map2y)

fast_map1x, fast_map1y = cv2.convertMaps(combined_map1_x, combined_map1_y, cv2.CV_16SC2)
fast_map2x, fast_map2y = cv2.convertMaps(combined_map2_x, combined_map2_y, cv2.CV_16SC2)

# Giải phóng các map trung gian
del undist_map1x, undist_map1y, undist_map2x, undist_map2y
del combined_map1_x, combined_map1_y, combined_map2_x, combined_map2_y

# Lấy thông số từ P1 để tính góc
fx_rect = P1[0, 0]
fy_rect = P1[1, 1]
cx_rect = P1[0, 2]
cy_rect = P1[1, 2]
BASELINE = abs(1.0 / Q[3, 2]) if Q[3, 2] != 0 else 0.064
print(f"[INFO] fx={fx_rect:.2f}, fy={fy_rect:.2f}, cx={cx_rect:.2f}, cy={cy_rect:.2f}")

# ==================================================
# 4. KHỞI TẠO BỘ KHỚP LẬP THỂ (StereoSGBM)
# ==================================================
NUM_DISPARITIES = 64
BLOCK_SIZE = 5
stereo_matcher = cv2.StereoSGBM_create(
    minDisparity=0,
    numDisparities=NUM_DISPARITIES,
    blockSize=BLOCK_SIZE,
    # Ảnh xám 1 kênh -> P1/P2 theo khuyến nghị OpenCV dùng hệ số kênh = 1 (trước đây để 3 như ảnh màu)
    P1=8 * 1 * BLOCK_SIZE ** 2,
    P2=32 * 1 * BLOCK_SIZE ** 2,
    mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY  # nhanh hơn chế độ SGBM mặc định
)

# ==================================================
# 5. KHỞI TẠO FILE LOG
# ==================================================
log_dir = "logs"
if not os.path.exists(log_dir):
    os.makedirs(log_dir)

timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
log_filename = f"{log_dir}/t265_data_{timestamp}.txt"
csv_filename = f"{log_dir}/t265_data_{timestamp}.csv"

log_file = open(log_filename, 'w', encoding='utf-8')
csv_file = open(csv_filename, 'w', encoding='utf-8')

csv_file.write("Timestamp,KhoangCach(m),GocLech(do),CenterX,CenterY,BoxX1,BoxY1,BoxX2,BoxY2,Confidence\n")

log_file.write(f"=== T265 DATA LOG (Fast Combined Remap + Threaded Capture) ===\n")
log_file.write(f"Start Time: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
log_file.write(f"Image Size: {new_w}x{new_h}\n")
log_file.write(f"Processing Interval: 3.0 Hz\n")
log_file.write("=" * 50 + "\n\n")
log_file.flush()

# ==================================================
# 6. LUỒNG ĐỌC CAMERA CHUYÊN BIỆT (CHỐNG TRÀN BUFFER & AUTO-RECONNECT)
# ==================================================
class T265FrameGrabber:
    def __init__(self):
        self.pipe = rs.pipeline()
        self.cfg = rs.config()
        self.cfg.enable_stream(rs.stream.fisheye, 1)
        self.cfg.enable_stream(rs.stream.fisheye, 2)
        self.lock = threading.Lock()
        self.latest_pair = None
        self.latest_seq = 0
        self.connected = False
        self.running = True
        self.thread = threading.Thread(target=self._capture_loop, daemon=True)

    def start(self):
        self.thread.start()

    def _start_pipeline(self):
        try:
            self.pipe.stop()
        except Exception:
            pass
        try:
            print("[HỆ THỐNG] Đang kết nối Camera T265 (luồng Fisheye 1 & 2)...")
            self.pipe.start(self.cfg)
            self.connected = True
            print("[HỆ THỐNG] Kết nối Camera T265 thành công!")
            return True
        except Exception as e:
            self.connected = False
            print(f"[CẢNH BÁO] Chưa mở được T265 ({e}), thử lại sau 2s...")
            return False

    def _capture_loop(self):
        last_frame_ts = time.time()
        while self.running:
            if not self.connected:
                if not self._start_pipeline():
                    time.sleep(2.0)
                    continue
                last_frame_ts = time.time()

            try:
                # wait_for_frames chặn (đã nhả GIL) đến khi có cặp frame mới -> bỏ vòng poll + sleep
                try:
                    frames = self.pipe.wait_for_frames(2000)
                except RuntimeError:
                    print("[CẢNH BÁO] Quá 2s không nhận được frame từ T265 -> Khởi động lại pipeline...")
                    self.connected = False
                    continue

                f1 = frames.get_fisheye_frame(1)
                f2 = frames.get_fisheye_frame(2)
                if not f1 or not f2:
                    continue

                img1 = np.asanyarray(f1.get_data()).copy()
                img2 = np.asanyarray(f2.get_data()).copy()
                last_frame_ts = time.time()

                with self.lock:
                    self.latest_pair = (img1, img2)
                    self.latest_seq += 1

            except Exception as e:
                print(f"[LỖI CAMERA] Lỗi đọc luồng T265: {e} -> Đang kết nối lại...")
                self.connected = False
                time.sleep(1.0)

    def get_latest(self, last_processed_seq):
        with self.lock:
            if self.latest_pair is None or self.latest_seq == last_processed_seq:
                return None, None, last_processed_seq, self.connected
            return self.latest_pair[0], self.latest_pair[1], self.latest_seq, self.connected

    def stop(self):
        self.running = False
        if self.thread.is_alive():
            self.thread.join(timeout=2.0)
        try:
            self.pipe.stop()
        except Exception:
            pass


grabber = T265FrameGrabber()
grabber.start()

frame_count = 0
last_processed_seq = 0
last_process_time = 0.0
PROCESS_INTERVAL = 1.0 / 5.0  # Tăng lên 5Hz mượt mà vì thời gian xử lý đã giảm mạnh

print("\n[READY] Đang quét... (Fast Combined Remap + AI + StereoSGBM)")
print("---------------------------------------------------------")

try:
    while rclpy.ok():
        current_time = time.time()
        if (current_time - last_process_time) < PROCESS_INTERVAL:
            time.sleep(0.01)
            continue

        img_left_raw, img_right_raw, seq, is_connected = grabber.get_latest(last_processed_seq)
        if img_left_raw is None:
            if not is_connected:
                # Chỉ báo mất camera khi luồng đọc thật sự mất kết nối (không báo nhầm khi chỉ chưa có frame mới)
                publish_camera_status(False)
                time.sleep(0.2)
            else:
                time.sleep(0.005)
            continue

        last_processed_seq = seq
        last_process_time = current_time
        found_person = False

        publish_camera_status(True)

        # --- Thu nhỏ (INTER_AREA) + 1 lần remap gộp Undistort + Rectify trên ảnh 424x400 ---
        small_left = cv2.resize(img_left_raw, image_size, interpolation=cv2.INTER_AREA)
        small_right = cv2.resize(img_right_raw, image_size, interpolation=cv2.INTER_AREA)
        rectified_left = cv2.remap(small_left, fast_map1x, fast_map1y, cv2.INTER_LINEAR)
        rectified_right = cv2.remap(small_right, fast_map2x, fast_map2y, cv2.INTER_LINEAR)

        # --- AI phát hiện người trên ảnh rectified_left ---
        img_for_ai = cv2.resize(rectified_left, (300, 300))
        img_rgb = cv2.cvtColor(img_for_ai, cv2.COLOR_GRAY2BGR)
        blob = cv2.dnn.blobFromImage(img_rgb, 0.007843, (300, 300), 127.5)
        net.setInput(blob)
        detections = net.forward()

        scale_x = new_w / 300.0
        scale_y = new_h / 300.0

        for i in range(detections.shape[2]):
            confidence = float(detections[0, 0, i, 2])
            if confidence > 0.4:
                class_id = int(detections[0, 0, i, 1])
                if class_id == 15:  # person
                    box_300 = detections[0, 0, i, 3:7] * 300.0
                    x1_300, y1_300, x2_300, y2_300 = box_300.astype("int")

                    x1 = max(0, int(x1_300 * scale_x))
                    y1 = max(0, int(y1_300 * scale_y))
                    x2 = min(new_w - 1, int(x2_300 * scale_x))
                    y2 = min(new_h - 1, int(y2_300 * scale_y))

                    if x2 <= x1 or y2 <= y1:
                        continue

                    x_center = (x1 + x2) * 0.5
                    y_center = (y1 + y2) * 0.5

                    # --- Tính Disparity trên vùng crop ---
                    pad = 8
                    y1_p = max(0, y1 - pad)
                    y2_p = min(new_h, y2 + pad)
                    x_roi = max(0, x1 - pad)
                    # Mở rộng crop sang trái thêm NUM_DISPARITIES cột: SGBM không tính được disparity ở
                    # NUM_DISPARITIES cột đầu của crop (điểm khớp bên ảnh phải nằm ngoài crop) -> trước đây
                    # mất phần lớn pixel / lệch khoảng cách khi bbox hẹp
                    x1_p = max(0, x_roi - NUM_DISPARITIES)
                    x2_p = min(new_w, x2 + pad)

                    crop_left = rectified_left[y1_p:y2_p, x1_p:x2_p]
                    crop_right = rectified_right[y1_p:y2_p, x1_p:x2_p]

                    disparity_full = stereo_matcher.compute(crop_left, crop_right)
                    disparity_crop = disparity_full[:, x_roi - x1_p:].astype(np.float32) * (1.0 / 16.0)
                    valid_pixels = disparity_crop[(disparity_crop > 0.1) & (disparity_crop < NUM_DISPARITIES)]

                    if len(valid_pixels) == 0:
                        continue

                    avg_disparity = float(np.median(valid_pixels))
                    distance_z = (fx_rect * BASELINE) / avg_disparity

                    # --- Tính góc (có Z) ---
                    X_space = (x_center - cx_rect) * distance_z / fx_rect
                    angle_x = float(np.degrees(np.arctan2(X_space, distance_z)))

                    found_person = True
                    msg = Point()
                    msg.x = float(distance_z)
                    msg.y = float(np.deg2rad(angle_x))
                    msg.z = confidence
                    pub.publish(msg)

                    frame_count += 1
                    current_timestamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]

                    log_file.write(
                        f"Frame #{frame_count:06d} | Time: {current_timestamp} | "
                        f"Dist: {distance_z:.3f}m | Angle: {angle_x:.2f}deg | "
                        f"Box: ({x1},{y1})->({x2},{y2}) | Conf: {confidence:.3f}\n"
                    )
                    csv_file.write(
                        f"{current_timestamp},{distance_z:.3f},{angle_x:.2f},"
                        f"{x_center:.1f},{y_center:.1f},{x1},{y1},{x2},{y2},{confidence:.3f}\n"
                    )

                    # Chỉ flush xuống đĩa mỗi 10 frame để tránh nghẽn I/O
                    if frame_count % 10 == 0:
                        log_file.flush()
                        csv_file.flush()

                    print(f"[DATA] KhoangCach: {distance_z:.2f}m | GocLech: {angle_x:.1f}° | Frame: {frame_count}")
                    break  # chỉ xử lý 1 người đầu tiên

        if not found_person:
            msg = Point()
            msg.x = 0.0
            msg.y = 0.0
            msg.z = 0.0
            pub.publish(msg)

except KeyboardInterrupt:
    print("\n[HỆ THỐNG] Đang ngắt luồng...")

finally:
    publish_camera_status(False)
    grabber.stop()

    log_file.write("\n" + "=" * 50 + "\n")
    log_file.write(f"End Time: {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n")
    log_file.write(f"Total Frames Recorded: {frame_count}\n")
    log_file.write("=" * 50 + "\n")

    log_file.close()
    csv_file.close()

    print(f"\n[DONE] Đã ghi {frame_count} frame dữ liệu vào:")
    print(f"  - Log file: {log_filename}")
    print(f"  - CSV file: {csv_filename}")

    node.destroy_node()

    if rclpy.ok():
        rclpy.shutdown()
    print("[DONE] Đã đóng hệ thống.")