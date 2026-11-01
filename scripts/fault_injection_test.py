#!/usr/bin/env python3
"""Kiểm thử kịch bản lỗi cho chuỗi THEO DÕI NGƯỜI - không cần phần cứng.

    fake LiDAR (/scan) ─┐
    fake Camera (/person_detection, /camera_status) ─┼─> person_tracker_node ─/cmd_vel─> tcp_client ─TCP─> fake ESP32
                        └──────────────────────────────────────────────────────────────┘

Mỗi kịch bản: gây lỗi -> đo thời gian tới khi ESP32 nhận "0,0" -> kiểm tra robot KHÔNG chạy lại khi
còn lỗi -> khôi phục -> đo thời gian robot chạy lại.

Chạy trên máy ROS2 (sau colcon build + source install/setup.bash):
    python3 fault_injection_test.py
Dùng ROS_DOMAIN_ID riêng (87) + localhost-only nên KHÔNG ảnh hưởng robot thật đang chạy.
"""
import math
import os
import signal
import socket
import subprocess
import sys
import threading
import time

os.environ['ROS_DOMAIN_ID'] = os.environ.get('FAULT_TEST_DOMAIN', '87')
os.environ['ROS_LOCALHOST_ONLY'] = '1'

import rclpy  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from geometry_msgs.msg import Point  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from std_msgs.msg import Bool, String  # noqa: E402

TCP_PORT = 12345
STOP = '0,0'
PERSON_X, PERSON_Y, PERSON_R = 1.6, 0.0, 0.15   # người đứng trước robot 1.6 m (> target 1.0 m -> robot tiến)
LOG_DIR = '/tmp/fault_test_logs'


# ============================== FAKE ESP32 ==============================
class FakeEsp32:
    """TCP server giả lập ESP32: lưu mọi dòng lệnh nhận được kèm thời điểm (monotonic)."""

    def __init__(self, port):
        self.lines = []
        self.lock = threading.Lock()
        self.accepting = True
        self.kick_req = False
        self.connect_count = 0
        self.client = None
        self.running = True
        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(('127.0.0.1', port))
        self.srv.listen(4)
        self.srv.settimeout(0.1)
        threading.Thread(target=self._loop, daemon=True).start()

    def _drop(self):
        if self.client is not None:
            try:
                self.client.close()
            except OSError:
                pass
        self.client = None

    def _loop(self):
        buf = b''
        while self.running:
            if self.kick_req:
                self._drop()
                self.kick_req = False
            if self.client is None:
                try:
                    c, _ = self.srv.accept()
                except socket.timeout:
                    continue
                except OSError:
                    break
                if not self.accepting:
                    c.close()
                    continue
                c.settimeout(0.1)
                self.client, buf = c, b''
                self.connect_count += 1
                continue
            try:
                data = self.client.recv(1024)
                if not data:
                    self._drop()
                    continue
                buf += data
                while b'\n' in buf:
                    line, buf = buf.split(b'\n', 1)
                    with self.lock:
                        self.lines.append((time.monotonic(), line.decode(errors='replace').strip()))
            except socket.timeout:
                continue
            except OSError:
                self._drop()

    def disconnect_for(self, seconds):
        """Mô phỏng ESP32 reset / rớt Wi-Fi: cắt kết nối và từ chối kết nối mới trong `seconds`."""
        self.accepting = False
        self.kick_req = True
        threading.Timer(seconds, lambda: setattr(self, 'accepting', True)).start()

    def since(self, t0):
        with self.lock:
            return [(t, l) for (t, l) in self.lines if t >= t0]

    def wait_line(self, pred, t0, timeout):
        """Trả về độ trễ (s) từ t0 tới dòng đầu tiên thỏa pred, hoặc None nếu quá timeout."""
        deadline = t0 + timeout
        while time.monotonic() < deadline:
            for t, l in self.since(t0):
                if pred(l):
                    return t - t0
            time.sleep(0.02)
        return None

    def close(self):
        self.running = False
        self._drop()
        self.srv.close()


# ============================== FAKE SENSORS ==============================
class Harness(Node):
    def __init__(self):
        super().__init__('fault_injection_harness')
        self.scan_on = True          # LiDAR có gửi dữ liệu
        self.person_in_scan = True   # LiDAR thấy người
        self.cam_on = True           # node camera còn sống (gửi /person_detection + /camera_status)
        self.cam_sees = True         # camera thấy người (z > 0.5)
        self.cam_status = True       # giá trị /camera_status
        self.state = ''
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.det_pub = self.create_publisher(Point, '/person_detection', 10)
        self.status_pub = self.create_publisher(Bool, '/camera_status', 10)
        self.ip_pub = self.create_publisher(String, '/ip_connect', 10)
        self.create_subscription(String, '/person_tracker/state', self._on_state, 10)
        self.n = 682
        self.amin, self.amax = -2.0944, 2.0944
        self.inc = (self.amax - self.amin) / (self.n - 1)
        self.r_person = self._ranges(True)
        self.r_empty = self._ranges(False)
        self.create_timer(0.1, self._pub_scan)   # LiDAR 10 Hz
        self.create_timer(0.2, self._pub_cam)    # camera AI 5 Hz

    def _on_state(self, msg):
        self.state = msg.data

    def _ranges(self, with_person):
        out = []
        for i in range(self.n):
            a = self.amin + i * self.inc
            dx, dy = math.cos(a), math.sin(a)
            r = 4.0  # tường xa (bị lọc > 2.5 m trong tracker)
            if with_person:
                b = dx * PERSON_X + dy * PERSON_Y
                disc = b * b - (PERSON_X ** 2 + PERSON_Y ** 2 - PERSON_R ** 2)
                if disc >= 0.0:
                    t = b - math.sqrt(disc)
                    if t > 0.0:
                        r = t
            out.append(r)
        return out

    def _pub_scan(self):
        if not self.scan_on:
            return
        m = LaserScan()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'lidar_link'
        m.angle_min, m.angle_max, m.angle_increment = self.amin, self.amax, self.inc
        m.scan_time, m.range_min, m.range_max = 0.1, 0.02, 30.0
        m.ranges = self.r_person if self.person_in_scan else self.r_empty
        self.scan_pub.publish(m)

    def _pub_cam(self):
        if not self.cam_on:
            return
        p = Point()
        if self.cam_sees:
            p.x = math.hypot(PERSON_X, PERSON_Y)
            p.y = -math.atan2(PERSON_Y, PERSON_X)   # tracker dùng angle = -msg.y
            p.z = 0.9
        self.det_pub.publish(p)
        self.status_pub.publish(Bool(data=self.cam_status))

    def send_ip(self):
        self.ip_pub.publish(String(data=f'127.0.0.1:{TCP_PORT}'))


# ============================== PROCESS HELPERS ==============================
def start_node(name, exe):
    os.makedirs(LOG_DIR, exist_ok=True)
    log = open(os.path.join(LOG_DIR, f'{name}.log'), 'a')
    log.write(f'\n===== start {time.strftime("%H:%M:%S")} =====\n')
    log.flush()
    return subprocess.Popen(['ros2', 'run', 'robot_hokuyo', exe], cwd=LOG_DIR, stdout=log,
                            stderr=subprocess.STDOUT, start_new_session=True)


def stop_node(p, sig=signal.SIGINT, timeout=5.0):
    if p is None or p.poll() is not None:
        return
    try:
        os.killpg(p.pid, sig)
        p.wait(timeout)
    except subprocess.TimeoutExpired:
        os.killpg(p.pid, signal.SIGKILL)
        p.wait()
    except ProcessLookupError:
        pass


# ============================== TEST RUNNER ==============================
class Runner:
    def __init__(self, h, esp):
        self.h, self.esp, self.results = h, esp, []
        self.tracker = None
        self.tcp = None

    def record(self, name, ok, detail):
        self.results.append((name, ok, detail))
        print(f"  -> {'PASS' if ok else 'FAIL'}: {detail}")

    def wait_state(self, prefix, timeout):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if self.h.state.startswith(prefix):
                return True
            time.sleep(0.05)
        return False

    def moving(self, l):
        return l != STOP

    def connect_tcp(self, timeout=15.0):
        n0 = self.esp.connect_count
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if self.esp.connect_count > n0:
                return True
            self.h.send_ip()
            time.sleep(0.5)
        return False

    def baseline(self):
        print('\n[0] Baseline: robot phải bám theo người')
        t0 = time.monotonic()
        lat = self.esp.wait_line(self.moving, t0, 10.0)
        st = self.wait_state('TRACKING', 3.0)
        ok = lat is not None and st
        self.record('Baseline', ok, f'lệnh chạy sau {lat if lat is None else round(lat, 2)} s, state={self.h.state}')
        if not ok:
            print('  !! Tracker không nhận ra người giả lập -> xem log trong', LOG_DIR,
                  '(có thể chỉnh PERSON_X/PERSON_R cho phù hợp bộ lọc person_filter)')
        return ok

    def fault(self, name, inject, restore, max_stop, max_resume, state=None):
        """Chung cho mọi kịch bản mất tín hiệu."""
        print(f'\n[{len(self.results)}] {name}')
        time.sleep(1.0)  # để hệ thống ổn định ở trạng thái chạy
        t0 = time.monotonic()
        inject()
        lat = self.esp.wait_line(lambda l: l == STOP, t0, max_stop + 2.0)
        state_ok = True if state is None else self.wait_state(state, max_stop + 1.0)
        time.sleep(1.5)  # giữ lỗi thêm 1.5 s: robot KHÔNG được chạy lại
        t_stop = t0 + (lat if lat is not None else 0.0)
        relapse = [l for (t, l) in self.esp.since(t_stop + 0.15) if l != STOP]
        t1 = time.monotonic()
        restore()
        lat2 = self.esp.wait_line(self.moving, t1, max_resume + 2.0)
        ok = (lat is not None and lat <= max_stop and state_ok and not relapse
              and lat2 is not None and lat2 <= max_resume)
        self.record(name, ok,
                    f'dừng sau {None if lat is None else round(lat, 2)} s (≤{max_stop}), '
                    f'state={self.h.state if state else "-"}{"" if state_ok else " (sai)"}, '
                    f'chạy lại khi còn lỗi={len(relapse)} lệnh, '
                    f'phục hồi sau {None if lat2 is None else round(lat2, 2)} s (≤{max_resume})')

    def run(self):
        h, esp = self.h, self.esp
        self.tracker = start_node('person_tracker_node', 'person_tracker_node')
        self.tcp = start_node('tcp_client', 'tcp_client')
        print('Đang chờ tcp_client kết nối fake ESP32 ...')
        if not self.connect_tcp():
            self.record('Kết nối TCP', False, 'tcp_client không kết nối tới 127.0.0.1:%d' % TCP_PORT)
            return
        if not self.baseline():
            return

        def s(attr, val):
            return lambda: setattr(h, attr, val)

        self.fault('LiDAR mất tín hiệu (rút cáp / driver treo)',
                   s('scan_on', False), s('scan_on', True), 1.0, 3.0, 'WAIT_LIDAR')
        self.fault('Camera mất tín hiệu (node camera chết)',
                   s('cam_on', False), s('cam_on', True), 1.7, 3.0, 'WAIT_CAMERA')
        self.fault('Camera không thấy người',
                   s('cam_sees', False), s('cam_sees', True), 1.5, 3.0, 'SEARCHING')
        self.fault('LiDAR không thấy người (bị che)',
                   s('person_in_scan', False), s('person_in_scan', True), 1.5, 3.0, 'SEARCHING')
        self.fault('/camera_status = False',
                   s('cam_status', False), s('cam_status', True), 0.5, 2.0)

        def kill_tracker():
            stop_node(self.tracker, signal.SIGKILL)

        def restart_tracker():
            self.tracker = start_node('person_tracker_node', 'person_tracker_node')
        self.fault('person_tracker_node crash (SIGKILL)', kill_tracker, restart_tracker, 1.0, 10.0)

        # --- ESP32 rớt kết nối: tcp_client phải tự kết nối lại và gửi lệnh tiếp ---
        print(f'\n[{len(self.results)}] ESP32 rớt kết nối 3 s')
        n0 = esp.connect_count
        esp.disconnect_for(3.0)
        t1 = time.monotonic() + 3.0
        lat = None
        while time.monotonic() < t1 + 8.0:
            if esp.connect_count > n0 and esp.accepting:
                lat = esp.wait_line(self.moving, time.monotonic(), 3.0)
                break
            time.sleep(0.1)
        self.record('ESP32 rớt kết nối 3 s', lat is not None,
                    f'kết nối lại={esp.connect_count > n0}, chạy lại={lat is not None} '
                    f'(sau {round(time.monotonic() - t1, 1)} s kể từ khi ESP32 sẵn sàng)')

        # --- tcp_client tắt: phải gửi "0,0" trước khi đóng socket ---
        print(f'\n[{len(self.results)}] tcp_client tắt (Ctrl+C)')
        time.sleep(1.0)
        t0 = time.monotonic()
        stop_node(self.tcp, signal.SIGINT)
        lat = esp.wait_line(lambda l: l == STOP, t0, 3.0)
        self.record('tcp_client tắt (Ctrl+C)', lat is not None,
                    f'ESP32 nhận "0,0" trước khi mất kết nối: {lat is not None}')

    def cleanup(self):
        stop_node(self.tracker)
        stop_node(self.tcp)


def main():
    rclpy.init()
    h = Harness()
    ex = MultiThreadedExecutor()
    ex.add_node(h)
    threading.Thread(target=ex.spin, daemon=True).start()
    esp = FakeEsp32(TCP_PORT)
    r = Runner(h, esp)
    try:
        r.run()
    except KeyboardInterrupt:
        print('Ngắt bởi người dùng')
    finally:
        r.cleanup()
        esp.close()
        ex.shutdown()
        h.destroy_node()
        rclpy.shutdown()

    print('\n================ KẾT QUẢ ================')
    for name, ok, detail in r.results:
        print(f"{'PASS' if ok else 'FAIL'}  {name}")
    n_fail = sum(1 for _, ok, _ in r.results if not ok)
    print(f'{len(r.results) - n_fail}/{len(r.results)} PASS. Log các node: {LOG_DIR}')
    sys.exit(1 if n_fail or not r.results else 0)


if __name__ == '__main__':
    main()

