"""Run the AMR dashboard on the local computer and relay commands over BLE."""
import argparse
import asyncio
import base64
from collections import deque
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import queue
import struct
import threading
import time

from monitor import Decoder, FAULTS, GRID_SIDE, IMU, MAP_BYTES, MODES, ROBOT, listen_ble


ASSETS = Path(__file__).resolve().with_name("web")
POINT = struct.Struct("<HHBB")
CONTROL = struct.Struct("<HHBB7iIBBHH")
DRIVE_STATUS = struct.Struct("<5H")
LIDAR_YAW = struct.Struct("<h")
FILTERED_SCAN = struct.Struct("<IiiiB90H")
ROBOT_FIELDS = ("x", "y", "theta", "left", "right", "left_duty", "right_duty",
                "exit_ms", "return_ms", "scans", "icp", "mode", "fault")
CONTROL_FIELDS = ("step", "radius", "directions", "flags", "sx", "sy", "ex", "ey",
                  "start_theta", "wx", "wy", "ack_id", "command", "result", "front", "near")
DRIVE_FIELDS = ("speed", "kp", "ki", "kd", "effective_speed")
TELEMETRY_TIMEOUT_S = 6
RECONNECT_DELAY_S = 3
STATIC = {"/": ("index.html", "text/html; charset=utf-8"),
          "/dashboard.css": ("dashboard.css", "text/css; charset=utf-8"),
          "/dashboard.js": ("dashboard.js", "text/javascript; charset=utf-8")}


class Bridge:
    def __init__(self):
        self.lock = threading.Lock()
        self.thread = None
        self.stop = threading.Event()
        self.commands = queue.Queue(maxsize=8)
        self.connected = False
        self.connecting = False
        self.message = "等待连接"
        self.last_frame = 0.0
        self._clear_telemetry()

    def _clear_telemetry(self):
        self.robot = None
        self.control = None
        self.stats = None
        self.imu = None
        self.last_imu = 0.0
        self.last_robot = self.last_control = self.last_stats = 0.0
        self.last_raw_revolution = 0.0
        self.last_tick = None
        self.map_session = 0
        self.map = bytearray(GRID_SIDE * GRID_SIDE // 4)
        self.scan = []
        self.latest_scan = []
        self.scan_pose = None
        self.latest_scan_pose = None
        self.filtered_stamp = None
        self.filtered_half = None
        self.filtered_scan = []
        self.filtered_pose = None
        self.last_filtered = 0.0
        self.trail = deque(maxlen=320)

    def connect(self, device):
        with self.lock:
            if self.thread and self.thread.is_alive():
                raise ValueError("蓝牙连接正在使用")
            self._clear_telemetry()
            self.stop.clear()
            self.commands = queue.Queue(maxsize=8)
            self.connected = False
            self.connecting = True
            self.message = "正在查找蓝牙设备"
            self.thread = threading.Thread(target=self._communicate, args=(device,), daemon=True)
            self.thread.start()

    def _communicate(self, device):
        def connection(connected, message):
            with self.lock:
                self.connected, self.connecting, self.message = connected, False, message
                self.last_frame = time.monotonic()

        def telemetry_fresh():
            with self.lock:
                return time.monotonic() - self.last_frame <= TELEMETRY_TIMEOUT_S

        while not self.stop.is_set():
            decoder = Decoder(None, on_frame=self.receive)
            message = "蓝牙连接中断"
            try:
                asyncio.run(listen_ble(device, self.stop, self.commands, decoder, connection,
                                       telemetry_fresh=telemetry_fresh))
            except Exception as error:
                message = str(error) or "蓝牙操作超时"
            with self.lock:
                self.connected = False
                self.connecting = not self.stop.is_set()
                self.message = f"{message}，{RECONNECT_DELAY_S} 秒后重连" if self.connecting else "蓝牙已断开"
                self._clear_telemetry()
                # Commands from the previous connection must never run after reconnecting.
                self.commands = queue.Queue(maxsize=8)
            if self.stop.wait(RECONNECT_DELAY_S):
                break
            with self.lock:
                self.message = "正在重新连接蓝牙"
        connection(False, "蓝牙已断开")

    def send(self, text):
        if not isinstance(text, str):
            raise ValueError("请输入一条指令")
        text = text.strip()
        if not text or len(text) > 63 or any(not 32 <= ord(ch) <= 126 for ch in text):
            raise ValueError("指令须为一行 ASCII，最多 63 个字符")
        with self.lock:
            if not self.connected or self.stop.is_set():
                raise ValueError("请先连接蓝牙")
            if text == "STOP":
                while not self.commands.empty():
                    try:
                        self.commands.get_nowait()
                    except queue.Empty:
                        break
            try:
                self.commands.put_nowait((text + "\n").encode("ascii"))
            except queue.Full as error:
                raise ValueError("指令队列已满") from error

    def receive(self, kind, tick, payload):
        now = time.monotonic()
        with self.lock:
            self.last_frame = now
            if self.last_tick is not None and tick + 500 < self.last_tick:
                self._clear_telemetry()
            self.last_tick = tick
            if kind == 1 and len(payload) % POINT.size == 0:
                for angle, distance, _, start in POINT.iter_unpack(payload):
                    if start:
                        self.latest_scan, self.latest_scan_pose = self.scan, self.scan_pose
                        self.last_raw_revolution = now if self.latest_scan else 0.0
                        self.scan = []
                        self.scan_pose = self.robot
                    if len(self.scan) < 360:
                        self.scan.append((angle, distance))
            elif kind == 2 and len(payload) == IMU.size:
                self.imu = IMU.unpack(payload)[-1]
                self.last_imu = now
            elif kind == 3 and len(payload) >= 40 * 4:
                left, right = struct.unpack_from("<ii", payload, 38 * 4)
                self.stats = {"left_count": left, "right_count": right}
                self.last_stats = now
            elif kind == 4 and len(payload) == ROBOT.size:
                self.robot = dict(zip(ROBOT_FIELDS, ROBOT.unpack(payload)))
                self.last_robot = now
                mode = self.robot["mode"]
                if mode in (0, 1):
                    self.trail.clear()
                    if self.map_session:
                        self.map_session = 0
                        self.map[:] = bytes(len(self.map))
                elif mode in (2, 3, 4, 5, 6):
                    point = (self.robot["x"], self.robot["y"])
                    if not self.trail or sum(abs(a - b) for a, b in zip(point, self.trail[-1])) > 10:
                        self.trail.append(point)
            elif kind == 5 and len(payload) == 5 + MAP_BYTES:
                session = int.from_bytes(payload[:4], "little")
                row = payload[4]
                if row < GRID_SIDE and row % 2 == 0:
                    if session != self.map_session:
                        self.map_session = session
                        self.map[:] = bytes(len(self.map))
                    start = row * (GRID_SIDE // 4)
                    self.map[start:start + MAP_BYTES] = payload[5:]
            elif kind == 6 and len(payload) in (CONTROL.size, CONTROL.size + DRIVE_STATUS.size,
                                                CONTROL.size + DRIVE_STATUS.size + LIDAR_YAW.size):
                old_yaw = self.control.get("lidar_yaw") if self.control is not None else None
                self.control = dict(zip(CONTROL_FIELDS, CONTROL.unpack_from(payload)))
                if len(payload) > CONTROL.size:
                    self.control["drive"] = dict(zip(DRIVE_FIELDS,
                                                     DRIVE_STATUS.unpack_from(payload, CONTROL.size)))
                if len(payload) == CONTROL.size + DRIVE_STATUS.size + LIDAR_YAW.size:
                    self.control["lidar_yaw"] = LIDAR_YAW.unpack_from(
                        payload, CONTROL.size + DRIVE_STATUS.size)[0]
                    if old_yaw is not None and old_yaw != self.control["lidar_yaw"]:
                        self.filtered_half = None
                        self.filtered_scan = []
                        self.last_filtered = 0.0
                if not self.control["flags"] & 128 and self.map_session:
                    self.map_session = 0
                    self.map[:] = bytes(len(self.map))
                self.last_control = now
            elif kind == 7 and len(payload) == FILTERED_SCAN.size:
                stamp, x, y, theta, start, *ranges = FILTERED_SCAN.unpack(payload)
                if start == 0:
                    self.filtered_stamp, self.filtered_half = stamp, ranges
                elif start == 90 and stamp == self.filtered_stamp and self.filtered_half is not None:
                    self.filtered_scan = [(index * 128, distance * 4)
                                          for index, distance in enumerate(self.filtered_half + ranges)
                                          if distance]
                    self.filtered_pose = {"x": x, "y": y, "theta": theta}
                    self.last_filtered = now
                    self.filtered_half = None

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            robot = self.robot if self.connected and now - self.last_robot < 1.5 else None
            if robot is not None:
                mode, fault = robot["mode"], robot["fault"]
                robot = {**robot, "mode_label": MODES[mode] if mode < len(MODES) else str(mode),
                         "fault_label": FAULTS[fault] if fault < len(FAULTS) else str(fault)}
            control = self.control if self.connected and now - self.last_control < 1.5 else None
            has_filter = control is not None and "lidar_yaw" in control
            raw_scan = self.latest_scan if self.connected and now - self.last_raw_revolution < 1 else []
            raw_scan_pose = self.latest_scan_pose if raw_scan else None
            if has_filter:
                scan = self.filtered_scan if now - self.last_filtered < 1 else []
                scan_pose = self.filtered_pose
            else:
                scan = raw_scan
                scan_pose = raw_scan_pose
            return {
                "connected": self.connected,
                "connecting": self.connecting,
                "message": self.message,
                "robot": robot,
                "control": control,
                "stats": self.stats if self.connected and now - self.last_stats < 3 else None,
                "imu": self.imu if self.connected and now - self.last_imu < 1 else None,
                "scan": scan,
                "scan_pose": scan_pose,
                "scan_filtered": has_filter,
                "raw_scan": raw_scan,
                "raw_scan_pose": raw_scan_pose,
                "map_session": self.map_session,
                "map": base64.b64encode(self.map).decode("ascii") if self.map_session else "",
                "trail": list(self.trail),
            }


def handler_for(bridge, port):
    host = f"127.0.0.1:{port}"

    class Handler(BaseHTTPRequestHandler):
        def respond(self, status, body, content_type="application/json; charset=utf-8"):
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Content-Security-Policy",
                             "default-src 'self'; frame-ancestors 'none'; object-src 'none'")
            self.end_headers()
            self.wfile.write(body)

        def respond_json(self, status, value):
            self.respond(status, json.dumps(value, ensure_ascii=False).encode("utf-8"))

        def do_GET(self):
            if self.headers.get("Host") != host:
                self.respond_json(HTTPStatus.FORBIDDEN, {"error": "请使用本机启动地址"})
            elif self.path == "/api/state":
                self.respond_json(HTTPStatus.OK, bridge.snapshot())
            elif self.path in STATIC:
                name, content_type = STATIC[self.path]
                self.respond(HTTPStatus.OK, (ASSETS / name).read_bytes(), content_type)
            else:
                self.respond_json(HTTPStatus.NOT_FOUND, {"error": "页面不存在"})

        def do_POST(self):
            if (self.headers.get("Host") != host or self.headers.get("Origin") != f"http://{host}" or
                    self.headers.get_content_type() != "application/json"):
                self.respond_json(HTTPStatus.FORBIDDEN, {"error": "请从本机网页提交"})
                return
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size <= 512:
                    raise ValueError("请求长度无效")
                self.connection.settimeout(3)
                body = json.loads(self.rfile.read(size))
                if not isinstance(body, dict):
                    raise ValueError("请求格式无效")
                if self.path == "/api/connect":
                    device = body.get("device", "")
                    if not isinstance(device, str) or not 1 <= len(device.strip()) <= 64:
                        raise ValueError("请输入设备名或蓝牙地址")
                    bridge.connect(device.strip())
                elif self.path == "/api/disconnect":
                    bridge.stop.set()
                elif self.path == "/api/command":
                    bridge.send(body.get("command"))
                else:
                    self.respond_json(HTTPStatus.NOT_FOUND, {"error": "未知操作"})
                    return
                self.respond_json(HTTPStatus.ACCEPTED, {"queued": True})
            except (ValueError, OSError) as error:
                self.respond_json(HTTPStatus.BAD_REQUEST, {"error": str(error)})

        def log_message(self, *_args):
            pass

    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()
    bridge = Bridge()
    server = ThreadingHTTPServer(("127.0.0.1", args.port), handler_for(bridge, args.port))
    print(f"AMR Monitor: http://127.0.0.1:{args.port}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        bridge.stop.set()
        server.server_close()
        if bridge.thread is not None:
            bridge.thread.join(timeout=3)


if __name__ == "__main__":
    main()
