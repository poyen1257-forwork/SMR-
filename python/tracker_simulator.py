"""接收官方 FARO 與 Xsens 串流、即時顯示，並轉送到本機控制程式。

遠端來源各自連到本程式：FARO SDK publisher -> TCP 5020；Xsens reader -> TCP 5021。
本程式從 FARO 距離／Azimuth／Zenith 計算 Tracker 原點下的 XYZ，僅以 X/Y 繪圖；
本機以 SSH reverse-forward 接收遠端 loopback 5020/5021，再把資料交給同機
faro_yaw_follow.py:5010/5012；不需要本機防火牆開放遠端進站。
所有來源與目的連線皆自動重試；畫面不再產生拖曳或手動輸入的模擬座標。

啟動：python python/tracker_simulator.py
"""

from __future__ import annotations

import getpass
import json
import math
import os
import queue
import socket
import threading
import time
import tkinter as tk
from tkinter import ttk

try:
    from .ssh_reverse_tunnel import SSHReverseTunnel
except ImportError:
    from ssh_reverse_tunnel import SSHReverseTunnel


# Local loopback listeners; the SSH reverse tunnel carries remote samples here.
FARO_SOURCE_BIND = "127.0.0.1"
FARO_SOURCE_PORT = 5020
IMU_SOURCE_BIND = "127.0.0.1"
IMU_SOURCE_PORT = 5021
FOLLOW_HOST = os.environ.get("SMR_FOLLOW_HOST", "127.0.0.1")
FOLLOW_FARO_PORT = 5010
FOLLOW_IMU_PORT = 5012
YAW_TELEMETRY_BIND = "127.0.0.1"
YAW_TELEMETRY_PORT = 5011
REMOTE_HOST = "10.127.162.57"
REMOTE_USER = "pmc64"

CONNECT_TIMEOUT_S = 1.0
RECONNECT_DELAY_S = 0.5
MAX_LINE_BYTES = 65536
DEFAULT_VIEW_SCALE = 100.0  # mm per 100 px
MIN_VIEW_SCALE = 1.0
MAX_VIEW_SCALE = 1_000_000.0
ZOOM_FACTOR = 1.25


def parse_faro_sdk_line(line: bytes) -> dict[str, float | int] | None:
    """Validate a normalized official SDK sample (radians and metres)."""
    try:
        packet = json.loads(line.decode("utf-8"))
        if not isinstance(packet, dict):
            return None
        status = packet.get("status", 0)
        if packet.get("type", "faro_measurement") != "faro_measurement":
            return None
        if status not in (0, "0", "Accurate") or isinstance(status, bool):
            return None
        azimuth = float(packet["azimuth_rad"])
        zenith = float(packet["zenith_rad"])
        distance_m = float(packet["distance_m"])
        # Inputs must remain representable in the controller's degrees/mm units.
        if not all(math.isfinite(value) for value in (
            azimuth, zenith, distance_m, math.degrees(azimuth), distance_m * 1000.0,
        )):
            return None
        if distance_m <= 0.0 or not 0.0 <= zenith <= math.pi:
            return None
        result = {
            "azimuth_rad": azimuth,
            "zenith_rad": zenith,
            "distance_m": distance_m,
            "timestamp_ns": time.time_ns(),
        }
        # Preserve SDK measurement identity; a new receipt time is not a new measurement.
        source_id = packet.get("timestamp_ns")
        if type(source_id) is int and source_id > 0:
            result["measurement_id"] = source_id
        return result
    except (UnicodeDecodeError, json.JSONDecodeError, KeyError, TypeError, ValueError, OverflowError):
        return None


def faro_xyz_mm(sample: dict[str, float | int]) -> tuple[float, float, float]:
    """Convert official spherical SDK units to Cartesian coordinates from Tracker origin."""
    distance = float(sample["distance_m"])
    azimuth = float(sample["azimuth_rad"])
    zenith = float(sample["zenith_rad"])
    horizontal = distance * math.sin(zenith)
    return (
        horizontal * math.cos(azimuth) * 1000.0,
        horizontal * math.sin(azimuth) * 1000.0,
        distance * math.cos(zenith) * 1000.0,
    )


def encode_faro_for_controller(sample: dict[str, float | int]) -> bytes:
    packet = {
        "distance_mm": float(sample["distance_m"]) * 1000.0,
        "azimuth_deg": math.degrees(float(sample["azimuth_rad"])),
        "zenith_deg": math.degrees(float(sample["zenith_rad"])),
        "timestamp_ns": int(sample["timestamp_ns"]),
        "valid": True,
    }
    if "measurement_id" in sample:
        packet["measurement_id"] = int(sample["measurement_id"])
    return json.dumps(packet, allow_nan=False, separators=(",", ":")).encode() + b"\n"


def parse_imu_sample(line: bytes) -> tuple[dict[str, object], float] | None:
    """Validate reader output and translate its clock to this host's arrival clock."""
    try:
        packet = json.loads(line.decode("utf-8"))
        if not isinstance(packet, dict):
            return None
        yaw = float(packet["yaw"])
        quaternion = tuple(float(packet[key]) for key in ("q_w", "q_x", "q_y", "q_z"))
        norm = math.sqrt(sum(value * value for value in quaternion))
        if packet.get("stream_version") != 1 or not math.isfinite(yaw) or not 0.9 <= norm <= 1.1:
            return None
        local_ns = time.time_ns()
        source_ns = int(packet["host_read_ns"])
        if source_ns <= 0:
            return None
        packet["reader_host_read_ns"] = source_ns
        packet["host_read_ns"] = local_ns
        packet["imu_tx_ns"] = local_ns
        # Reject non-finite optional fields before the forwarding worker encodes JSON.
        json.dumps(packet, allow_nan=False)
        return packet, yaw
    except (UnicodeDecodeError, json.JSONDecodeError, KeyError, TypeError, ValueError, OverflowError):
        return None


class TrackerSimulator:
    def __init__(self, root: tk.Tk, remote_password: str) -> None:
        self.root = root
        root.title("FARO / Xsens 即時位置")
        root.geometry("1100x720")
        root.minsize(850, 580)
        root.protocol("WM_DELETE_WINDOW", self.close)

        self.stop_event = threading.Event()
        self.ui_queue: queue.Queue[tuple[str, object]] = queue.Queue(maxsize=20)
        self.forward_queues = {"faro": queue.Queue(maxsize=1), "imu": queue.Queue(maxsize=1)}
        self.latest_lock = threading.Lock()
        self.xyz_mm: tuple[float, float, float] | None = None
        self.azimuth_deg: float | None = None
        self.distance_m: float | None = None
        self.zenith_deg: float | None = None
        self.imu_yaw_deg: float | None = None
        self.motor_heading_deg: float | None = None
        self.motor_heading_source = "encoder"
        self.motor_heading_received_at: float | None = None
        self.view_scale = DEFAULT_VIEW_SCALE
        self.scale_var = tk.StringVar(value=f"{DEFAULT_VIEW_SCALE:g}")
        self.view_range_var = tk.StringVar(value="")
        self.position_var = tk.StringVar(value="等待 FARO SDK 量測")
        self.status_var = tk.StringVar(value="啟動自動連線；等待 FARO / Xsens 資料")
        self.direction_var = tk.StringVar(value="等待 Xsens 姿態")
        self.listeners: list[socket.socket] = []
        self.threads: list[threading.Thread] = []
        self.yaw_listener: socket.socket | None = None
        self.remote_tunnel = SSHReverseTunnel(
            REMOTE_HOST,
            REMOTE_USER,
            remote_password,
            (FARO_SOURCE_PORT, IMU_SOURCE_PORT),
            on_status=lambda message: self._ui_put(("status", message)),
        )

        self._build_ui()
        self._start_services()
        self.remote_tunnel.start()
        self.root.after(100, self._poll_updates)

    def _build_ui(self) -> None:
        shell = ttk.Frame(self.root, padding=12)
        shell.pack(fill="both", expand=True)
        sidebar = ttk.Frame(shell, width=290)
        sidebar.pack(side="left", fill="y", padx=(0, 12))
        sidebar.pack_propagate(False)
        ttk.Label(sidebar, text="即時 Tracker 定位", font=("Segoe UI", 17, "bold")).pack(anchor="w")
        ttk.Label(sidebar, text="Tracker 固定為原點；位置由 FARO 官方球面量測換算。", wraplength=275).pack(anchor="w", pady=(4, 14))
        ttk.Label(sidebar, text=f"FARO SDK publisher → TCP {FARO_SOURCE_PORT}").pack(anchor="w", pady=3)
        ttk.Label(sidebar, text=f"Xsens reader → TCP {IMU_SOURCE_PORT}").pack(anchor="w", pady=3)
        ttk.Label(sidebar, text=f"控制端 → {FOLLOW_HOST}:{FOLLOW_FARO_PORT}/{FOLLOW_IMU_PORT}", wraplength=275).pack(anchor="w", pady=3)
        ttk.Label(sidebar, textvariable=self.status_var, wraplength=275).pack(anchor="w", pady=(10, 18))
        ttk.Separator(sidebar).pack(fill="x", pady=6)
        ttk.Label(sidebar, text="FARO 座標（Tracker 原點）", font=("Segoe UI", 11, "bold")).pack(anchor="w", pady=(8, 4))
        ttk.Label(sidebar, textvariable=self.position_var, font=("Consolas", 11), wraplength=275).pack(anchor="w", pady=4)
        ttk.Label(sidebar, textvariable=self.direction_var, wraplength=275).pack(anchor="w", pady=4)
        ttk.Label(
            sidebar,
            text="橘點：Tracker 追蹤的 Nest／SMR 反射球、IMU 與馬達共點\n藍箭頭：IMU 朝向　綠箭頭：馬達朝向（虛線為初始假設）",
            wraplength=275,
        ).pack(anchor="w", pady=4)
        ttk.Separator(sidebar).pack(fill="x", pady=12)
        toolbar = ttk.Frame(sidebar)
        toolbar.pack(fill="x")
        ttk.Button(toolbar, text="−", width=3, command=lambda: self.zoom_view(ZOOM_FACTOR)).pack(side="left")
        ttk.Button(toolbar, text="+", width=3, command=lambda: self.zoom_view(1 / ZOOM_FACTOR)).pack(side="left", padx=4)
        ttk.Button(toolbar, text="適合畫面", command=self.fit_view).pack(side="left", padx=4)
        ttk.Label(sidebar, text="mm / 100 px").pack(anchor="w", pady=(14, 3))
        scale_row = ttk.Frame(sidebar)
        scale_row.pack(fill="x")
        ttk.Entry(scale_row, textvariable=self.scale_var, width=12).pack(side="left")
        ttk.Button(scale_row, text="套用", command=self.apply_view_scale).pack(side="left", padx=4)
        ttk.Label(sidebar, textvariable=self.view_range_var).pack(anchor="w", pady=8)

        self.canvas = tk.Canvas(shell, background="#f4f7f6", highlightthickness=1, highlightbackground="#ccd6d4")
        self.canvas.pack(side="left", fill="both", expand=True)
        self.canvas.bind("<Configure>", lambda _event: self.redraw())
        self.canvas.bind("<MouseWheel>", self._zoom_wheel)
        self.canvas.bind("<Button-4>", self._zoom_wheel)
        self.canvas.bind("<Button-5>", self._zoom_wheel)

    def _start_services(self) -> None:
        for name, host, port in (
            ("faro", FARO_SOURCE_BIND, FARO_SOURCE_PORT),
            ("imu", IMU_SOURCE_BIND, IMU_SOURCE_PORT),
        ):
            listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            listener.bind((host, port))
            listener.listen(2)
            listener.settimeout(0.5)
            self.listeners.append(listener)
            thread = threading.Thread(target=self._source_loop, args=(name, listener), daemon=True)
            thread.start()
            self.threads.append(thread)
            sender = threading.Thread(target=self._forward_loop, args=(name,), daemon=True)
            sender.start()
            self.threads.append(sender)

        self.yaw_listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.yaw_listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.yaw_listener.bind((YAW_TELEMETRY_BIND, YAW_TELEMETRY_PORT))
        self.yaw_listener.listen(1)
        self.yaw_listener.settimeout(0.5)
        yaw_thread = threading.Thread(target=self._yaw_loop, daemon=True)
        yaw_thread.start()
        self.threads.append(yaw_thread)

    def _source_loop(self, name: str, listener: socket.socket) -> None:
        while not self.stop_event.is_set():
            try:
                client, address = listener.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            self._ui_put(("status", f"{name.upper()} connected: {address[0]}:{address[1]}"))
            with client:
                client.settimeout(0.5)
                buffer = bytearray()
                while not self.stop_event.is_set():
                    try:
                        chunk = client.recv(16384)
                    except socket.timeout:
                        continue
                    except OSError:
                        break
                    if not chunk:
                        break
                    buffer.extend(chunk)
                    if len(buffer) > MAX_LINE_BYTES and b"\n" not in buffer:
                        break
                    while b"\n" in buffer:
                        line, _, remainder = buffer.partition(b"\n")
                        buffer[:] = remainder
                        if len(line) > MAX_LINE_BYTES:
                            continue
                        if name == "faro":
                            sample = parse_faro_sdk_line(line)
                            if sample is None:
                                continue
                            x_mm, y_mm, z_mm = faro_xyz_mm(sample)
                            with self.latest_lock:
                                self.xyz_mm = (x_mm, y_mm, z_mm)
                                self.azimuth_deg = math.degrees(float(sample["azimuth_rad"]))
                                self.zenith_deg = math.degrees(float(sample["zenith_rad"]))
                                self.distance_m = float(sample["distance_m"])
                            self._queue_latest("faro", encode_faro_for_controller(sample))
                            self._ui_put(("faro", (x_mm, y_mm, z_mm, self.azimuth_deg, self.zenith_deg, self.distance_m)))
                        else:
                            parsed = parse_imu_sample(line)
                            if parsed is None:
                                continue
                            packet, yaw = parsed
                            with self.latest_lock:
                                self.imu_yaw_deg = yaw
                            encoded = json.dumps(packet, allow_nan=False, separators=(",", ":")).encode() + b"\n"
                            self._queue_latest("imu", encoded)
                            self._ui_put(("imu", yaw))
            self._ui_put(("status", f"{name.upper()} source disconnected; reconnecting automatically"))

    def _queue_latest(self, name: str, payload: bytes) -> None:
        channel = self.forward_queues[name]
        try:
            channel.put_nowait(payload)
        except queue.Full:
            try:
                channel.get_nowait()
            except queue.Empty:
                pass
            try:
                channel.put_nowait(payload)
            except queue.Full:
                pass

    def _forward_loop(self, name: str) -> None:
        port = FOLLOW_FARO_PORT if name == "faro" else FOLLOW_IMU_PORT
        client = None
        channel = self.forward_queues[name]
        while not self.stop_event.is_set():
            if client is None:
                try:
                    client = socket.create_connection((FOLLOW_HOST, port), timeout=CONNECT_TIMEOUT_S)
                    client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    self._ui_put(("status", f"{name.upper()} forwarded to controller {FOLLOW_HOST}:{port}"))
                except OSError:
                    self.stop_event.wait(RECONNECT_DELAY_S)
                    continue
            try:
                payload = channel.get(timeout=0.2)
                client.sendall(payload)
            except queue.Empty:
                continue
            except OSError:
                client.close()
                client = None
        if client is not None:
            client.close()

    def _yaw_loop(self) -> None:
        listener = self.yaw_listener
        if listener is None:
            return
        while not self.stop_event.is_set():
            try:
                client, _ = listener.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            with client:
                client.settimeout(0.5)
                buffer = bytearray()
                while not self.stop_event.is_set():
                    try:
                        chunk = client.recv(4096)
                    except socket.timeout:
                        continue
                    except OSError:
                        break
                    if not chunk:
                        break
                    buffer.extend(chunk)
                    if len(buffer) > MAX_LINE_BYTES and b"\n" not in buffer:
                        break
                    while b"\n" in buffer:
                        line, _, rest = buffer.partition(b"\n")
                        buffer[:] = rest
                        if len(line) > MAX_LINE_BYTES:
                            continue
                        try:
                            packet = json.loads(line.decode("utf-8"))
                            if not isinstance(packet, dict):
                                continue
                            if packet.get("type") != "imu_yaw":
                                continue
                            motor = packet.get("motor_heading_deg")
                            yaw = float(packet["yaw_deg"])
                            motor = None if motor is None else float(motor)
                            if not math.isfinite(yaw) or (motor is not None and not math.isfinite(motor)):
                                continue
                            self._ui_put(("telemetry", (yaw, motor, packet.get("motor_heading_source", "encoder"))))
                        except (UnicodeDecodeError, json.JSONDecodeError, KeyError, TypeError, ValueError, OverflowError):
                            continue

    def _ui_put(self, item: tuple[str, object]) -> None:
        try:
            self.ui_queue.put_nowait(item)
        except queue.Full:
            try:
                self.ui_queue.get_nowait()
            except queue.Empty:
                pass
            try:
                self.ui_queue.put_nowait(item)
            except queue.Full:
                pass

    def _poll_updates(self) -> None:
        changed = False
        while True:
            try:
                kind, value = self.ui_queue.get_nowait()
            except queue.Empty:
                break
            if kind == "status":
                self.status_var.set(str(value))
            elif kind == "faro":
                x, y, z, azimuth, zenith, distance = value
                self.position_var.set(f"X {x/1000:+.3f} m  Y {y/1000:+.3f} m  Z {z/1000:+.3f} m\nD {distance:.3f} m  Az {azimuth:+.3f}°  Ze {zenith:.3f}°")
                changed = True
            elif kind == "imu":
                self.imu_yaw_deg = float(value)
                if self.motor_heading_received_at is None or time.monotonic() - self.motor_heading_received_at >= 0.5:
                    self.direction_var.set(
                        f"Xsens yaw {self.imu_yaw_deg:+.2f}°  |  馬達方向 {self.imu_yaw_deg:+.2f}°（初始同向假設）"
                    )
                changed = True
            elif kind == "telemetry":
                yaw, motor, source = value
                self.imu_yaw_deg = yaw
                self.motor_heading_deg = motor
                self.motor_heading_source = source
                self.motor_heading_received_at = time.monotonic()
                if motor is None:
                    self.direction_var.set(f"Xsens yaw {yaw:+.2f}°  |  馬達方向 {yaw:+.2f}°（初始同向假設）")
                else:
                    qualifier = "回授" if source == "encoder" else "估算"
                    self.direction_var.set(f"Xsens yaw {yaw:+.2f}°  |  馬達方向 {motor:+.2f}°（{qualifier}）")
                changed = True
        if changed:
            self.redraw()
        self.root.after(100, self._poll_updates)

    def redraw(self) -> None:
        canvas = getattr(self, "canvas", None)
        if canvas is None:
            return
        canvas.delete("all")
        width, height = max(canvas.winfo_width(), 1), max(canvas.winfo_height(), 1)
        cx, cy = width / 2, height / 2
        pixels_per_mm = 100.0 / self.view_scale
        self.view_range_var.set(f"X ±{width*self.view_scale/200:.3g} mm | Y ±{height*self.view_scale/200:.3g} mm")
        step = self._grid_step(self.view_scale)
        grid_px = step * pixels_per_mm
        if grid_px > 0:
            for i in range(-int(width/grid_px)-2, int(width/grid_px)+3):
                x = cx + i * grid_px
                canvas.create_line(x, 0, x, height, fill="#dce5e3")
            for i in range(-int(height/grid_px)-2, int(height/grid_px)+3):
                y = cy + i * grid_px
                canvas.create_line(0, y, width, y, fill="#dce5e3")
        canvas.create_line(0, cy, width, cy, fill="#657579", width=2)
        canvas.create_line(cx, 0, cx, height, fill="#657579", width=2)
        canvas.create_text(12, 12, anchor="nw", text="FARO XY（Tracker 為原點）", fill="#243438", font=("Segoe UI", 11, "bold"))
        canvas.create_oval(cx-10, cy-10, cx+10, cy+10, fill="#0f766e", outline="white", width=2)
        canvas.create_text(cx+14, cy+12, anchor="nw", text="Tracker (0, 0)", fill="#075e59")
        with self.latest_lock:
            position = self.xyz_mm
        if position is None:
            canvas.create_text(cx, cy-32, text="等待有效 FARO 資料", fill="#53636a")
            return
        x_mm, y_mm, _z = position
        px, py = cx + x_mm*pixels_per_mm, cy - y_mm*pixels_per_mm
        canvas.create_line(cx, cy, px, py, fill="#497680", width=2)
        canvas.create_oval(px-11, py-11, px+11, py+11, fill="#d97706", outline="white", width=2)
        if self.imu_yaw_deg is not None:
            self._draw_arrow(canvas, px, py, self.imu_yaw_deg, 46, "#1d4ed8")
        telemetry_fresh = (
            self.motor_heading_deg is not None
            and self.motor_heading_received_at is not None
            and time.monotonic() - self.motor_heading_received_at < 0.5
        )
        motor_heading = self.motor_heading_deg if telemetry_fresh else self.imu_yaw_deg
        if motor_heading is not None:
            self._draw_arrow(
                canvas,
                px,
                py,
                motor_heading,
                62,
                "#15803d",
                dashed=not telemetry_fresh,
            )
        canvas.create_text(
            px + 15,
            py - 15,
            anchor="sw",
            text="Nest / SMR球 / IMU / 馬達（共點）",
            fill="#7c3f08",
            font=("Segoe UI", 10, "bold"),
        )

    @staticmethod
    def _draw_arrow(
        canvas: tk.Canvas,
        x: float,
        y: float,
        angle_deg: float,
        length: float,
        color: str,
        dashed: bool = False,
    ) -> None:
        radians = math.radians(angle_deg)
        canvas.create_line(
            x,
            y,
            x + length * math.cos(radians),
            y - length * math.sin(radians),
            fill=color,
            width=3,
            arrow=tk.LAST,
            dash=(5, 3) if dashed else (),
        )

    @staticmethod
    def _grid_step(scale: float) -> float:
        target = scale * 0.8
        decade = 10.0 ** math.floor(math.log10(target))
        return min((decade * value for value in (1, 2, 5, 10)), key=lambda item: abs(item-target))

    def zoom_view(self, factor: float) -> None:
        self.view_scale = min(MAX_VIEW_SCALE, max(MIN_VIEW_SCALE, self.view_scale * factor))
        self.scale_var.set(f"{self.view_scale:.6g}")
        self.redraw()

    def fit_view(self) -> None:
        with self.latest_lock:
            position = self.xyz_mm
        if position is None:
            return
        width, height = max(self.canvas.winfo_width(), 1), max(self.canvas.winfo_height(), 1)
        self.view_scale = max(MIN_VIEW_SCALE, max(abs(position[0])/(width/2-50), abs(position[1])/(height/2-50))*100)
        self.scale_var.set(f"{self.view_scale:.6g}")
        self.redraw()

    def apply_view_scale(self) -> None:
        try:
            value = float(self.scale_var.get())
            if not math.isfinite(value) or value <= 0:
                raise ValueError
            self.view_scale = min(MAX_VIEW_SCALE, max(MIN_VIEW_SCALE, value))
        except ValueError:
            self.scale_var.set(f"{self.view_scale:g}")
        self.redraw()

    def _zoom_wheel(self, event: tk.Event) -> str:
        delta, number = getattr(event, "delta", 0), getattr(event, "num", None)
        if delta > 0 or number == 4:
            self.zoom_view(1/ZOOM_FACTOR)
        elif delta < 0 or number == 5:
            self.zoom_view(ZOOM_FACTOR)
        return "break"

    def close(self) -> None:
        self.stop_event.set()
        self.remote_tunnel.stop()
        for listener in (*self.listeners, self.yaw_listener):
            if listener is not None:
                try:
                    listener.close()
                except OSError:
                    pass
        self.root.destroy()


def main() -> None:
    password = os.environ.get("IMU_SSH_PASSWORD") or getpass.getpass(
        f"SSH password for {REMOTE_USER}@{REMOTE_HOST}: "
    )
    root = tk.Tk()
    TrackerSimulator(root, password)
    root.mainloop()


if __name__ == "__main__":
    main()
