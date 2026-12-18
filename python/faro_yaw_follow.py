"""結合 FARO Tracker 位置與 Xsens 姿態，控制單顆馬達持續朝向固定原點。

資料流程：本機 tracker_simulator.py 接收遠端資料後，以 TCP 將 FARO 送到 5010、IMU 送到 5012。
本程式再透過 Wi-Fi TCP 傳送 p / t / s 指令給 faro_yaw_follow 韌體，
由 ESP32 使用 CAN 控制 MF5015V2；連線位置及運動參數集中在下方常數。

Xsens 固定在馬達底座。--arm 啟動先確認停穩，有穩定 SDK 量測就建立基準；
沒有量測時才單向小步搜尋，360 度預算內保留 5 度停止餘量。
候選量測出現後先停止，再以三個不同量測 ID 與穩定編碼器確認後開始跟隨。
這是有效量測的取得基準，不代表已測得 SMR 正面或完成光學置中。
之後累積「Tracker 方位角變化 - 底座 yaw 變化」作為馬達追蹤目標。
跟隨階段以背景執行緒收發，主迴圈不等待位置回覆、CAN ACK 或上一筆到位。
以 t 傳送有速度限制的絕對目標；未送出的舊目標由最新目標覆蓋。
偶發單筆 RESULT FAILED（無 ACK 等）只回報不重送，由下一筆新目標取代；連續 5 筆 FAILED、任何 REJECTED，
或 ESP 2 秒無回應，即送 s 停止並結束跟隨，不重送運動。
RESULT/LAT 與位置回讀獨立顯示；命令送出不代表 CAN 成功或轉動已完成。
啟動讀取收到完整失敗回覆時會重試；交易未結束而逾時仍會退出。
跟隨階段的模擬器斷線會等待重新連線；啟動候選量測確認時失效則停止搜尋流程。
TCP 5011 回傳 IMU yaw 與馬達世界方向，供模擬器繪圖；--arm 使用編碼器，
未加 --arm 的 dry-run 使用估算位置，並以 estimate 標記，不能視為實測。

Tracker 輸入是本專案定義的逐行 JSON（NDJSON），不是 FARO SDK 原始封包；
欄位為 distance_mm、azimuth_deg、zenith_deg、timestamp_ns、valid。
啟動量測取得流程另需由 tracker_simulator.py 保留的 SDK measurement_id。
實際 Tracker 需由轉接程式提供相同欄位，並確認座標軸、方向與單位一致。

從專案根目錄啟動：python python/faro_yaw_follow.py --arm
"""

from __future__ import annotations

import argparse
import base64
import getpass
import json
import math
import os
import queue
import selectors
import socket
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from collections import deque
from collections.abc import Callable

try:
    from .faro_startup_search import StartupSearch
    from .streaming_motor import StreamingMotorClient
except ImportError:
    from faro_startup_search import StartupSearch
    from streaming_motor import StreamingMotorClient

try:
    import serial  # Kept for the separate pitch controller's existing COM path.
except ImportError:
    serial = None

try:
    import paramiko
except ImportError:
    paramiko = None  # The active Wi-Fi pipeline does not use SSH.


# 本機 tracker_simulator.py 連線的資料入口。
FARO_MODE = "azimuth"
IMU_BIND_HOST = "0.0.0.0"
IMU_BIND_PORT = 5012
SENSOR_IP = "10.127.162.57"
SENSOR_PORT = 5008
REMOTE_USER = "pmc64"
REMOTE_ROOT = r"C:\Users\PMC64\Desktop\xsens_mti630r"
REMOTE_PYTHON = r"C:\Users\PMC64\AppData\Local\Programs\Python\Python39\python.exe"
ESP32_HOST = os.environ.get("SMR_ESP32_HOST", "10.127.162.235")
ESP32_TCP_PORT = 5007
ESP32_PORT = "COM7"  # Legacy setting imported by faro_pitch_follow.py.
SERIAL_BAUD = 115200
FARO_BIND_HOST = "0.0.0.0"
FARO_BIND_PORT = 5010
YAW_TELEMETRY_HOST = "127.0.0.1"
YAW_TELEMETRY_PORT = 5011

# Motor command settings; keep runtime-specific values here, not in CLI args.
SPEED_DPS = 180
MAX_MISSES = 5
IMU_YAW_NOISE_DEG = 0.1
ANGLE_DEADBAND_DEG = 0.5
POSITION_CORRECTION_PERIOD_S = 0.01
STARTUP_POSITION_RETRY_S = 1.0
MOTOR_STALL_TIMEOUT_S = 1.0
ENCODER_PROGRESS_THRESHOLD_DEG = 0.1
MAX_POSITION_TRACKING_ERROR_DEG = 45.0
MAX_WRONG_WAY_SAMPLES = 3
REVERSAL_GRACE_S = 0.15
REVERSAL_GRACE_DISTANCE_DEG = 2.0
# 前饋預測（只在 Python 幾何層）：送出 目標 + 限幅(目標角速度 × 提前時間)。
# 每一路的角速度只用該路自己的 source_time_ns，不混用兩路時鐘。注意：tracker_simulator
# 與 harness 會把它設成本機收到時間（time.time_ns，Windows 解析度約 15.6 ms），所以網路
# 抖動會進入角速度。0.0 = 關閉（與 12/18 前行為相同）。
# 12/18 正式方案（搭配韌體 fw_opt2b，ESP 每 10 ms 內插）：0.07 s，四輪實機 RMS 0.56～0.87°。
FEEDFORWARD_LEAD_S = 0.07
FEEDFORWARD_MAX_LEAD_DEG = 4.0      # < 5° 預算：預測錯誤本身不會超出
# 需 >= FEEDFORWARD_LEAD_S：視窗填滿時，步階的過衝小於步階本身；
# 啟動或空檔後視窗未滿（MIN_SPAN～WINDOW）時，過衝只受 FEEDFORWARD_MAX_LEAD_DEG 限制。
FEEDFORWARD_RATE_WINDOW_S = 0.10
FEEDFORWARD_MIN_SPAN_S = 0.04
# 方案 1（12/18）：每筆 A4 的速度上限跟著目標角速度走，讓馬達連續移動，減少每 50 ms 的衝停。
# False = 每筆固定用 SPEED_DPS（原本行為）。上限仍是 SPEED_DPS。
SPEED_MATCH_ENABLED = False
SPEED_MATCH_GAIN = 1.5
SPEED_MATCH_MARGIN_DPS = 20.0
SPEED_MATCH_MIN_DPS = 20
FEEDFORWARD_MAX_GAP_S = 0.15        # < MAX_SAMPLE_AGE_MS；更長的空檔重新開始視窗

# Startup acquisition uses valid SDK measurements, not optical centering.
STARTUP_SEARCH_ENABLED = True
STARTUP_SEARCH_SPEED_DPS = 30
STARTUP_SEARCH_STEP_DEG = 5.0
STARTUP_SEARCH_SWEEP_DEG = 360.0
STARTUP_SEARCH_STOP_MARGIN_DEG = 5.0
STARTUP_SEARCH_FEEDBACK_S = 0.1

# Sample timing limits; armed operation cannot exceed these bounds.
MAX_SAMPLE_AGE_MS = 250.0
MAX_ARRIVAL_SKEW_MS = 20.0
ARMED_MAX_SAMPLE_AGE_MS = 250.0
ARMED_MAX_ARRIVAL_SKEW_MS = 20.0


class WifiMotorPort:
    """Line-oriented Wi-Fi transport with the same write/readline contract as Serial."""

    def __init__(self, host: str, port: int) -> None:
        if not host:
            raise ValueError("Set SMR_ESP32_HOST to the IP printed by the ESP32")
        self._socket = socket.create_connection((host, port), timeout=3.0)
        try:
            self._socket.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self._socket.settimeout(0.02)
        except BaseException:
            self._socket.close()
            raise
        self._buffer = bytearray()
        self.is_open = True

    def detach_socket(self) -> tuple[socket.socket, bytes]:
        if not self.is_open:
            raise RuntimeError("Motor socket has already been transferred or closed")
        self.is_open = False
        buffered = bytes(self._buffer)
        self._buffer.clear()
        return self._socket, buffered

    def readline(self) -> bytes:
        newline = self._buffer.find(b"\n")
        if newline >= 0:
            line = bytes(self._buffer[:newline + 1])
            del self._buffer[:newline + 1]
            return line
        try:
            chunk = self._socket.recv(4096)
        except socket.timeout:
            return b""
        if not chunk:
            raise ConnectionError("ESP32 Wi-Fi connection closed")
        self._buffer.extend(chunk)
        if b"\n" not in self._buffer and len(self._buffer) > 4096:
            raise ValueError("ESP32 sent an oversized response line")
        newline = self._buffer.find(b"\n")
        if newline < 0:
            return b""
        line = bytes(self._buffer[:newline + 1])
        del self._buffer[:newline + 1]
        return line

    def write(self, data: bytes) -> int:
        self._socket.settimeout(1.0)
        try:
            self._socket.sendall(data)
        finally:
            self._socket.settimeout(0.02)
        return len(data)

    def flush(self) -> None:
        pass

    def close(self) -> None:
        if self.is_open:
            self.is_open = False
            self._socket.close()


class YawTelemetryPublisher:
    """Send the newest paired Xsens yaw and motor heading to the simulator."""

    def __init__(self, host: str, port: int) -> None:
        self.host = host
        self.port = port
        self._latest: queue.Queue[dict[str, float | int | str]] = queue.Queue(maxsize=1)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="yaw-ui-telemetry", daemon=True)

    def start(self) -> None:
        self._thread.start()

    def update(
        self,
        yaw_deg: float,
        timestamp_ns: int,
        motor_heading_deg: float | None = None,
        motor_heading_source: str = "encoder",
    ) -> None:
        sample: dict[str, float | int | str] = {
            "yaw_deg": yaw_deg,
            "timestamp_ns": timestamp_ns,
            "local_monotonic_s": time.monotonic(),
        }
        if motor_heading_deg is not None:
            sample["motor_heading_deg"] = motor_heading_deg
            sample["motor_heading_source"] = motor_heading_source
        try:
            self._latest.put_nowait(sample)
        except queue.Full:
            try:
                self._latest.get_nowait()
            except queue.Empty:
                pass
            try:
                self._latest.put_nowait(sample)
            except queue.Full:
                pass

    def close(self) -> None:
        self._stop.set()
        self._thread.join(timeout=1.5)

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                with socket.create_connection((self.host, self.port), timeout=0.5) as channel:
                    channel.settimeout(0.5)
                    while not self._stop.is_set():
                        try:
                            sample = self._latest.get(timeout=0.25)
                        except queue.Empty:
                            continue
                        payload = json.dumps(
                            {"type": "imu_yaw", **sample}, separators=(",", ":")
                        ).encode("utf-8") + b"\n"
                        channel.sendall(payload)
            except OSError:
                self._stop.wait(0.25)


def wrap_degrees(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0


def filter_yaw_step(
    previous_raw_yaw: float, accepted_yaw: float, current_raw_yaw: float
) -> tuple[float, float]:
    """Discard each sub-threshold IMU step without carrying it forward."""
    step = wrap_degrees(current_raw_yaw - previous_raw_yaw)
    if abs(step) + 1e-9 >= IMU_YAW_NOISE_DEG:
        accepted_yaw = wrap_degrees(accepted_yaw + step)
    return current_raw_yaw, accepted_yaw


def accumulate_heading_target(
    target_position_deg: float,
    previous_heading_deg: float,
    current_heading_deg: float,
) -> tuple[float, float]:
    """Unwrap heading changes into a continuous multi-turn motor target."""
    delta = wrap_degrees(current_heading_deg - previous_heading_deg)
    return target_position_deg + delta, current_heading_deg


class SourceRateEstimator:
    """單一感測器串流的角速度（deg/s），只用該串流自己的 source_time_ns。

    相同時間戳的樣本忽略；時間倒退或空檔超過 max_gap_s 就清空視窗，
    所以角速度不會跨過斷線、重連或啟動。
    """

    def __init__(self, window_s: float, min_span_s: float, max_gap_s: float) -> None:
        self.window_ns = int(window_s * 1e9)
        self.min_span_ns = int(min_span_s * 1e9)
        self.max_gap_ns = int(max_gap_s * 1e9)
        self._samples: deque[tuple[int, float]] = deque()
        self._last_raw_deg: float | None = None

    def reset(self) -> None:
        self._samples.clear()
        self._last_raw_deg = None

    def update(self, source_ns: int, angle_deg: float) -> None:
        if self._samples:
            last_ns = self._samples[-1][0]
            if source_ns == last_ns:
                return
            if source_ns < last_ns or source_ns - last_ns > self.max_gap_ns:
                self.reset()
        if self._last_raw_deg is None:
            unwrapped = angle_deg
        else:
            unwrapped = self._samples[-1][1] + wrap_degrees(angle_deg - self._last_raw_deg)
        self._last_raw_deg = angle_deg
        self._samples.append((source_ns, unwrapped))
        # 保留一筆在視窗邊界上或之外，10 Hz 的串流也能涵蓋整個視窗。
        while len(self._samples) > 2 and source_ns - self._samples[1][0] >= self.window_ns:
            self._samples.popleft()

    def rate_dps(self) -> float:
        if len(self._samples) < 2:
            return 0.0
        (first_ns, first_deg), (last_ns, last_deg) = self._samples[0], self._samples[-1]
        span_ns = last_ns - first_ns
        if span_ns < self.min_span_ns:
            return 0.0
        return (last_deg - first_deg) * 1e9 / span_ns


def matched_speed_dps(target_rate_dps: float, max_speed_dps: int) -> int:
    """方案 1：A4 速度上限 = 增益 × |目標角速度| + 餘量，限制在 [最小值, max_speed_dps]。"""
    if not SPEED_MATCH_ENABLED:
        return max_speed_dps
    rate = abs(target_rate_dps) if math.isfinite(target_rate_dps) else 0.0
    speed = int(math.ceil(SPEED_MATCH_GAIN * rate + SPEED_MATCH_MARGIN_DPS))
    return max(min(SPEED_MATCH_MIN_DPS, max_speed_dps), min(max_speed_dps, speed))


def feedforward_lead_deg(target_rate_dps: float, lead_s: float, max_lead_deg: float) -> float:
    """加到絕對目標上的提前角度（有限幅）；關閉或角速度無效時為 0。"""
    if lead_s <= 0.0 or not math.isfinite(target_rate_dps):
        return 0.0
    return max(-max_lead_deg, min(max_lead_deg, target_rate_dps * lead_s))


def bounded_position_correction(
    target_position_deg: float, actual_position_deg: float, max_step_deg: float
) -> float:
    error = target_position_deg - actual_position_deg
    # Match the firmware's signed 0.01-degree increment, including rounding.
    limit_cdeg = math.floor(max_step_deg * 100.0)
    magnitude_cdeg = min(limit_cdeg, math.floor(abs(error) * 100.0 + 0.5))
    return math.copysign(magnitude_cdeg / 100.0, error)


def encoder_moved_opposite_command(
    previous_position_deg: float,
    actual_position_deg: float,
    command_target_deg: float,
    tolerance_deg: float,
) -> bool:
    # Use the error BEFORE the movement: crossing the target is not reversal.
    expected_delta = command_target_deg - previous_position_deg
    actual_delta = actual_position_deg - previous_position_deg
    return (
        abs(expected_delta) > tolerance_deg
        and abs(actual_delta) >= ENCODER_PROGRESS_THRESHOLD_DEG
        and expected_delta * actual_delta < 0.0
    )


def motor_world_heading_from_position(
    startup_azimuth_deg: float,
    startup_yaw_deg: float,
    current_yaw_deg: float,
    startup_motor_position_deg: float,
    actual_motor_position_deg: float,
) -> float:
    """Estimate the motor's world heading from startup alignment and encoder feedback."""
    startup_tracker_heading = wrap_degrees(startup_azimuth_deg + 180.0)
    base_yaw_change = wrap_degrees(current_yaw_deg - startup_yaw_deg)
    motor_joint_change = actual_motor_position_deg - startup_motor_position_deg
    return wrap_degrees(startup_tracker_heading + base_yaw_change + motor_joint_change)


def received_samples_are_pairable(
    now: float,
    imu_received_at: float,
    faro_received_at: float,
    max_age_ms: float,
    max_arrival_skew_ms: float,
) -> bool:
    """Check local receipt freshness; cross-host source-clock offset is not a gate."""
    max_age_s = max_age_ms / 1000.0
    max_arrival_skew_s = max_arrival_skew_ms / 1000.0
    return (
        now - imu_received_at <= max_age_s
        and now - faro_received_at <= max_age_s
        and abs(imu_received_at - faro_received_at) <= max_arrival_skew_s
    )


def faro_source_is_fresh(source_time_ns: int, now_ns: int, max_age_ms: float) -> bool:
    age_ms = (now_ns - source_time_ns) / 1_000_000.0
    return -20.0 <= age_ms <= max_age_ms


def desired_motor_angle_from_azimuth(
    faro_azimuth_deg: float,
    xsens_yaw_deg: float,
) -> float:
    """計算朝向原點的關節角度：Tracker 方位角 + 180 度 - 底座 yaw。

    輸入與回傳單位都是度；假設兩者座標軸一致、正角為從 +X 逆時針，
    且 Xsens 固定在馬達底座。實際控制使用此角度相對啟動基準的變化量。
    """
    bearing_to_origin = wrap_degrees(faro_azimuth_deg + 180.0)
    yaw_in_faro_frame = wrap_degrees(xsens_yaw_deg)
    return wrap_degrees(bearing_to_origin - yaw_in_faro_frame)


def parse_imu_line(line: bytes) -> dict[str, float] | None:
    try:
        packet = json.loads(line.decode("utf-8"))
        if packet.get("stream_version") != 1:
            return None
        yaw = float(packet["yaw"])
        source_time_ns = int(packet["host_read_ns"])
        transmit_time_ns = int(packet.get("imu_tx_ns", source_time_ns))
        quaternion = tuple(float(packet[key]) for key in ("q_w", "q_x", "q_y", "q_z"))
        norm = math.sqrt(sum(value * value for value in quaternion))
        if (source_time_ns <= 0 or transmit_time_ns < source_time_ns
                or transmit_time_ns - source_time_ns > MAX_SAMPLE_AGE_MS * 1_000_000
                or not math.isfinite(yaw) or not 0.9 <= norm <= 1.1):
            return None
        return {"yaw_deg": yaw, "source_time_ns": source_time_ns}
    except (UnicodeDecodeError, json.JSONDecodeError, KeyError, TypeError, ValueError, OverflowError):
        return None


def parse_faro_line(line: bytes, mode: str = FARO_MODE) -> dict[str, float | int | None] | None:
    """解析距離／方位角／天頂角 JSON；無效資料回傳 None。距離單位為毫米。"""
    try:
        if mode != "azimuth":
            return None
        packet = json.loads(line.decode("utf-8"))
        if not isinstance(packet, dict):
            return None
        if packet.get("valid", True) is not True:
            return None
        source_time_ns = int(packet["timestamp_ns"])
        if source_time_ns <= 0:
            return None
        azimuth_deg = float(packet["azimuth_deg"])
        distance_mm = float(packet["distance_mm"])
        zenith_deg = float(packet["zenith_deg"])
        values = (azimuth_deg, distance_mm, zenith_deg)
        if (not all(math.isfinite(value) for value in values)
                or distance_mm <= 0
                or not 0.0 <= zenith_deg <= 180.0):
            return None
        result = {
            "azimuth_deg": azimuth_deg,
            "distance_mm": distance_mm,
            "zenith_deg": zenith_deg,
            "source_time_ns": source_time_ns,
        }
        source_id = packet.get("measurement_id")
        if type(source_id) is int and source_id > 0:
            result["measurement_id"] = source_id
        return result
    except (UnicodeDecodeError, json.JSONDecodeError, KeyError, TypeError, ValueError, OverflowError):
        return None


def drain_latest_sample(
    channel: socket.socket,
    buffer: bytearray,
    stream: str,
    faro_mode: str,
    on_imu_sample: Callable[[dict], None] | None = None,
) -> tuple[dict[str, float | int | None] | None, float | None]:
    """Drain queued TCP data and retain only the newest valid complete sample."""
    latest = None
    received_at = None
    while True:
        try:
            data = channel.recv(65536)
        except BlockingIOError:
            break
        if not data:
            raise ConnectionError(f"{stream} stream disconnected.")
        chunk_received_at = time.monotonic()
        buffer.extend(data)
        if len(buffer) > 1_000_000:
            raise ValueError(f"{stream} line buffer exceeded 1 MB.")
        while b"\n" in buffer:
            raw, _, remainder = buffer.partition(b"\n")
            buffer[:] = remainder
            if stream == "imu":
                sample = parse_imu_line(raw)
            else:
                sample = parse_faro_line(raw, faro_mode)
            if stream == "imu" and on_imu_sample is not None:
                on_imu_sample(sample)
            latest = sample
            received_at = chunk_received_at
    return latest, received_at


def remote_powershell(client: paramiko.SSHClient, script: str) -> tuple[str, str, int]:
    encoded = base64.b64encode(script.encode("utf-16le")).decode("ascii")
    _, stdout, stderr = client.exec_command(
        f"powershell -NoProfile -EncodedCommand {encoded}", timeout=20
    )
    output = stdout.read().decode("utf-8", errors="replace")
    error = stderr.read().decode("utf-8", errors="replace")
    status = stdout.channel.recv_exit_status()
    return output, error, status


def start_remote_reader(args: argparse.Namespace) -> tuple[paramiko.SSHClient, int, str]:
    """透過 SSH 部署並啟動 Xsens reader，回傳 SSH 連線、程序 PID 及檔名。"""
    password = os.environ.get("IMU_SSH_PASSWORD") or getpass.getpass(
        f"SSH password for {args.remote_user}@{args.sensor_ip}: "
    )
    client = paramiko.SSHClient()
    client.load_system_host_keys()
    client.set_missing_host_key_policy(paramiko.RejectPolicy())
    try:
        client.connect(args.sensor_ip, username=args.remote_user, password=password, timeout=10)
    except BaseException:
        client.close()
        raise

    remote_root = args.remote_root.replace("'", "''")
    remote_python = args.remote_python.replace("'", "''")
    reader_name = f"mti630r_faro_reader_{os.getpid()}_{time.time_ns()}.py"
    reader_source = Path(__file__).resolve().parent / "xsens" / "mti630r_reader.py"
    reader_path = f"{args.remote_root}\\{reader_name}"
    reader_pid: int | None = None

    try:
        if not reader_source.is_file():
            raise RuntimeError(f"Xsens reader source not found: {reader_source}")

        preflight = f"""
$root = '{remote_root}'
$python = '{remote_python}'
if (-not (Test-Path -LiteralPath $root)) {{ Write-Output 'ROOT=NOT_FOUND'; exit 2 }}
if (-not (Test-Path -LiteralPath $python)) {{ Write-Output 'PYTHON=NOT_FOUND'; exit 3 }}
$allProcesses = @(Get-CimInstance Win32_Process)
$readers = @($allProcesses | Where-Object {{
    $_.Name -eq 'python.exe' -and $_.CommandLine -match 'mti630r_.*reader\\.py'
}})
$targetListeners = @(Get-NetTCPConnection -LocalPort {args.sensor_port} -State Listen -ErrorAction SilentlyContinue)
$readerIds = @($readers | ForEach-Object {{ [int]$_.ProcessId }})
$foreignListeners = @($targetListeners | Where-Object {{ $readerIds -notcontains [int]$_.OwningProcess }})
if ($foreignListeners.Count -gt 0) {{
    $ownerIds = ($foreignListeners | ForEach-Object {{ $_.OwningProcess }} | Sort-Object -Unique) -join ','
    Write-Output ('TARGET_PORT=IN_USE_BY_OTHER_PROCESS; PID=' + $ownerIds)
    exit 6
}}
foreach ($reader in $readers) {{
    Stop-Process -Id $reader.ProcessId -ErrorAction SilentlyContinue
}}
if ($readers.Count -gt 0) {{ Start-Sleep -Milliseconds 500 }}
$remainingReaders = @(Get-CimInstance Win32_Process | Where-Object {{
    $_.Name -eq 'python.exe' -and $_.CommandLine -match 'mti630r_.*reader\\.py'
}})
$remainingListeners = @(Get-NetTCPConnection -LocalPort {args.sensor_port} -State Listen -ErrorAction SilentlyContinue)
if ($remainingReaders.Count -gt 0) {{ Write-Output 'READER_CLEANUP_FAILED=1'; exit 7 }}
if ($remainingListeners.Count -gt 0) {{
    $ownerIds = ($remainingListeners | ForEach-Object {{ $_.OwningProcess }} | Sort-Object -Unique) -join ','
    Write-Output ('TARGET_PORT=STILL_IN_USE; PID=' + $ownerIds)
    exit 8
}}
if ($readers.Count -gt 0) {{ Write-Output ('CLEANED_OLD_READERS=' + $readers.Count) }}
Write-Output 'READY=1'
"""
        output, error, status = remote_powershell(client, preflight)
        if status != 0 or "READY=1" not in output:
            if "TARGET_PORT=IN_USE_BY_OTHER_PROCESS" in output:
                raise RuntimeError(
                    f"Remote TCP {args.sensor_port} is owned by a non-Xsens process "
                    f"(PID shown below); it was not stopped. {output.strip()}"
                )
            if "TARGET_PORT=STILL_IN_USE" in output:
                raise RuntimeError(f"Remote TCP {args.sensor_port} remains occupied after reader cleanup: {output.strip()}")
            if "READER_CLEANUP_FAILED=1" in output:
                raise RuntimeError("A previous Xsens reader could not be stopped; check its remote process permissions.")
            raise RuntimeError(f"Remote reader preflight failed: {output.strip()} {error.strip()}")
        cleaned_line = next((line for line in output.splitlines() if line.startswith("CLEANED_OLD_READERS=")), None)
        if cleaned_line:
            print(f"Cleaned up {cleaned_line.split('=', 1)[1]} stale remote Xsens reader process(es).")

        with client.open_sftp() as sftp:
            sftp.put(str(reader_source), reader_path.replace("\\", "/"))

        log_prefix = reader_name.removesuffix(".py")
        launch = f"""
$root = '{remote_root}'
$python = '{remote_python}'
$reader = Join-Path $root '{reader_name}'
$stdout = Join-Path $root '{log_prefix}.log'
$stderr = Join-Path $root '{log_prefix}_error.log'
$commandLine = 'cmd.exe /c ""' + $python + '" -u "' + $reader + '" --rate 100 --tcp-host 127.0.0.1 --tcp-port {args.sensor_port} --tcp-client-timeout 30 --print-rate 1 --stream-rate 100 --exit-on-disconnect > "' + $stdout + '" 2> "' + $stderr + '""'
$result = Invoke-CimMethod -ClassName Win32_Process -MethodName Create -Arguments @{{CommandLine=$commandLine; CurrentDirectory=$root}}
Write-Output ('CREATE_RETURN=' + $result.ReturnValue)
Write-Output ('LAUNCH_PID=' + $result.ProcessId)
"""
        output, error, status = remote_powershell(client, launch)
        if status != 0 or "CREATE_RETURN=0" not in output:
            raise RuntimeError(f"Could not start remote Xsens reader: {output.strip()} {error.strip()}")

        for _ in range(60):
            time.sleep(0.5)
            check, _, _ = remote_powershell(
                client,
                f"""
$listener = Get-NetTCPConnection -LocalPort {args.sensor_port} -State Listen -ErrorAction SilentlyContinue | Select-Object -First 1
$reader = Get-CimInstance Win32_Process | Where-Object {{
    $_.Name -eq 'python.exe' -and $_.CommandLine -like '*{reader_name}*'
}} | Select-Object -First 1
if ($reader) {{ Write-Output ('READER_PID=' + $reader.ProcessId) }}
if ($listener) {{ Write-Output ('LISTENER_PID=' + $listener.OwningProcess) }}
""",
            )
            pid_line = next((line for line in check.splitlines() if line.startswith("READER_PID=")), None)
            if pid_line is not None:
                reader_pid = int(pid_line.split("=", 1)[1])
            listener_line = next((line for line in check.splitlines() if line.startswith("LISTENER_PID=")), None)
            if listener_line is not None:
                listener_pid = int(listener_line.split("=", 1)[1])
                if reader_pid is not None and listener_pid != reader_pid:
                    raise RuntimeError(
                        f"Remote TCP {args.sensor_port} listener belongs to PID {listener_pid}, "
                        f"not this Xsens reader (PID {reader_pid}); refusing the stream."
                    )
            if listener_line is not None and reader_pid is not None:
                print(f"Started remote Xsens reader on {args.sensor_ip}:{args.sensor_port} (PID {reader_pid}).")
                print("SSH TCP forwarding is active; source clocks need not match. Local sample freshness and arrival skew are still checked.")
                return client, reader_pid, reader_name

        logs, _, _ = remote_powershell(
            client,
            f"""
$root = '{remote_root}'
$out = Join-Path $root '{log_prefix}.log'
$err = Join-Path $root '{log_prefix}_error.log'
if (Test-Path -LiteralPath $out) {{ Get-Content -LiteralPath $out -Tail 20 }}
if (Test-Path -LiteralPath $err) {{ Get-Content -LiteralPath $err -Tail 20 }}
""",
        )
        raise RuntimeError(f"Remote reader did not listen on TCP {args.sensor_port}. Startup log:\n{logs.strip()}")
    except BaseException:
        try:
            stop_remote_reader(client, reader_pid, reader_name, args.remote_root)
        finally:
            client.close()
        raise


def stop_remote_reader(
    client: paramiko.SSHClient, reader_pid: int | None, reader_name: str, remote_root: str
) -> None:
    pid_filter = f"$_.ProcessId -eq {reader_pid} -and " if reader_pid is not None else ""
    remote_root = remote_root.replace("'", "''")
    script = f"""
$readers = @(Get-CimInstance Win32_Process | Where-Object {{
    $_.Name -eq 'python.exe' -and {pid_filter}$_.CommandLine -like '*{reader_name}*'
}})
if ($readers.Count -gt 0) {{
    $targetIds = @($readers | ForEach-Object {{ $_.ProcessId }})
    foreach ($reader in $readers) {{
        Stop-Process -Id $reader.ProcessId -ErrorAction SilentlyContinue
    }}
    Start-Sleep -Milliseconds 300
    $remaining = @(Get-CimInstance Win32_Process | Where-Object {{
        $_.Name -eq 'python.exe' -and $targetIds -contains $_.ProcessId -and $_.CommandLine -like '*{reader_name}*'
    }})
}} else {{ $remaining = @() }}
$readerPath = Join-Path '{remote_root}' '{reader_name}'
if (Test-Path -LiteralPath $readerPath) {{
    Remove-Item -LiteralPath $readerPath -ErrorAction SilentlyContinue
}}
if ($readers.Count -gt 0 -and $remaining.Count -eq 0) {{
    Write-Output 'STOPPED=1'
}} elseif ($remaining.Count -gt 0) {{
    Write-Output ('STOP_FAILED=1; REMAINING_PID=' + $remaining[0].ProcessId)
}} else {{ Write-Output 'STOPPED=0' }}
"""
    try:
        output, error, status = remote_powershell(client, script)
        if status == 0 and "STOPPED=1" in output:
            print(f"Stopped only this session's remote reader (PID {reader_pid}).")
        elif "STOPPED=0" in output:
            print("Remote reader process already exited; no other process was stopped.")
        elif "STOP_FAILED=1" in output:
            print(f"Remote reader cleanup failed; process is still running: {output.strip()}")
        elif error.strip():
            print(f"Could not stop this session's remote reader: {error.strip()}")
        elif status != 0:
            print(f"Remote reader cleanup returned exit status {status}: {output.strip()}")
    except (OSError, paramiko.SSHException) as error:
        print(f"Could not stop this session's remote reader (PID {reader_pid}): {error}")


def _forward_reader_stream(
    channel: paramiko.Channel,
    forward_socket: socket.socket,
    stop_event: threading.Event,
) -> None:
    try:
        channel.settimeout(0.5)
        forward_socket.settimeout(2.0)
        while not stop_event.is_set():
            try:
                data = channel.recv(65536)
            except socket.timeout:
                continue
            if not data:
                break
            forward_socket.sendall(data)
    except (OSError, paramiko.SSHException):
        pass
    finally:
        try:
            forward_socket.shutdown(socket.SHUT_WR)
        except OSError:
            pass
        forward_socket.close()
        channel.close()


@dataclass
class RemoteSensorSession:
    sensor_socket: socket.socket
    ssh_client: paramiko.SSHClient
    reader_pid: int
    reader_name: str
    remote_root: str
    channel: paramiko.Channel
    forward_socket: socket.socket
    stop_event: threading.Event
    forward_thread: threading.Thread

    def close(self) -> None:
        self.stop_event.set()
        self.sensor_socket.close()
        self.channel.close()
        self.forward_thread.join(timeout=2.5)
        if self.forward_thread.is_alive():
            self.forward_socket.close()
            self.forward_thread.join(timeout=0.5)
        try:
            stop_remote_reader(
                self.ssh_client, self.reader_pid, self.reader_name, self.remote_root
            )
        finally:
            self.ssh_client.close()


def open_remote_sensor_connection(args: argparse.Namespace) -> RemoteSensorSession:
    client, reader_pid, reader_name = start_remote_reader(args)
    channel = None
    sensor_socket = forward_socket = None
    stop_event = threading.Event()
    try:
        transport = client.get_transport()
        if transport is None or not transport.is_active():
            raise RuntimeError("SSH transport closed before opening the Xsens TCP channel.")
        channel = transport.open_channel(
            "direct-tcpip",
            dest_addr=("127.0.0.1", args.sensor_port),
            src_addr=("127.0.0.1", 0),
            timeout=10,
        )
        if channel is None:
            raise RuntimeError("SSH server refused TCP forwarding to the remote Xsens reader.")
        sensor_socket, forward_socket = socket.socketpair()
        sensor_socket.setblocking(False)
        forward_thread = threading.Thread(
            target=_forward_reader_stream,
            args=(channel, forward_socket, stop_event),
            name="faro-xsens-ssh-forward",
            daemon=True,
        )
        forward_thread.start()
        print(f"Xsens stream tunneled over SSH from {args.sensor_ip}:{args.sensor_port}.")
        return RemoteSensorSession(
            sensor_socket=sensor_socket,
            ssh_client=client,
            reader_pid=reader_pid,
            reader_name=reader_name,
            remote_root=args.remote_root,
            channel=channel,
            forward_socket=forward_socket,
            stop_event=stop_event,
            forward_thread=forward_thread,
        )
    except BaseException:
        stop_event.set()
        for resource in (sensor_socket, forward_socket, channel):
            if resource is not None:
                resource.close()
        try:
            stop_remote_reader(client, reader_pid, reader_name, args.remote_root)
        finally:
            client.close()
        raise


def open_tcp_listener(host: str, port: int) -> socket.socket:
    listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    listener.bind((host, port))
    listener.listen(1)
    listener.setblocking(False)
    return listener


def open_faro_listener(host: str) -> socket.socket:
    """建立 FARO JSON 入口（保留既有呼叫介面）。"""
    return open_tcp_listener(host, FARO_BIND_PORT)


def create_follow_selector(
    faro_listener: socket.socket, sensor: socket.socket
) -> selectors.BaseSelector:
    """Legacy selector for existing connected IMU socket clients (v2 compatibility)."""
    selector = selectors.DefaultSelector()
    try:
        selector.register(faro_listener, selectors.EVENT_READ, "faro_listener")
        selector.register(sensor, selectors.EVENT_READ, "imu")
    except BaseException:
        selector.close()
        raise
    return selector


def create_wifi_follow_selector(
    faro_listener: socket.socket, imu_listener: socket.socket
) -> selectors.BaseSelector:
    """Selector for the two auto-accepting Wi-Fi stream listeners."""
    selector = selectors.DefaultSelector()
    try:
        selector.register(faro_listener, selectors.EVENT_READ, "faro_listener")
        selector.register(imu_listener, selectors.EVENT_READ, "imu_listener")
    except BaseException:
        selector.close()
        raise
    return selector


def parse_motor_position_response(response: str) -> float | None:
    prefix = "POS_CDEG,"
    if not response.startswith(prefix):
        return None
    try:
        return int(response[len(prefix):]) / 100.0
    except ValueError:
        return None


def read_motor_position(port: WifiMotorPort, timeout_s: float = 2.5) -> float | None:
    """送出 p，將韌體回傳的 POS_CDEG 轉為多圈角度；完成的讀取失敗回傳 None。

    完整失敗回覆可重試；交易未結束則拋出超時，避免把延遲回覆當成新位置。
    """
    print("Reading actual multi-turn motor angle (command p / CAN 0x92).")
    port.write(b"p\n")
    port.flush()
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        raw = port.readline()
        if not raw:
            continue
        response = raw.decode("utf-8", errors="replace").rstrip()
        print(f"ESP32> {response}")
        position = parse_motor_position_response(response)
        if position is not None:
            return position
        # Intermediate CAN diagnostics precede this final failure line.
        # Consume the whole p response before permitting another transaction.
        if response == "Motor position read failed":
            return None
    raise TimeoutError("Motor position response did not finish; Wi-Fi transaction is unsynchronized.")


def is_position_command_failure(response: str) -> bool:
    return any(
        marker in response
        for marker in (
            "Position TX failed",
            "Position TX queue failed",
            "Increment TX failed",
            "Increment TX queue failed",
            "Increment command failed",
            "Target command failed",
            "Invalid command.",
        )
    )


class PositionCommandNotSent(RuntimeError):
    """Firmware explicitly cancelled before transmitting a motion frame."""


def send_position_step(
    port: WifiMotorPort | None,
    target_deg: float,
    speed_dps: int,
    sequence: int,
    imu_timestamp_ns: int,
) -> bool | None:
    """只送出 t 絕對目標；True 表示傳送已確認，False 表示失敗，None 表示結果不明。

    指令依序包含角度、速度、序號、IMU 時間及主機時間；不等待馬達轉到定位。
    dry-run（port 為 None）只列印指令並回傳 True，不代表收到硬體傳送確認。
    target_deg 是馬達多圈座標，不是相對轉角；不在此函式讀位置或累加角度。
    """
    if not math.isfinite(target_deg) or not 1 <= speed_dps <= 720:
        raise ValueError("Motor target must be finite; speed must be 1..720 dps")
    scaled = target_deg * 100.0
    if not math.isfinite(scaled):
        raise ValueError("Motor target is outside the signed 32-bit CAN range")
    target_cdeg = int(math.copysign(math.floor(abs(scaled) + 0.5), scaled))
    if not -(1 << 31) <= target_cdeg < (1 << 31):
        raise ValueError("Motor target is outside the signed 32-bit CAN range")
    command = f"t {target_cdeg / 100:.2f} {speed_dps} {sequence} {imu_timestamp_ns} {time.time_ns()}"
    if port is None:
        print(f"MOTOR> {command} (dry run)")
        return True
    port.write((command + "\n").encode("ascii"))
    port.flush()
    print(f"MOTOR> {command}")
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        raw = port.readline()
        if not raw:
            continue
        response = raw.decode("utf-8", errors="replace").rstrip()
        print(f"ESP32> {response}")
        if response == "Increment command failed: motor position unavailable; no move sent.":
            raise PositionCommandNotSent(response)
        fields = response.split(",", 2)
        if len(fields) == 3 and fields[0] == "RESULT" and fields[1] == str(sequence):
            result = fields[2].split(",", 1)[0]
            if result == "OK":
                return True
            if result in ("FAILED", "REJECTED", "SUPERSEDED"):
                return False
        if len(fields) > 1 and fields[0] == "LAT" and fields[1] == str(sequence):
            return True
        if is_position_command_failure(response):
            return False
    return None


def send_zero_speed(port: WifiMotorPort, timeout_s: float = 2.5) -> bool:
    """Finish m 0 ACK/RX transaction; encoder samples separately prove settling."""
    try:
        port.write(b"m 0\n")
        port.flush()
        print("MOTOR> m 0 (startup search stop)")
        deadline = time.monotonic() + timeout_s
        acknowledged = received_reply = False
        while time.monotonic() < deadline:
            raw = port.readline()
            if not raw:
                continue
            response = raw.decode("utf-8", errors="replace").rstrip()
            print(f"ESP32> {response}")
            if response == "TX ACK: OK":
                acknowledged = True
            if response.startswith(("RX id=0x141 dlc=8 data=", "RX id=0x241 dlc=8 data=")):
                data = bytes.fromhex(response.split("data=", 1)[1])
                if acknowledged and len(data) == 8 and data[0] == 0xA2:
                    received_reply = True
            if acknowledged and received_reply:
                return True
            if ("TX failed" in response or "TX queue failed" in response
                    or "Speed command failed" in response or "MOTOR_STOP_PENDING" in response
                    or response == "RX timeout"):
                return False
    except (OSError, ValueError) as error:
        print(f"Startup zero-speed transaction failed: {error}")
    return False


def send_soft_stop(port: WifiMotorPort | None) -> None:
    if port is None:
        return
    try:
        port.write(b"s\n")
        port.flush()
        print("MOTOR> s (soft stop)")
    except OSError as error:
        print(f"Could not send soft stop: {error}")


def run_motor_test(args: argparse.Namespace) -> int:
    """Check authenticated Wi-Fi and read-only CAN replies without starting sensors."""
    print("Motor-only Wi-Fi test: p and r (read-only; no movement).")
    try:
        port = WifiMotorPort(args.esp_host, args.esp_tcp_port)
        try:
            position = read_motor_position(port)
            if position is None:
                print("Motor position read failed.")
                return 1
            port.write(b"r\n")
            port.flush()
            deadline = time.monotonic() + 2.5
            while time.monotonic() < deadline:
                raw = port.readline()
                if not raw:
                    continue
                response = raw.decode("utf-8", errors="replace").rstrip()
                print(f"ESP32> {response}")
                if response.startswith("MF5015V2 temp="):
                    print(f"Wi-Fi and motor CAN readback OK; position={position:+.2f} deg")
                    return 0
                if response.startswith("TX failed:") or response == "TX queue failed":
                    break
            print("Motor status read did not complete.")
            return 1
        finally:
            port.close()
    except (OSError, ValueError, RuntimeError) as error:
        print(f"Motor-only Wi-Fi test failed: {error}")
        return 1


def run(args: argparse.Namespace) -> int:
    """監聽本機 tracker_simulator.py 轉送的兩路感測資料。"""
    try:
        faro_listener = open_faro_listener(args.faro_bind_host)
        imu_listener = open_tcp_listener(IMU_BIND_HOST, IMU_BIND_PORT)
    except OSError as error:
        if "faro_listener" in locals():
            faro_listener.close()
        print(f"Cannot listen for FARO/IMU data: {error}")
        return 1

    print(f"Waiting for FARO JSON on {args.faro_bind_host}:{FARO_BIND_PORT} and IMU JSON on {IMU_BIND_HOST}:{IMU_BIND_PORT}.")
    print("Local tracker_simulator.py forwards the streams to this controller.")

    startup_search = None
    if args.arm and getattr(args, "startup_search", STARTUP_SEARCH_ENABLED):
        startup_search = StartupSearch(
            speed_dps=STARTUP_SEARCH_SPEED_DPS,
            step_deg=STARTUP_SEARCH_STEP_DEG,
            sweep_deg=STARTUP_SEARCH_SWEEP_DEG,
            stop_margin_deg=STARTUP_SEARCH_STOP_MARGIN_DEG,
        )
    initial_stop_confirmed = startup_search is None
    next_initial_stop_at = 0.0
    motor_port: WifiMotorPort | None = None
    motor_stream: StreamingMotorClient | None = None
    startup_motor_position_deg: float | None = 0.0
    if args.arm:
        try:
            motor_port = WifiMotorPort(args.esp_host, args.esp_tcp_port)
            startup_motor_position_deg = (read_motor_position(motor_port)
                                          if startup_search is None else None)
        except (OSError, ValueError, RuntimeError) as error:
            if motor_port is not None and motor_port.is_open:
                motor_port.close()
            imu_listener.close()
            faro_listener.close()
            print(error)
            return 1

    try:
        selector = create_wifi_follow_selector(faro_listener, imu_listener)
    except (OSError, ValueError) as error:
        if motor_port is not None and motor_port.is_open:
            motor_port.close()
        imu_listener.close()
        faro_listener.close()
        print(f"Cannot initialize FARO/IMU socket selector: {error}")
        return 1
    buffers: dict[socket.socket, bytearray] = {}
    yaw_publisher = YawTelemetryPublisher(YAW_TELEMETRY_HOST, YAW_TELEMETRY_PORT)
    yaw_publisher.start()
    faro_socket: socket.socket | None = None
    imu_socket: socket.socket | None = None
    latest_imu: dict[str, float] | None = None
    latest_faro: dict[str, float | int] | None = None
    imu_received_at = faro_received_at = 0.0
    target_motor_position: float | None = None
    last_desired_heading: float | None = None
    previous_raw_yaw: float | None = None
    accepted_yaw: float | None = None
    startup_azimuth_deg: float | None = None
    startup_yaw_deg: float | None = None
    latest_motor_position_deg = startup_motor_position_deg
    next_startup_position_read_at = time.monotonic() + STARTUP_POSITION_RETRY_S
    next_position_feedback_at: float | None = None
    commanded_target: float | None = None
    last_encoder_progress_at: float | None = None
    wrong_way_samples = 0
    wrong_way_displacement = 0.0
    commanded_direction = 0
    direction_grace_until = 0.0
    direction_grace_origin = 0.0
    last_pair: tuple[int, int] | None = None
    last_good_pair_at: float | None = None
    last_report_at = 0.0
    stale_wait_reported = False
    misses = sequence = 0
    may_need_stop = False
    exit_code = 0
    next_search_feedback_at = 0.0
    last_feedback_received_at: float | None = None
    last_feedback_warning_at = float("-inf")
    # 在 run() 時讀取常數，測試可以 patch 模組常數。
    azimuth_rate = SourceRateEstimator(
        FEEDFORWARD_RATE_WINDOW_S, FEEDFORWARD_MIN_SPAN_S, FEEDFORWARD_MAX_GAP_S)
    yaw_rate = SourceRateEstimator(
        FEEDFORWARD_RATE_WINDOW_S, FEEDFORWARD_MIN_SPAN_S, FEEDFORWARD_MAX_GAP_S)
    feedforward_lead = 0.0

    print("Mode: ARMED" if args.arm else "Mode: DRY RUN (default; no motor commands).")
    print("Mode: FARO distance/Azimuth/Zenith; tracker origin is assumed.")
    if startup_search is not None:
        print("Startup measurement acquisition enabled: stop, search, settle, then follow.")
        print("SDK simulation verifies the acquisition workflow, not SMR optical centering.")
        print("Search is one-way, with a 5-degree stopping reserve inside a one-turn budget; no automatic restart.")
    else:
        print("Startup assumption: current motor direction is already aligned toward the tracker.")
    if args.arm:
        if startup_motor_position_deg is None:
            if startup_search is not None:
                print("Startup precheck: complete m 0 before p; no sweep until encoder feedback is available.")
            else:
                print("Initial motor angle unavailable; keeping the process running and retrying p every second.")
        else:
            print(f"Startup motor multi-turn position={startup_motor_position_deg:+.2f} deg.")
    print("Xsens and FARO heading frames are assumed aligned.")

    def accept_imu_yaw(sample: dict | None) -> None:
        nonlocal previous_raw_yaw, accepted_yaw
        if sample is None:
            previous_raw_yaw = None
            return
        current_raw_yaw = float(sample["yaw_deg"])
        if previous_raw_yaw is None:
            previous_raw_yaw = current_raw_yaw
            if accepted_yaw is None:
                accepted_yaw = current_raw_yaw
        else:
            previous_raw_yaw, accepted_yaw = filter_yaw_step(
                previous_raw_yaw, accepted_yaw, current_raw_yaw
            )

    def process_pair(now: float) -> None:
        nonlocal target_motor_position, last_desired_heading
        nonlocal startup_azimuth_deg, startup_yaw_deg, next_position_feedback_at
        nonlocal latest_motor_position_deg, commanded_target, wrong_way_samples
        nonlocal wrong_way_displacement
        nonlocal commanded_direction, direction_grace_until, direction_grace_origin
        nonlocal last_encoder_progress_at, last_pair
        nonlocal last_report_at, last_good_pair_at, misses, sequence, may_need_stop, exit_code
        nonlocal stale_wait_reported
        nonlocal last_feedback_received_at, last_feedback_warning_at
        nonlocal feedforward_lead
        if latest_imu is None or latest_faro is None or accepted_yaw is None:
            return
        if not received_samples_are_pairable(
            now,
            imu_received_at,
            faro_received_at,
            args.max_age_ms,
            args.max_arrival_skew_ms,
        ):
            return
        source_skew_ms = abs(
            int(latest_imu["source_time_ns"]) - int(latest_faro["source_time_ns"])
        ) / 1_000_000.0
        pair = (int(latest_imu["source_time_ns"]), int(latest_faro["source_time_ns"]))
        if pair == last_pair:
            return
        last_pair = pair
        last_good_pair_at = now
        if stale_wait_reported:
            print("Fresh FARO/Xsens samples resumed; follow control is active again.")
            stale_wait_reported = False
        desired = desired_motor_angle_from_azimuth(
            float(latest_faro["azimuth_deg"]),
            accepted_yaw,
        )
        if target_motor_position is None:
            target_motor_position = startup_motor_position_deg
            commanded_target = startup_motor_position_deg
            last_desired_heading = desired
            # 基準那一對是第一個角速度樣本：提前量為 0，不會有起始移動。
            azimuth_rate.reset()
            yaw_rate.reset()
            startup_azimuth_deg = float(latest_faro["azimuth_deg"])
            startup_yaw_deg = float(latest_imu["yaw_deg"])
            if motor_port is not None:
                next_position_feedback_at = now + POSITION_CORRECTION_PERIOD_S
            print(
                f"Startup heading baseline={desired:+.2f} deg; motor position baseline="
                f"{startup_motor_position_deg:+.2f} deg; no initial movement."
            )
        else:
            target_motor_position, last_desired_heading = accumulate_heading_target(
                float(target_motor_position), float(last_desired_heading), desired
            )
        # desired = azimuth + 180 - yaw，所以 d(目標)/dt = d(azimuth)/dt - d(yaw)/dt。
        azimuth_rate.update(int(latest_faro["source_time_ns"]), float(latest_faro["azimuth_deg"]))
        yaw_rate.update(int(latest_imu["source_time_ns"]), float(accepted_yaw))
        target_rate_dps = 0.0
        if now - faro_received_at <= FEEDFORWARD_MAX_GAP_S:
            target_rate_dps += azimuth_rate.rate_dps()
        if now - imu_received_at <= FEEDFORWARD_MAX_GAP_S:
            target_rate_dps -= yaw_rate.rate_dps()
        feedforward_lead = feedforward_lead_deg(
            target_rate_dps, FEEDFORWARD_LEAD_S, FEEDFORWARD_MAX_LEAD_DEG)
        # 運動監督（死區、方向、停滯、反向、45° 檢查）用實際送給馬達的目標；
        # 指向誤差的回報保留幾何目標。
        control_target = float(target_motor_position) + feedforward_lead
        command_speed_dps = matched_speed_dps(target_rate_dps, args.speed_dps)

        if motor_port is None:
            # Dry run follows the same position target, but cannot claim encoder feedback.
            feedback_position = latest_motor_position_deg
            do_feedback = now >= (next_position_feedback_at or 0.0)
        else:
            do_feedback = (
                next_position_feedback_at is not None and now >= next_position_feedback_at
            )
            feedback_position = latest_motor_position_deg

        if do_feedback:
            previous_feedback_position = latest_motor_position_deg
            new_encoder_sample = motor_port is None
            if motor_port is not None:
                state = motor_stream.snapshot()
                actual_position = state.position_deg
                new_encoder_sample = (
                    state.position_received_at is not None
                    and state.position_received_at != last_feedback_received_at
                )
                last_feedback_received_at = state.position_received_at
                next_position_feedback_at = now + POSITION_CORRECTION_PERIOD_S
                if actual_position is None:
                    return
                if (state.position_received_at is None or now - state.position_received_at > 1.0):
                    if now - last_feedback_warning_at >= 1.0:
                        print("Encoder telemetry unavailable/stale; using last known position, not a new measurement. "
                              "Latest continuous absolute targets continue without feedback clipping.")
                        last_feedback_warning_at = now
                if new_encoder_sample:
                    encoder_delta = actual_position - latest_motor_position_deg
                    if abs(encoder_delta) >= ENCODER_PROGRESS_THRESHOLD_DEG:
                        last_encoder_progress_at = now
                latest_motor_position_deg = actual_position
                feedback_position = actual_position
            else:
                next_position_feedback_at = now + POSITION_CORRECTION_PERIOD_S

            if not received_samples_are_pairable(
                time.monotonic(),
                imu_received_at,
                faro_received_at,
                args.max_age_ms,
                args.max_arrival_skew_ms,
            ):
                print("Position feedback took too long; skipping correction on stale sensor data.")
            else:
                encoder_error = float(commanded_target) - feedback_position
                target_error = control_target - feedback_position
                # Feedback is telemetry, not the origin of a new incremental move.
                # Clipping around a 1 Hz sample would hold turns at an obsolete waypoint.
                next_target = math.copysign(
                    math.floor(abs(control_target) * 100.0 + 0.5) / 100.0,
                    control_target,
                )
                correction = next_target - feedback_position
                previous_target_pending = abs(encoder_error) > max(args.angle_deadband, 0.2)
                send_correction = (
                    abs(next_target - float(commanded_target)) >= 0.005
                    and (abs(correction) >= args.angle_deadband or previous_target_pending)
                )
                latest_target_reached = (
                    abs(target_error) <= max(args.angle_deadband, 0.005)
                )
                # Unchanged targets need no replay; changed targets replace them immediately.
                if latest_target_reached or abs(encoder_error) <= max(args.angle_deadband, 0.2):
                    last_encoder_progress_at = None
                elif last_encoder_progress_at is None:
                    last_encoder_progress_at = time.monotonic()
                elif time.monotonic() - last_encoder_progress_at > MOTOR_STALL_TIMEOUT_S:
                    print(
                        f"Encoder made no progress for {MOTOR_STALL_TIMEOUT_S:.1f}s while "
                        f"following commanded target={commanded_target:+.2f} deg "
                        f"(actual={feedback_position:+.2f} deg); "
                        "waiting for a changed latest target without exiting."
                    )
                    last_encoder_progress_at = time.monotonic()
                next_direction = 1 if correction > 0.0 else (-1 if correction < 0.0 else 0)
                reversing = send_correction and commanded_direction not in (0, next_direction)
                feedback_now = time.monotonic()
                start_reversal_grace = reversing and feedback_now >= direction_grace_until
                reversal_grace = (
                    feedback_now < direction_grace_until
                    and abs(feedback_position - direction_grace_origin) <= REVERSAL_GRACE_DISTANCE_DEG
                )
                if new_encoder_sample and abs(encoder_error) > MAX_POSITION_TRACKING_ERROR_DEG:
                    print(
                        f"Encoder tracking error {encoder_error:+.2f} deg exceeds "
                        f"{MAX_POSITION_TRACKING_ERROR_DEG:.1f} deg; stopping."
                    )
                    exit_code = 1
                elif latest_target_reached:
                    wrong_way_samples = 0
                    wrong_way_displacement = 0.0
                elif reversal_grace or start_reversal_grace:
                    # Allow bounded braking inertia, never a sample-rate-dependent grace.
                    wrong_way_samples = 0
                    wrong_way_displacement = 0.0
                elif (
                    new_encoder_sample
                    and abs(float(commanded_target) - previous_feedback_position)
                    > max(args.angle_deadband, 0.2)
                    and (feedback_position - previous_feedback_position)
                    * (float(commanded_target) - previous_feedback_position) < 0.0
                ):
                    wrong_way_displacement += abs(feedback_position - previous_feedback_position)
                    if wrong_way_displacement + 1e-9 >= ENCODER_PROGRESS_THRESHOLD_DEG:
                        wrong_way_samples += 1
                        wrong_way_displacement = 0.0
                        print(
                            f"Opposite encoder motion ({wrong_way_samples}/{MAX_WRONG_WAY_SAMPLES}): "
                            f"previous={previous_feedback_position:+.2f} deg "
                            f"actual={feedback_position:+.2f} deg "
                            f"command target={commanded_target:+.2f} deg."
                        )
                    if wrong_way_samples >= MAX_WRONG_WAY_SAMPLES:
                        print("Encoder is moving away from the commanded position; stopping.")
                        exit_code = 1
                elif new_encoder_sample and feedback_position != previous_feedback_position:
                    wrong_way_samples = 0
                    wrong_way_displacement = 0.0

                if exit_code != 0:
                    return
                if not send_correction:
                    if latest_target_reached:
                        misses = 0
                        print(
                            f"Position check OK: target={target_motor_position:+.2f} deg "
                            f"actual={feedback_position:+.2f} deg error="
                            f"{float(target_motor_position) - feedback_position:+.2f} deg."
                        )
                    else:
                        print(
                            f"Motor tracking: setpoint={commanded_target:+.2f} deg "
                            f"actual={feedback_position:+.2f} deg; waiting for motion, "
                            f"target error={float(target_motor_position) - feedback_position:+.2f} deg."
                        )
                else:
                    sequence += 1
                    may_need_stop = motor_port is not None
                    print(
                        f"Position command: target={target_motor_position:+.2f} deg "
                        f"lead={feedforward_lead:+.2f} deg "
                        f"commanded={commanded_target:+.2f} deg next={correction:+.2f} deg "
                        f"encoder={feedback_position:+.2f} deg "
                        f"step={correction:+.2f} deg at {command_speed_dps} dps."
                    )
                    if motor_stream is not None:
                        motor_stream.publish_target(next_target, command_speed_dps, sequence,
                                                    int(latest_imu["source_time_ns"]))
                    # Submitted is not acknowledged: results arrive independently.
                    next_position_feedback_at = now + POSITION_CORRECTION_PERIOD_S
                    commanded_target = next_target
                    if start_reversal_grace:
                        direction_grace_until = now + REVERSAL_GRACE_S
                        direction_grace_origin = feedback_position
                        wrong_way_samples = 0
                        wrong_way_displacement = 0.0
                    commanded_direction = next_direction
                    if motor_port is None:
                        latest_motor_position_deg += correction
                        feedback_position = latest_motor_position_deg
                    if last_encoder_progress_at is None:
                        last_encoder_progress_at = now
                    misses = 0

        motor_heading = None
        if startup_azimuth_deg is not None and startup_yaw_deg is not None:
            motor_heading = motor_world_heading_from_position(
                startup_azimuth_deg,
                startup_yaw_deg,
                float(latest_imu["yaw_deg"]),
                startup_motor_position_deg,
                latest_motor_position_deg,
            )
        yaw_publisher.update(
            float(latest_imu["yaw_deg"]),
            int(latest_imu["source_time_ns"]),
            motor_heading,
            motor_heading_source="encoder" if motor_port is not None else "estimate",
        )

        pending = float(target_motor_position) - latest_motor_position_deg

        if now - last_report_at >= 0.5:
            tracker_values = (
                f"azimuth={float(latest_faro['azimuth_deg']):+.3f} deg "
                f"distance={latest_faro['distance_mm']} mm zenith={latest_faro['zenith_deg']} deg"
            )
            print(f"FARO {tracker_values} yaw={latest_imu['yaw_deg']:+.2f} "
                  f"used_yaw={accepted_yaw:+.2f} "
                  f"target={desired:+.2f} motor_heading={motor_heading!s} "
                  f"pending={pending:+.2f} deg source_skew={source_skew_ms:.1f} ms")
            last_report_at = now

    try:
        while exit_code == 0:
            if motor_stream is not None:
                for message in motor_stream.drain_messages():
                    print(message if message.startswith("MOTOR>") else f"ESP32> {message}")
                state = motor_stream.snapshot()
                if state.fault:
                    # The stream thread writes one s (bounded) or, if a motion line was
                    # half written / the stop cannot complete, closes the connection so
                    # the firmware disconnect protection stops; no further motion.
                    print(f"Motor CAN/ESP fault ({state.fault}); stop requested, "
                          "following ended. Confirm the motor has physically stopped.")
                    exit_code = 1
                    break
                if state.error:
                    raise ConnectionError(state.error)
            events = selector.select(timeout=POSITION_CORRECTION_PERIOD_S)
            for key, _ in events:
                channel = key.fileobj
                if key.data in ("faro_listener", "imu_listener"):
                    listener = faro_listener if key.data == "faro_listener" else imu_listener
                    stream = "faro" if key.data == "faro_listener" else "imu"
                    connection, address = listener.accept()
                    current = faro_socket if stream == "faro" else imu_socket
                    if current is not None:
                        connection.close()
                        print(f"Rejected an extra {stream.upper()} source connection.")
                        continue
                    connection.setblocking(False)
                    if stream == "faro":
                        faro_socket = connection
                    else:
                        imu_socket = connection
                    buffers[connection] = bytearray()
                    selector.register(connection, selectors.EVENT_READ, stream)
                    print(f"{stream.upper()} source connected from {address[0]}:{address[1]}.")
                    continue

                try:
                    sample, sample_received_at = drain_latest_sample(
                        channel, buffers.setdefault(channel, bytearray()), key.data, args.faro_mode,
                        accept_imu_yaw if key.data == "imu" else None,
                    )
                except ConnectionError:
                    selector.unregister(channel)
                    buffers.pop(channel, None)
                    channel.close()
                    if key.data == "faro":
                        faro_socket = None
                        latest_faro = None
                        faro_received_at = 0.0
                    else:
                        imu_socket = None
                        latest_imu = None
                        imu_received_at = 0.0
                        previous_raw_yaw = None
                    print(f"{key.data.upper()} source disconnected; waiting for automatic reconnect.")
                    continue
                if sample is None:
                    if sample_received_at is not None:
                        if key.data == "imu":
                            latest_imu = None
                            imu_received_at = 0.0
                        else:
                            latest_faro = None
                            faro_received_at = 0.0
                    continue
                if key.data == "imu":
                    latest_imu = sample
                    imu_received_at = sample_received_at
                else:
                    if (latest_faro is not None and int(sample["source_time_ns"])
                            <= int(latest_faro["source_time_ns"])):
                        continue
                    latest_faro = sample
                    faro_received_at = sample_received_at

            now = time.monotonic()
            if not initial_stop_confirmed:
                if now < next_initial_stop_at:
                    continue
                may_need_stop = True
                initial_stop_confirmed = send_zero_speed(motor_port)
                next_initial_stop_at = time.monotonic() + STARTUP_POSITION_RETRY_S
                if not initial_stop_confirmed:
                    print("Initial zero-speed transaction incomplete; no scan or p request sent. Retrying m 0.")
                    continue
                next_startup_position_read_at = time.monotonic()
            if startup_motor_position_deg is None:
                if now >= next_startup_position_read_at:
                    position = read_motor_position(motor_port)
                    next_startup_position_read_at = time.monotonic() + STARTUP_POSITION_RETRY_S
                    if position is not None:
                        startup_motor_position_deg = position
                        latest_motor_position_deg = position
                        if startup_search is not None:
                            startup_search.confirm_initial_stop(time.monotonic())
                        print(f"Startup motor multi-turn position={position:+.2f} deg; ready for fresh sensor data.")
                    else:
                        print("Still waiting for initial motor angle; retrying without exiting.")
                # Keep draining sensors while waiting; establish the heading
                # baseline with a fresh pair after the motor angle is known.
                continue
            if startup_search is not None and startup_search.phase != "ready":
                if now < next_search_feedback_at:
                    continue
                next_search_feedback_at = now + STARTUP_SEARCH_FEEDBACK_S
                position = read_motor_position(motor_port)
                if position is None:
                    startup_search.feedback_unavailable(time.monotonic())
                    next_search_feedback_at = time.monotonic() + STARTUP_POSITION_RETRY_S
                    print("Startup position feedback unavailable; no move sent; retrying without exiting.")
                    continue
                else:
                    now = time.monotonic()
                    previous_phase = startup_search.phase
                    imu_fresh = (latest_imu is not None and accepted_yaw is not None
                                 and 0 <= now - imu_received_at <= args.max_age_ms / 1000.0)
                    faro_fresh = (latest_faro is not None
                                  and 0 <= now - faro_received_at <= args.max_age_ms / 1000.0)
                    action = startup_search.advance(
                        now=now, position_deg=position, imu_fresh=imu_fresh,
                        faro_connected=faro_socket is not None, faro_fresh=faro_fresh,
                        measurement_id=(latest_faro.get("measurement_id") if latest_faro else None),
                        faro_received_at=faro_received_at,
                    )
                    if action is not None:
                        may_need_stop = True
                        if action.kind == "stop":
                            confirmed = send_zero_speed(motor_port)
                        else:
                            sequence += 1
                            try:
                                confirmed = send_position_step(
                                    motor_port, position + action.degrees, action.speed_dps, sequence,
                                    int(latest_imu["source_time_ns"]),
                                ) is True
                            except PositionCommandNotSent:
                                startup_search.feedback_unavailable(time.monotonic())
                                next_search_feedback_at = time.monotonic() + STARTUP_POSITION_RETRY_S
                                print("Search command was not sent; waiting for fresh feedback.")
                                continue
                        startup_search.acknowledge(action, confirmed, time.monotonic())
                    if startup_search.phase != previous_phase:
                        print(f"Startup acquisition: {previous_phase} -> {startup_search.phase}")
                    if startup_search.phase == "ready":
                        startup_motor_position_deg = latest_motor_position_deg = position
                        may_need_stop = False
                        print(f"Stable SDK measurement acquired at encoder={position:+.2f} deg. "
                              "Establishing the follow reference; optical centering is not measured.")
                if startup_search.phase == "failed":
                    print("Startup acquisition failed: " + startup_search.reason)
                    exit_code = 1
                    break
                if startup_search.phase != "ready":
                    continue
            if motor_port is not None and motor_stream is None:
                motor_stream = StreamingMotorClient.adopt(
                    motor_port, startup_motor_position_deg, stop_on_failure=True)
                motor_stream.start()
                print("Asynchronous motor control active: latest t target replaces old goals; "
                      "OK results do not gate publishing; 5 consecutive FAILED results (or any REJECTED) stop.")
            process_pair(now)
            if (last_good_pair_at is not None
                    and time.monotonic() - last_good_pair_at
                    > (args.max_age_ms + args.max_arrival_skew_ms) / 1000.0):
                if not stale_wait_reported:
                    print(
                        "FARO/Xsens samples are stale; new follow commands are paused. "
                        "The process remains active and waits for fresh data."
                    )
                    stale_wait_reported = True
    except KeyboardInterrupt:
        print("\nStopped by user.")
    except (OSError, ValueError, ConnectionError) as error:
        print(f"FARO follow stopped: {error}")
        exit_code = 1
    finally:
        yaw_publisher.close()
        if motor_stream is not None:
            stop_written = motor_stream.close(send_stop=may_need_stop)
            for message in motor_stream.drain_messages():
                print(f"ESP32> {message}")
            final = motor_stream.snapshot()
            if may_need_stop or final.fault:
                if final.stop_written or (may_need_stop and stop_written):
                    print("Stop line written; CAN acceptance and physical stop are unconfirmed.")
                elif final.stop_via_disconnect:
                    print("STOP LINE NOT COMPLETED; the Wi-Fi connection was closed so the "
                          "firmware disconnect protection must stop the motor. Unconfirmed: "
                          "check the motor has physically stopped.")
                else:
                    print("STOP NOT WRITTEN; motor stop is unconfirmed.")
        elif may_need_stop:
            if startup_search is not None and startup_search.phase != "ready":
                if not send_zero_speed(motor_port):
                    print("STARTUP STOP NOT CONFIRMED; cut motor power if it is still moving.")
            else:
                send_soft_stop(motor_port)
        if motor_port is not None and motor_port.is_open:
            motor_port.close()
        selector.close()
        if faro_socket is not None:
            faro_socket.close()
        if imu_socket is not None:
            imu_socket.close()
        imu_listener.close()
        faro_listener.close()
    return exit_code


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Use FARO distance/Azimuth/Zenith and Xsens yaw to keep one MF5015V2 facing the origin."
    )
    parser.set_defaults(
        faro_mode=FARO_MODE,
        esp_host=ESP32_HOST,
        esp_tcp_port=ESP32_TCP_PORT,
        sensor_ip=SENSOR_IP,
        sensor_port=SENSOR_PORT,
        remote_user=REMOTE_USER,
        remote_root=REMOTE_ROOT,
        remote_python=REMOTE_PYTHON,
        faro_bind_host=FARO_BIND_HOST,
        speed_dps=SPEED_DPS,
        max_misses=MAX_MISSES,
        max_age_ms=MAX_SAMPLE_AGE_MS,
        max_arrival_skew_ms=MAX_ARRIVAL_SKEW_MS,
        angle_deadband=ANGLE_DEADBAND_DEG,
        startup_search=STARTUP_SEARCH_ENABLED,
    )
    parser.add_argument("--arm", action="store_true",
                        help="enable startup acquisition and following; missing measurements may start a bounded search")
    parser.add_argument("--motor_test", action="store_true",
                        help="read motor position and state over Wi-Fi without IMU/FARO or motion")
    args = parser.parse_args()
    if args.faro_mode != "azimuth":
        parser.error("This controller accepts only FARO distance/Azimuth/Zenith measurements.")
    numeric_values = [args.angle_deadband, args.max_age_ms, args.max_arrival_skew_ms]
    for value in numeric_values:
        if not math.isfinite(value):
            parser.error("numeric settings must be finite")
    if not 1 <= args.speed_dps <= 720:
        parser.error("SPEED_DPS must be between 1 and 720")
    if (args.angle_deadband < 0 or args.max_age_ms <= 0
            or args.max_arrival_skew_ms <= 0):
        parser.error("deadband cannot be negative; sample age and arrival skew must be positive")
    if args.max_misses < 1:
        parser.error("MAX_MISSES must be at least 1")
    if args.arm and args.max_age_ms > ARMED_MAX_SAMPLE_AGE_MS:
        parser.error(
            f"armed mode cannot use MAX_SAMPLE_AGE_MS above {ARMED_MAX_SAMPLE_AGE_MS:g}"
        )
    if args.arm and args.max_arrival_skew_ms > ARMED_MAX_ARRIVAL_SKEW_MS:
        parser.error(
            f"armed mode cannot use MAX_ARRIVAL_SKEW_MS above {ARMED_MAX_ARRIVAL_SKEW_MS:g}"
        )
    return args


if __name__ == "__main__":
    arguments = parse_args()
    raise SystemExit(run_motor_test(arguments) if arguments.motor_test else run(arguments))
