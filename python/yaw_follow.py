"""Point the MF5015V2 toward a fixed origin using Xsens inertial data."""

from __future__ import annotations

import argparse
import base64
import getpass
import json
import math
import os
import socket
import time
from pathlib import Path

from xsens.inertial_position import enu_to_startup_xy, integrate_xy, sample_interval

MOTOR_ANGLE_INCREMENT_LSB_DEG = 0.01
MAX_POSITION_STEP_DEG = 10.0
MAX_FOLLOW_SPEED_DPS = 180

try:
    import serial
except ImportError:
    print("pyserial is required: python -m pip install pyserial")
    raise SystemExit(1)

try:
    import paramiko
except ImportError:
    print("paramiko is required: python -m pip install paramiko")
    raise SystemExit(1)

# Edit these connection settings for your setup.
SENSOR_IP = "10.127.162.57"
SENSOR_PORT = 5007
EXISTING_READER_PORT = 5006
ESP32_PORT = "COM7"
SERIAL_BAUD = 115200
REMOTE_USER = "pmc64"
REMOTE_ROOT = r"C:\Users\PMC64\Desktop\xsens_mti630r"
REMOTE_PYTHON = r"C:\Users\PMC64\AppData\Local\Programs\Python\Python39\python.exe"
REMOTE_READER_NAME = "mti630r_yaw_follow_reader.py"


def run_remote_powershell(client: paramiko.SSHClient, script: str) -> tuple[str, str, int]:
    encoded = base64.b64encode(script.encode("utf-16le")).decode("ascii")
    _, stdout, stderr = client.exec_command(
        f"powershell -NoProfile -EncodedCommand {encoded}", timeout=15
    )
    output = stdout.read().decode("utf-8", errors="replace")
    error = stderr.read().decode("utf-8", errors="replace")
    status = stdout.channel.recv_exit_status()
    return output, error, status


def start_remote_reader() -> tuple[paramiko.SSHClient, int]:
    password = os.environ.get("IMU_SSH_PASSWORD") or getpass.getpass(
        f"SSH password for {REMOTE_USER}@{SENSOR_IP}: "
    )
    client = paramiko.SSHClient()
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(SENSOR_IP, username=REMOTE_USER, password=password, timeout=10)
    reader_pid: int | None = None

    root_ps = REMOTE_ROOT.replace("'", "''")
    python_ps = REMOTE_PYTHON.replace("'", "''")
    reader_path = f"{REMOTE_ROOT}\\{REMOTE_READER_NAME}"
    preflight = f"""
$root = '{root_ps}'
$python = '{python_ps}'
if (-not (Test-Path -LiteralPath $root)) {{ Write-Output 'ROOT=NOT_FOUND'; exit 2 }}
if (-not (Test-Path -LiteralPath $python)) {{ Write-Output 'PYTHON=NOT_FOUND'; exit 3 }}
$version = & $python --version 2>&1
Write-Output ('PYTHON_VERSION=' + $version)
$readerProcesses = Get-CimInstance Win32_Process | Where-Object {{
    $_.Name -eq 'python.exe' -and $_.CommandLine -like '*{REMOTE_READER_NAME}*'
}}
if ($readerProcesses) {{ Write-Output 'READER_PROCESS=IN_USE'; exit 5 }}
$listener = Get-NetTCPConnection -LocalPort {SENSOR_PORT} -State Listen -ErrorAction SilentlyContinue
if ($listener) {{ Write-Output 'PORT=IN_USE'; exit 4 }}
$existingListener = Get-NetTCPConnection -LocalPort {EXISTING_READER_PORT} -State Listen -ErrorAction SilentlyContinue
if ($existingListener) {{ Write-Output 'EXISTING_READER=LISTENING'; exit 6 }}
Write-Output 'READY=1'
"""
    try:
        output, error, status = run_remote_powershell(client, preflight)
        if status != 0 or "READY=1" not in output:
            if "EXISTING_READER=LISTENING" in output:
                raise RuntimeError(
                    f"Another Xsens reader is already listening on TCP {EXISTING_READER_PORT} and likely owns the sensor. "
                    "yaw_follow will not stop or replace it; stop that reader explicitly before starting this standalone session."
                )
            raise RuntimeError(
                f"Remote Xsens startup preflight failed: {output.strip()} {error.strip()}"
            )

        source = Path(__file__).resolve().parent / "xsens" / "mti630r_reader.py"
        with client.open_sftp() as sftp:
            sftp.put(str(source), reader_path.replace("\\", "/"))

        launch = f"""
$root = '{root_ps}'
$python = '{python_ps}'
$reader = Join-Path $root '{REMOTE_READER_NAME}'
$stdout = Join-Path $root 'mti_stream_yaw_follow.log'
$stderr = Join-Path $root 'mti_stream_yaw_follow_error.log'
Write-Output ('READER_EXISTS=' + (Test-Path -LiteralPath $reader))
$commandLine = 'cmd.exe /c ""' + $python + '" -u "' + $reader + '" --rate 100 --tcp-port {SENSOR_PORT} --print-rate 1 --stream-rate 100 > "' + $stdout + '" 2> "' + $stderr + '""'
$result = Invoke-CimMethod -ClassName Win32_Process -MethodName Create -Arguments @{{CommandLine=$commandLine; CurrentDirectory=$root}}
Write-Output ('CREATE_RETURN=' + $result.ReturnValue)
Write-Output ('READER_PID=' + $result.ProcessId)
"""
        output, error, status = run_remote_powershell(client, launch)
        pid_line = next((line for line in output.splitlines() if line.startswith("READER_PID=")), None)
        if status != 0 or "CREATE_RETURN=0" not in output or pid_line is None:
            raise RuntimeError(f"Could not start remote Xsens reader: {output.strip()} {error.strip()}")
        reader_pid = int(pid_line.split("=", 1)[1])

        for _ in range(120):
            time.sleep(0.5)
            check, _, _ = run_remote_powershell(
                client,
                f"""
$listener = Get-NetTCPConnection -LocalPort {SENSOR_PORT} -State Listen -ErrorAction SilentlyContinue
if ($listener) {{ Write-Output 'TCP=LISTENING' }}
$readerProcess = Get-CimInstance Win32_Process | Where-Object {{
    $_.Name -eq 'python.exe' -and $_.CommandLine -like '*{REMOTE_READER_NAME}*'
}}
if (-not $readerProcess) {{ Write-Output 'READER=EXITED' }}
""",
            )
            if "TCP=LISTENING" in check:
                print(f"Started standalone Xsens reader: TCP {SENSOR_IP}:{SENSOR_PORT} (PID {reader_pid}).")
                return client, reader_pid
            if "READER=EXITED" in check:
                break

        logs, _, _ = run_remote_powershell(
            client,
            f"""
$outLog = Join-Path '{root_ps}' 'mti_stream_yaw_follow.log'
$errLog = Join-Path '{root_ps}' 'mti_stream_yaw_follow_error.log'
Write-Output ('OUT_EXISTS=' + (Test-Path -LiteralPath $outLog))
Write-Output ('ERR_EXISTS=' + (Test-Path -LiteralPath $errLog))
if (Test-Path -LiteralPath $outLog) {{ Get-Content -LiteralPath $outLog -Tail 20 }}
if (Test-Path -LiteralPath $errLog) {{ Get-Content -LiteralPath $errLog -Tail 20 }}
""",
        )
        stop_remote_reader(client, reader_pid)
        raise RuntimeError(
            "Remote Xsens reader did not start listening. "
            f"Startup diagnostics: {output.strip()} {logs.strip() or '(no log output)'}"
        )
    except BaseException:
        if reader_pid is not None:
            stop_remote_reader(client, reader_pid)
        client.close()
        raise


def stop_remote_reader(client: paramiko.SSHClient, reader_pid: int) -> None:
    script = f"""
$process = Get-CimInstance Win32_Process -Filter 'ProcessId = {reader_pid}' -ErrorAction SilentlyContinue
$readerProcesses = Get-CimInstance Win32_Process | Where-Object {{
    $_.Name -eq 'python.exe' -and $_.CommandLine -like '*{REMOTE_READER_NAME}*'
}}
$stopped = $false
foreach ($reader in $readerProcesses) {{
    Stop-Process -Id $reader.ProcessId -ErrorAction SilentlyContinue
    $stopped = $true
}}
if ($process -and $process.CommandLine -like '*{REMOTE_READER_NAME}*') {{
    Stop-Process -Id {reader_pid} -ErrorAction SilentlyContinue
    $stopped = $true
}}
if ($stopped) {{
    Write-Output 'STOPPED=1'
}} else {{ Write-Output 'STOPPED=0' }}
"""
    try:
        output, _, _ = run_remote_powershell(client, script)
        if "STOPPED=1" in output:
            print("Stopped the Xsens reader started by yaw_follow.py.")
    except (OSError, paramiko.SSHException) as error:
        print(f"Could not stop the remote reader PID {reader_pid}: {error}")


def open_sensor_connection() -> tuple[socket.socket, paramiko.SSHClient, int]:
    ssh_client, reader_pid = start_remote_reader()
    try:
        sensor = socket.create_connection((SENSOR_IP, SENSOR_PORT), timeout=10)
        sensor.settimeout(0.05)
        return sensor, ssh_client, reader_pid
    except OSError:
        stop_remote_reader(ssh_client, reader_pid)
        ssh_client.close()
        raise


def wrap_degrees(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0


def parse_imu_line(line: bytes) -> dict[str, float | int] | None:
    float_keys = (
        "time_s", "yaw", "free_acc_x", "free_acc_y", "free_acc_z",
        "q_w", "q_x", "q_y", "q_z",
    )
    try:
        packet = json.loads(line.decode("utf-8"))
        if packet.get("stream_version") != 1:
            return None
        sample = {key: float(packet[key]) for key in float_keys}
        sample["host_read_ns"] = int(packet["host_read_ns"])
        sample["packet_counter"] = int(packet["packet_counter"])
        sample["sample_time_fine"] = int(packet["sample_time_fine"])
        sample["counter_rate_hz"] = int(packet["packet_counter_rate_hz"])
        for key in ("dv_x", "dv_y", "dv_z", "dq_w", "dq_x", "dq_y", "dq_z"):
            value = packet.get(key)
            sample[key] = float(value) if value is not None else math.nan
        if not all(math.isfinite(sample[key]) for key in float_keys):
            return None
        if not 0 <= sample["packet_counter"] <= 0xFFFF:
            return None
        if not 0 <= sample["sample_time_fine"] <= 0xFFFFFFFF:
            return None
        if not 1 <= sample["counter_rate_hz"] <= 400:
            return None
        return sample
    except (UnicodeDecodeError, json.JSONDecodeError, KeyError, TypeError, ValueError, OverflowError):
        return None


def target_angle(
    position_x: float,
    position_y: float,
    yaw_change: float,
) -> float:
    """Return the motor angle that counter-rotates yaw while facing the origin."""
    bearing = math.degrees(math.atan2(-position_y, -position_x))
    return wrap_degrees(bearing - yaw_change)


def relative_target_delta(desired_angle: float, confirmed_target: float) -> float:
    """Return the next shortest relative step from the last confirmed target."""
    return wrap_degrees(desired_angle - confirmed_target)


def quantize_angle_increment(angle_degrees: float) -> float:
    """Round to the firmware's 0.01-degree CAN angle increment resolution."""
    units = math.floor(abs(angle_degrees) / MOTOR_ANGLE_INCREMENT_LSB_DEG + 0.5)
    return math.copysign(units * MOTOR_ANGLE_INCREMENT_LSB_DEG, angle_degrees)


def verify_sample_firmware(port: serial.Serial) -> bool:
    """Read motor state before allowing any single-motor position command."""
    print("Checking sample firmware and CAN response with read-only command 'r'.")
    port.write(b"r\n")
    port.flush()
    deadline = time.monotonic() + 2.5
    while time.monotonic() < deadline:
        raw = port.readline()
        if not raw:
            continue
        response = raw.decode("utf-8", errors="replace").rstrip()
        print(f"ESP32> {response}")
        if "Select a motor with m1 or m2." in response:
            print(
                "Firmware mismatch: ESP32 is running the dual-motor command parser, "
                "not mf5015v2_sample. No movement command will be sent."
            )
            return False
        if response.startswith("RX id=") and "data=9A" in response:
            print("Sample firmware/CAN read-state preflight: PASS")
            return True
        if "TX failed: no CAN ACK" in response or "TX queue failed" in response:
            print("Read-state preflight failed; no movement command will be sent.")
            return False
    print("Read-state preflight timed out; no movement command will be sent.")
    return False


def send_position_step(
    port: serial.Serial | None,
    delta_degrees: float,
    speed_dps: int,
    sequence: int,
    imu_timestamp_ns: int,
) -> bool:
    # The six-field form makes mf5015v2_sample.ino report LAT after CAN TX success.
    command = (
        f"n {delta_degrees:.3f} {speed_dps} {sequence} "
        f"{imu_timestamp_ns} {time.time_ns()}"
    )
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
        if response.startswith("LAT,"):
            fields = response.split(",", 2)
            if len(fields) > 1 and fields[1].isdigit() and int(fields[1]) == sequence:
                return True
    return False


def send_soft_stop(port: serial.Serial | None) -> None:
    if port is None:
        return
    try:
        port.write(b"s\n")
        port.flush()
        print("MOTOR> s (soft stop)")
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            raw = port.readline()
            if raw:
                print(f"ESP32> {raw.decode('utf-8', errors='replace').rstrip()}")
    except serial.SerialException as error:
        print(f"Could not send the final soft-stop command: {error}")


def run(args: argparse.Namespace) -> int:
    try:
        position_x_mm = args.position_x_mm
        position_y_mm = args.position_y_mm
        if position_x_mm is None:
            position_x_mm = float(input("Current Xsens X position relative to origin (mm): ").strip())
        if position_y_mm is None:
            position_y_mm = float(input("Current Xsens Y position relative to origin (mm): ").strip())
        if not math.isfinite(position_x_mm) or not math.isfinite(position_y_mm):
            raise ValueError("X/Y displacements must be finite numbers.")
        if math.hypot(position_x_mm, position_y_mm) < 1.0:
            raise ValueError("Xsens must be at least 1 mm from the origin.")
    except (ValueError, EOFError) as error:
        print(f"Invalid origin displacement: {error}")
        return 2

    initial_x = position_x_mm / 1000.0
    initial_y = position_y_mm / 1000.0
    try:
        sensor, ssh_client, reader_pid = open_sensor_connection()
    except (OSError, RuntimeError, paramiko.SSHException) as error:
        print(f"Cannot start/connect to standalone Xsens reader: {error}")
        return 1

    motor_port = None
    try:
        if args.arm:
            motor_port = serial.Serial()
            motor_port.port = ESP32_PORT
            motor_port.baudrate = SERIAL_BAUD
            motor_port.timeout = 0.02
            motor_port.write_timeout = 1.0
            motor_port.dsrdtr = False
            motor_port.rtscts = False
            motor_port.dtr = False
            motor_port.rts = False
            motor_port.open()
            motor_port.reset_input_buffer()
    except serial.SerialException as error:
        sensor.close()
        stop_remote_reader(ssh_client, reader_pid)
        ssh_client.close()
        print(f"Cannot open ESP32 serial port {ESP32_PORT}: {error}")
        return 1

    print(f"Xsens TCP connected: {SENSOR_IP}:{SENSOR_PORT}")
    print(
        "Initial Xsens position relative to origin in startup XY frame: "
        f"x={position_x_mm:+.1f} mm, y={position_y_mm:+.1f} mm"
    )
    print(f"MF5015V2 sample on {ESP32_PORT}.")
    print("Keep the IMU still during startup calibration.")
    print("MTi-630R position is inertial dead reckoning; long-term XY will drift without external aiding.")
    print("Mode: ARMED - motor commands are enabled" if args.arm
          else "Mode: DRY RUN - no motor commands will be sent")
    print("Press Ctrl+C to stop; the armed mode sends the sample firmware's 's' command.")

    buffer = b""
    calibration: list[tuple[float, float, float]] = []
    calibration_started: float | None = None
    free_acc_bias: tuple[float, float, float] | None = None
    initial_yaw: float | None = None
    previous_time_fine: int | None = None
    previous_acceleration: tuple[float, float] | None = None
    last_sample_at: float | None = None
    velocity_x = velocity_y = 0.0
    position_x, position_y = initial_x, initial_y
    confirmed_target: float | None = None
    last_command_at = 0.0
    last_report_at = 0.0
    sequence = 0
    consecutive_misses = 0
    exit_code = 0
    may_need_stop = False

    try:
        if motor_port is not None and not verify_sample_firmware(motor_port):
            return 2
        while exit_code == 0:
            try:
                chunk = sensor.recv(4096)
            except socket.timeout:
                if last_sample_at is not None and time.monotonic() - last_sample_at > 0.15:
                    print("Xsens stream stalled for over 150 ms; stopping follow mode.")
                    exit_code = 1
                    break
                continue
            if not chunk:
                print("Xsens TCP stream closed.")
                exit_code = 1
                break
            buffer += chunk
            if len(buffer) > 1_000_000:
                print("Xsens TCP line buffer exceeded 1 MB; rejecting malformed stream.")
                exit_code = 1
                break

            while b"\n" in buffer:
                raw, buffer = buffer.split(b"\n", 1)
                sample = parse_imu_line(raw)
                if sample is None:
                    print("Invalid/incomplete Xsens sample; stopping before another motor command.")
                    exit_code = 1
                    break
                last_sample_at = time.monotonic()

                q_norm = math.sqrt(sum(sample[key] ** 2 for key in ("q_w", "q_x", "q_y", "q_z")))
                if not 0.9 <= q_norm <= 1.1:
                    print("Invalid Xsens quaternion; stopping follow mode.")
                    exit_code = 1
                    break
                if initial_yaw is None:
                    initial_yaw = math.radians(sample["yaw"])
                    calibration_started = time.monotonic()
                    confirmed_target = target_angle(position_x, position_y, 0.0)
                    print(
                        f"Startup relative-angle reference: {confirmed_target:+.2f} deg; "
                        "the motor should already face the origin."
                    )
                acceleration_local = enu_to_startup_xy(
                    (sample["free_acc_x"], sample["free_acc_y"], sample["free_acc_z"]),
                    initial_yaw,
                )

                if free_acc_bias is None:
                    if previous_time_fine is not None:
                        try:
                            sample_interval(
                                sample["sample_time_fine"], previous_time_fine,
                            )
                        except ValueError as error:
                            print(f"Invalid Xsens device-clock interval during calibration: {error}")
                            exit_code = 1
                            break
                    calibration.append(acceleration_local)
                    previous_time_fine = sample["sample_time_fine"]
                    if (calibration_started is not None
                            and time.monotonic() - calibration_started < args.calibration_seconds):
                        continue
                    free_acc_bias = tuple(
                        sum(row[axis] for row in calibration) / len(calibration)
                        for axis in range(3)
                    )
                    previous_acceleration = (
                        acceleration_local[0] - free_acc_bias[0],
                        acceleration_local[1] - free_acc_bias[1],
                    )
                    print(
                        "Calibration complete; startup-frame free-acceleration bias: "
                        f"({free_acc_bias[0]:.4f}, {free_acc_bias[1]:.4f}, "
                        f"{free_acc_bias[2]:.4f}) m/s^2"
                    )
                    continue

                try:
                    dt = sample_interval(
                        sample["sample_time_fine"], previous_time_fine,
                    )
                except ValueError as error:
                    print(f"Invalid Xsens device-clock interval: {error}; stopping follow mode.")
                    exit_code = 1
                    break
                previous_time_fine = sample["sample_time_fine"]

                acceleration_current = (
                    acceleration_local[0] - free_acc_bias[0],
                    acceleration_local[1] - free_acc_bias[1],
                )
                if previous_acceleration is None:
                    previous_acceleration = acceleration_current
                (position_x, position_y), (velocity_x, velocity_y) = integrate_xy(
                    (position_x, position_y),
                    (velocity_x, velocity_y),
                    previous_acceleration,
                    acceleration_current,
                    dt,
                )
                previous_acceleration = acceleration_current

                yaw_change = wrap_degrees(sample["yaw"] - math.degrees(initial_yaw or 0.0))
                desired = target_angle(
                    position_x,
                    position_y,
                    yaw_change,
                )
                assert confirmed_target is not None
                pending = relative_target_delta(desired, confirmed_target)
                now = time.monotonic()
                if abs(pending) >= args.angle_deadband and now - last_command_at >= args.command_period:
                    step_limit = min(
                        MAX_POSITION_STEP_DEG,
                        args.max_angle_step,
                        args.follow_speed_dps * args.command_period,
                    )
                    step = quantize_angle_increment(
                        max(-step_limit, min(step_limit, pending))
                    )
                    if step == 0.0:
                        last_command_at = now
                        continue
                    sequence += 1
                    last_command_at = now
                    may_need_stop = motor_port is not None
                    if send_position_step(
                        motor_port, step, args.follow_speed_dps, sequence, sample["host_read_ns"]
                    ):
                        assert confirmed_target is not None
                        confirmed_target = wrap_degrees(confirmed_target + step)
                        if consecutive_misses:
                            print(f"CAN TX confirmed again after {consecutive_misses} missed confirmation(s).")
                        consecutive_misses = 0
                    else:
                        consecutive_misses += 1
                        print(
                            f"No CAN TX confirmation for sequence {sequence}; "
                            f"unconfirmed angle remains pending ({pending:+.3f} deg), "
                            f"consecutive misses={consecutive_misses}/{args.max_consecutive_misses}."
                        )
                        if consecutive_misses >= args.max_consecutive_misses:
                            print(
                                f"{args.max_consecutive_misses} consecutive CAN TX confirmations "
                                "were missed; stopping follow mode."
                            )
                            exit_code = 1
                            return exit_code

                if now - last_report_at >= 0.5:
                    print(
                        f"position x={position_x * 1000:+.1f} mm y={position_y * 1000:+.1f} mm "
                        f"velocity=({velocity_x:+.3f},{velocity_y:+.3f}) m/s "
                        f"yaw={sample['yaw']:+.2f} deg target={desired:+.2f} deg "
                        f"pending={pending:+.2f} deg counter={sample['packet_counter']} "
                        f"SampleTimeFine={sample['sample_time_fine']}"
                    )
                    last_report_at = now
    except KeyboardInterrupt:
        print("\nStopped by user.")
    except (OSError, serial.SerialException) as error:
        print(f"Follow mode error: {error}")
        exit_code = 1
    finally:
        if may_need_stop:
            send_soft_stop(motor_port)
        if motor_port is not None:
            motor_port.close()
        sensor.close()
        stop_remote_reader(ssh_client, reader_pid)
        ssh_client.close()
    return exit_code


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Use Xsens displacement and yaw to keep one MF5015V2 pointed toward an origin."
    )
    parser.add_argument("-x", "--position_x_mm", "--position-x-mm",
                        dest="position_x_mm", type=float,
                        help="current Xsens X position relative to the origin; prompts if omitted")
    parser.add_argument("-y", "--position_y_mm", "--position-y-mm",
                        dest="position_y_mm", type=float,
                        help="current Xsens Y position relative to the origin; prompts if omitted")
    parser.add_argument("--calibration-seconds", type=float, default=2.0,
                        help="startup stationary free-acceleration bias calibration duration")
    parser.add_argument("--angle-deadband", type=float, default=0.01,
                        help="minimum accumulated motor angle to send (default 0.01 deg)")
    parser.add_argument("--command-period", type=float, default=0.1,
                        help="minimum interval between position commands")
    parser.add_argument("--max-angle-step", type=float, default=MAX_POSITION_STEP_DEG,
                        help="maximum relative movement in one command (hard limit 10 deg)")
    parser.add_argument("--follow-speed-dps", type=int, default=180,
                        help="MF5015V2 A8 incremental-angle speed limit, 1..180 dps")
    parser.add_argument("--max-consecutive-misses", type=int, default=5,
                        help="stop after this many consecutive unconfirmed CAN transmissions")
    parser.add_argument("--arm", dest="arm", action="store_true",
                        help="enable motor commands (default is dry-run)")
    parser.add_argument("--dry-run", dest="arm", action="store_false",
                        help="calculate and print commands without moving the motor")
    parser.set_defaults(arm=False)
    args = parser.parse_args()
    if not 1 <= SENSOR_PORT <= 65535:
        parser.error("Edit SENSOR_PORT at the top of this file; it must be between 1 and 65535")
    if args.calibration_seconds <= 0:
        parser.error("calibration duration must be positive")
    if any(value is not None and not math.isfinite(value)
           for value in (args.position_x_mm, args.position_y_mm)):
        parser.error("X/Y positions must be finite")
    if args.angle_deadband < 0:
        parser.error("angle deadband cannot be negative")
    if args.command_period <= 0:
        parser.error("command period must be positive")
    if not 0 < args.max_angle_step <= MAX_POSITION_STEP_DEG:
        parser.error("--max-angle-step must be greater than 0 and at most 10 degrees")
    if not 1 <= args.follow_speed_dps <= MAX_FOLLOW_SPEED_DPS:
        parser.error("--follow-speed-dps must be between 1 and 180 dps")
    if args.max_consecutive_misses < 1:
        parser.error("--max-consecutive-misses must be at least 1")
    return args


if __name__ == "__main__":
    raise SystemExit(run(parse_args()))
