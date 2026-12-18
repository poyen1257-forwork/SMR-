"""Operate the remote MTi reader and local inertial position controller."""

from __future__ import annotations

import argparse
import base64
import getpass
import math
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

try:
    import paramiko
except ImportError:
    print("paramiko is required: python -m pip install paramiko")
    raise SystemExit(1)


class YawMotorSystem:
    def __init__(self, args: argparse.Namespace, password: str) -> None:
        self.args = args
        self.password = password
        self.bridge: subprocess.Popen[str] | None = None
        self.bridge_log: object | None = None
        self.bridge_log_thread: threading.Thread | None = None
        self.reader_ready = False
        self.active_mode: str | None = None
        self.active_motors: tuple[str, ...] = ()

    def remote_powershell(self, script: str) -> str:
        encoded = base64.b64encode(script.encode("utf-16le")).decode("ascii")
        client = paramiko.SSHClient()
        client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
        try:
            client.connect(
                self.args.remote_host,
                username=self.args.remote_user,
                password=self.password,
                timeout=10,
            )
            _, stdout, stderr = client.exec_command(
                f"powershell -NoProfile -EncodedCommand {encoded}", timeout=20
            )
            output = stdout.read().decode("utf-8", errors="replace")
            error = stderr.read().decode("utf-8", errors="replace")
            if error.strip() and not error.lstrip().startswith("#< CLIXML"):
                print("Remote PowerShell returned an error. Check the remote reader log.")
            return output
        finally:
            client.close()

    def stop_remote_reader(self) -> None:
        output = self.remote_powershell(
            """
$readers = Get-CimInstance Win32_Process | Where-Object {
    $_.CommandLine -like '*mti630r_reader.py*'
}
$readers | ForEach-Object {
    Stop-Process -Id $_.ProcessId -ErrorAction SilentlyContinue
}
Write-Output ('STOPPED_READERS=' + @($readers).Count)
"""
        )
        for line in output.splitlines():
            if line.startswith("STOPPED_READERS="):
                print(f"Remote IMU reader stopped: {line.split('=', 1)[1]} process(es).")
        self.reader_ready = False

    def start_remote_reader(self) -> bool:
        self.stop_remote_reader()
        root = self.args.remote_root.replace("'", "''")
        remote_python = self.args.remote_python.replace("'", "''")
        output = self.remote_powershell(
            f"""
$root = '{root}'
$python = '{remote_python}'
$reader = Join-Path $root 'mti630r_reader.py'
$stdout = Join-Path $root 'mti_stream_system.log'
$stderr = Join-Path $root 'mti_stream_system_error.log'
if (-not (Test-Path -LiteralPath $reader)) {{
    Write-Output 'READER_FILE=NOT_FOUND'
    exit
}}
$commandLine = 'cmd.exe /c ""' + $python + '" "' + $reader + '" --rate 100 --stream-rate 100 --tcp-port {self.args.sensor_port} --print-rate 1 > "' + $stdout + '" 2> "' + $stderr + '""'
$result = Invoke-CimMethod -ClassName Win32_Process -MethodName Create -Arguments @{{CommandLine=$commandLine; CurrentDirectory=$root}}
Write-Output ('CREATE_RETURN=' + $result.ReturnValue)
"""
        )
        if "CREATE_RETURN=0" not in output:
            print("Could not start remote IMU reader.")
            return False

        for _ in range(20):
            time.sleep(0.25)
            status = self.remote_powershell(
                f"""
$listener = Get-NetTCPConnection -LocalPort {self.args.sensor_port} -State Listen -ErrorAction SilentlyContinue
if ($listener) {{ Write-Output 'TCP=LISTENING' }}
"""
            )
            if "TCP=LISTENING" in status:
                print(f"Remote IMU reader is listening on TCP {self.args.sensor_port}.")
                self.reader_ready = True
                return True

        print("Remote reader did not open its TCP port.")
        self.stop_remote_reader()
        return False

    def forward_bridge_output(self) -> None:
        bridge = self.bridge
        if bridge is None or bridge.stdout is None:
            return
        for line in bridge.stdout:
            if self.bridge_log is not None:
                self.bridge_log.write(line)
            print(f"BRIDGE> {line.rstrip()}")

    def close_bridge_log(self) -> None:
        if self.bridge_log_thread is not None:
            self.bridge_log_thread.join(timeout=1)
            self.bridge_log_thread = None
        if self.bridge_log is not None:
            self.bridge_log.close()
            self.bridge_log = None

    def start_local_mode(self, mode: str, origin_distance_mm: float | None = None) -> bool:
        if self.bridge is not None and self.bridge.poll() is None:
            if mode == self.active_mode:
                print(f"Mode {mode} is already running.")
                return True
            self.stop_bridge()
        elif self.bridge is not None:
            self.bridge = None
            self.active_mode = None
            self.active_motors = ()
            self.close_bridge_log()

        if not self.reader_ready and not self.start_remote_reader():
            return False

        Path("logs").mkdir(exist_ok=True)
        self.bridge_log = Path("logs/esp32_motor_control.log").open(
            "w", encoding="utf-8", buffering=1
        )
        command = [
            sys.executable,
            "-u",
            "python/esp32_motor_control.py",
            "--mode",
            mode,
            "--imu-ip",
            self.args.remote_host,
            "--imu-port",
            str(self.args.sensor_port),
            "--port",
            self.args.esp_port,
            "--command-period",
            str(self.args.command_period),
            "--follow-speed-dps",
            str(self.args.follow_speed_dps),
        ]
        if mode == "origin":
            command.extend(["--origin-distance-mm", str(origin_distance_mm)])
        if self.args.arm and mode != "display":
            command.extend(["--arm", "--max-angle-step", str(self.args.max_angle_step)])

        flags = getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0)
        self.bridge = subprocess.Popen(
            command,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            encoding="utf-8",
            errors="replace",
            bufsize=1,
            creationflags=flags,
        )
        self.bridge_log_thread = threading.Thread(
            target=self.forward_bridge_output,
            name="imu-position-motor-log",
            daemon=True,
        )
        self.bridge_log_thread.start()
        self.active_mode = mode
        self.active_motors = {
            "display": (),
            "yaw": ("m1",),
            "pitch": ("m2",),
            "all": ("m1", "m2"),
            "origin": ("m1",),
        }[mode]
        time.sleep(1)
        if self.bridge.poll() is not None:
            print("Local mode exited. Read logs/esp32_motor_control.log")
            self.close_bridge_log()
            self.bridge = None
            self.active_mode = None
            self.active_motors = ()
            return False

        state = "ARMED" if self.args.arm and mode != "display" else "DRY RUN/DISPLAY"
        print(f"Local mode {mode} started ({state}).")
        print("Controller log: logs/esp32_motor_control.log")
        return True

    def send_stop_to_esp(self, motors: tuple[str, ...]) -> None:
        if not motors:
            return
        try:
            import serial

            port = serial.Serial()
            port.port = self.args.esp_port
            port.baudrate = 115200
            port.timeout = 0
            port.write_timeout = 1.0
            port.dtr = False
            port.rts = False
            port.open()
            for motor in motors:
                port.write(f"{motor} s\n".encode("ascii"))
            port.flush()
            port.close()
        except Exception as error:
            print(f"Could not send final ESP32 stop command: {error}")

    def stop_bridge(self) -> None:
        if self.bridge is None:
            return
        if self.bridge.poll() is None:
            print(f"Stopping local mode {self.active_mode}...")
            forced = False
            try:
                self.bridge.send_signal(signal.CTRL_BREAK_EVENT)
                self.bridge.wait(timeout=4)
            except subprocess.TimeoutExpired:
                forced = True
                self.bridge.terminate()
                try:
                    self.bridge.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    self.bridge.kill()
                    self.bridge.wait(timeout=2)
            if forced and self.args.arm:
                self.send_stop_to_esp(self.active_motors)
        self.bridge = None
        self.active_mode = None
        self.active_motors = ()
        self.close_bridge_log()

    def start(self) -> None:
        try:
            self.start_local_mode("display")
        except (OSError, paramiko.SSHException) as error:
            print(
                f"Cannot reach remote IMU computer {self.args.remote_host}: {error}. "
                "Check its power, network, IP address, and SSH service."
            )

    def end(self) -> None:
        self.stop_bridge()
        try:
            self.stop_remote_reader()
        except (OSError, paramiko.SSHException) as error:
            print(f"Could not stop remote IMU reader: {error}")
        print("System ended.")

    def status(self) -> None:
        local = self.active_mode if self.bridge and self.bridge.poll() is None else "stopped"
        print(f"Local mode: {local}")
        try:
            output = self.remote_powershell(
                f"""
$listener = Get-NetTCPConnection -LocalPort {self.args.sensor_port} -State Listen -ErrorAction SilentlyContinue
if ($listener) {{ Write-Output 'REMOTE_READER=RUNNING' }} else {{ Write-Output 'REMOTE_READER=STOPPED' }}
"""
            )
            print(output.strip())
            self.reader_ready = "REMOTE_READER=RUNNING" in output
        except (OSError, paramiko.SSHException) as error:
            print(f"Remote IMU reader: unreachable ({error})")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Interactive Xsens reader and motor control modes.")
    parser.add_argument("--remote-host", default="10.127.162.57")
    parser.add_argument("--remote-user", default="pmc64")
    parser.add_argument("--remote-root", default=r"C:\Users\PMC64\Desktop\xsens_mti630r")
    parser.add_argument(
        "--remote-python",
        default=r"C:\Users\PMC64\AppData\Local\Programs\Python\Python39\python.exe",
    )
    parser.add_argument("--sensor-port", type=int, default=5006)
    parser.add_argument("--esp-port", default="COM7")
    parser.add_argument("--max-angle-step", type=float, default=10.0)
    parser.add_argument("--command-period", type=float, default=0.2,
                        help="minimum interval between movement commands in seconds")
    parser.add_argument("--follow-speed-dps", type=int, default=180,
                        help="dual-firmware position speed limit for follow moves (1..180 dps)")
    parser.add_argument("--arm", action="store_true", help="allow the controller to move the motor")
    args = parser.parse_args()
    if not 0 < args.max_angle_step <= 10 or args.command_period <= 0:
        parser.error("maximum angle step must be at most 10 degrees and command period positive")
    if not 1 <= args.follow_speed_dps <= 180:
        parser.error("follow speed must be between 1 and 180 dps")
    if not 1 <= args.sensor_port <= 65535:
        parser.error("invalid port or latency sample interval")
    return args


def main() -> int:
    args = parse_args()
    password = os.environ.get("IMU_SSH_PASSWORD") or getpass.getpass(
        f"SSH password for {args.remote_user}@{args.remote_host}: "
    )
    system = YawMotorSystem(args, password)
    print("Commands: start, yaw_follow, pitch_follow, all_follow, origin_follow <mm>, status, end, quit")
    try:
        while True:
            text = input("system> ").strip().lower().split()
            if not text:
                continue
            command = text[0]
            try:
                if command == "start" and len(text) == 1:
                    system.start()
                elif command == "yaw_follow" and len(text) == 1:
                    system.start_local_mode("yaw")
                elif command == "pitch_follow" and len(text) == 1:
                    system.start_local_mode("pitch")
                elif command == "all_follow" and len(text) == 1:
                    system.start_local_mode("all")
                elif command == "origin_follow" and len(text) == 2:
                    try:
                        distance_mm = float(text[1])
                    except ValueError:
                        print("Usage: origin_follow <positive distance in mm>")
                        continue
                    if not math.isfinite(distance_mm) or distance_mm <= 0:
                        print("Origin distance must be a positive number of millimeters.")
                        continue
                    system.start_local_mode("origin", distance_mm)
                elif command == "status" and len(text) == 1:
                    system.status()
                elif command == "end" and len(text) == 1:
                    system.end()
                elif command in {"quit", "exit"} and len(text) == 1:
                    system.end()
                    return 0
                else:
                    print("Commands: start, yaw_follow, pitch_follow, all_follow, origin_follow <mm>, status, end, quit")
            except (OSError, paramiko.SSHException) as error:
                print(f"Could not start requested mode: {error}")
    except KeyboardInterrupt:
        print()
        system.end()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
