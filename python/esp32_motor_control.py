"""Control the MF4015V2 through the XIAO ESP32-S3 serial interface."""

from __future__ import annotations

import argparse
import json
import math
import socket
import sys
import threading
import time

from xsens.inertial_position import (
    SAMPLE_TIME_FINE_HZ,
    enu_to_startup_xy,
    integrate_xy,
    sample_interval,
)

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    print("pyserial is required: python -m pip install pyserial")
    raise SystemExit(1)


MIN_SPEED_DPS = 0
MAX_SPEED_DPS = 360
MIN_ANGLE_DEG = 0
MAX_ANGLE_DEG = 360
FOLLOW_POSITION_SPEED_DPS = 180
POSITION_ANGLE_LSB_DEG = 0.01
MAX_POSITION_STEP_DEG = 10.0
MAX_FOLLOW_SPEED_LIMIT_DPS = 180
ORIGIN_DIRECTION_MIN_RANGE_M = 0.01


def wrap_degrees(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0


def counter_rotation_delta(current: float, previous: float, axis: str) -> float:
    delta = current - previous
    if axis == "yaw":
        delta = wrap_degrees(delta)
    return -delta


def motor_target_angle(position_x: float, position_y: float, origin_distance: float,
                       chassis_yaw_delta: float) -> float:
    """Return the yaw-follow target for displacement from the startup position."""
    bearing = math.degrees(math.atan2(-position_y, origin_distance - position_x))
    return wrap_degrees(bearing - chassis_yaw_delta)


def segment_approaches_origin(previous_position: tuple[float, float],
                              current_position: tuple[float, float],
                              origin_distance: float) -> bool:
    """Detect if one position update crosses the undefined near-origin bearing zone."""
    x0, y0 = previous_position
    dx = current_position[0] - x0
    dy = current_position[1] - y0
    length_squared = dx * dx + dy * dy
    if length_squared == 0.0:
        closest_x, closest_y = x0, y0
    else:
        along = ((origin_distance - x0) * dx - y0 * dy) / length_squared
        along = max(0.0, min(1.0, along))
        closest_x = x0 + along * dx
        closest_y = y0 + along * dy
    return math.hypot(origin_distance - closest_x, closest_y) <= ORIGIN_DIRECTION_MIN_RANGE_M


def quantize_angle_increment(angle_degrees: float) -> float:
    """Round a relative motor increment to the firmware's 0.01-degree unit."""
    units = math.floor(abs(angle_degrees) / POSITION_ANGLE_LSB_DEG + 0.5)
    return math.copysign(units * POSITION_ANGLE_LSB_DEG, angle_degrees)


def bounded_position_step(pending: float, max_angle_step: float,
                          speed_dps: int, command_period: float) -> float:
    """Quantize and cap one step by its requested, speed, and hard angle limits."""
    limit = min(
        MAX_POSITION_STEP_DEG,
        max_angle_step,
        speed_dps * command_period,
    )
    limit = math.floor(limit / POSITION_ANGLE_LSB_DEG + 1e-9) * POSITION_ANGLE_LSB_DEG
    if limit <= 0:
        return 0.0
    step = quantize_angle_increment(max(-limit, min(limit, pending)))
    if abs(step) > limit:
        step = math.copysign(limit, step)
    return step


def read_imu_line(line: bytes) -> dict | None:
    try:
        packet = json.loads(line.decode("utf-8"))
        required = (
            "time_s", "acc_x", "acc_y", "acc_z", "roll", "pitch", "yaw",
            "q_w", "q_x", "q_y", "q_z",
        )
        values = {key: float(packet[key]) for key in required}
        if not all(math.isfinite(value) for value in values.values()):
            return None
        for key in ("free_acc_x", "free_acc_y", "free_acc_z"):
            if key in packet:
                values[key] = float(packet[key])
                if not math.isfinite(values[key]):
                    return None
        for key in (
            "stream_version", "host_read_ns", "packet_counter",
            "sample_time_fine", "packet_counter_rate_hz", "device_clock_hz",
            "reader_queue_drops",
        ):
            if key in packet:
                values[key] = int(packet[key])
        if "free_acc_frame" in packet:
            values["free_acc_frame"] = str(packet["free_acc_frame"])
        return values
    except (UnicodeDecodeError, json.JSONDecodeError, KeyError, TypeError, ValueError, OverflowError):
        return None


def run_origin_follow(args: argparse.Namespace) -> int:
    """Use Xsens free acceleration and device time to point at a fixed origin."""
    try:
        sensor = socket.create_connection((args.imu_ip, args.imu_port), timeout=5)
        sensor.settimeout(0.05)
    except OSError as error:
        print(f"Cannot connect to IMU TCP {args.imu_ip}:{args.imu_port}: {error}")
        return 1

    try:
        port = open_armed_serial(args)
    except serial.SerialException as error:
        sensor.close()
        print(f"Cannot open {args.port}: {error}")
        return 1
    if port is not None and not verify_dual_motor_ready(port, args.motor):
        sensor.close()
        port.close()
        print("Dual-motor firmware/CAN preflight failed; no movement command was sent.")
        return 1

    print(f"IMU TCP connected: {args.imu_ip}:{args.imu_port}")
    print(f"Origin is {args.origin_distance_mm:.1f} mm along initial +X; motor={args.motor}")
    print("Keep the MCU still during free-acceleration bias calibration.")
    print(
        "Coordinate assumption: free_acc is expected to be local-earth ENU; "
        "the reader label is not a sensor setting readback."
    )
    print("Mode: ARMED" if args.arm else "Mode: DRY RUN (no motor commands will be sent)")
    print(
        f"Origin-follow uses free_acc + SampleTimeFine; deadband={args.angle_deadband:.2f} deg, "
        f"max step={MAX_POSITION_STEP_DEG:.1f} deg, speed limit={args.follow_speed_dps} dps."
    )

    buf = b""
    calibration: list[tuple[float, float, float]] = []
    calibration_started = time.monotonic()
    free_acc_bias = None
    initial_yaw = None
    previous_time_fine = None
    previous_acceleration = None
    last_sample_at = time.monotonic()
    last_reader_queue_drops = None
    previous_packet_counter = None
    duplicate_packet_count = 0
    velocity_x = velocity_y = 0.0
    position_x = position_y = 0.0
    previous_position = (0.0, 0.0)
    last_target = 0.0
    last_command_at = 0.0
    last_report_at = 0.0
    last_sequence = time.monotonic_ns() & 0xFFFFFFFF

    try:
        while True:
            try:
                chunk = sensor.recv(4096)
            except socket.timeout:
                if last_sample_at is not None and time.monotonic() - last_sample_at > 0.15:
                    print("Xsens stream stalled for over 150 ms; stopping origin-follow.")
                    break
                continue
            if not chunk:
                print("IMU TCP stream closed.")
                break
            buf += chunk
            if len(buf) > 1_000_000:
                print("IMU TCP line buffer exceeded 1 MB; stopping origin-follow.")
                break
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                sample = read_imu_line(raw)
                if sample is None:
                    print("Invalid Xsens sample; stopping origin-follow before another command.")
                    return 1
                required_position_fields = (
                    "free_acc_x", "free_acc_y", "free_acc_z", "stream_version",
                    "packet_counter", "sample_time_fine", "packet_counter_rate_hz",
                    "device_clock_hz", "free_acc_frame", "reader_queue_drops",
                )
                if (sample.get("stream_version") != 1
                        or any(key not in sample for key in required_position_fields)
                        or not 0 <= sample["packet_counter"] <= 0xFFFF
                        or not 0 <= sample["sample_time_fine"] <= 0xFFFFFFFF
                        or not 1 <= sample["packet_counter_rate_hz"] <= 400
                        or sample["device_clock_hz"] != SAMPLE_TIME_FINE_HZ
                        or sample["free_acc_frame"] != "local_earth_default_ENU"
                        or sample["reader_queue_drops"] < 0):
                    print("Xsens stream lacks valid free_acc/device-clock fields; stopping origin-follow.")
                    return 1
                current_reader_drops = sample["reader_queue_drops"]
                if (last_reader_queue_drops is not None
                        and current_reader_drops != last_reader_queue_drops):
                    print("Xsens reader dropped packets; stopping origin-follow before stale motion commands.")
                    return 1
                last_reader_queue_drops = current_reader_drops
                current_packet_counter = sample["packet_counter"]
                if previous_packet_counter is not None:
                    counter_delta = (current_packet_counter - previous_packet_counter) & 0xFFFF
                    if counter_delta == 0:
                        duplicate_packet_count += 1
                        if duplicate_packet_count >= 5:
                            print("Xsens repeated the same packet counter 5 times; stopping stale input.")
                            return 1
                        last_sample_at = time.monotonic()
                        continue
                    duplicate_packet_count = 0
                    if counter_delta > 1 and counter_delta < 0x8000:
                        print(
                            f"Xsens skipped {counter_delta - 1} packet(s); "
                            "continuing with the measured SampleTimeFine interval."
                        )
                    elif counter_delta >= 0x8000:
                        print(
                            "Xsens packet counter moved backward/reset; "
                            "continuing only if SampleTimeFine remains valid."
                        )
                previous_packet_counter = current_packet_counter
                last_sample_at = time.monotonic()
                if initial_yaw is None:
                    initial_yaw = math.radians(sample["yaw"])
                    last_target = motor_target_angle(
                        position_x,
                        position_y,
                        args.origin_distance_mm / 1000.0,
                        0.0,
                    )
                    print(
                        f"Startup target reference={last_target:+.2f} deg; "
                        "motor must already face the origin."
                    )
                accel_local = enu_to_startup_xy(
                    (sample["free_acc_x"], sample["free_acc_y"], sample["free_acc_z"]),
                    initial_yaw,
                )

                if free_acc_bias is None:
                    if previous_time_fine is not None:
                        try:
                            sample_interval(sample["sample_time_fine"], previous_time_fine)
                        except ValueError as error:
                            print(f"Invalid Xsens device-clock interval during calibration: {error}")
                            return 1
                    calibration.append(accel_local)
                    previous_time_fine = sample["sample_time_fine"]
                    if time.monotonic() - calibration_started < args.calibration_seconds:
                        continue
                    free_acc_bias = tuple(
                        sum(row[i] for row in calibration) / len(calibration)
                        for i in range(3)
                    )
                    previous_acceleration = (
                        accel_local[0] - free_acc_bias[0],
                        accel_local[1] - free_acc_bias[1],
                    )
                    print(
                        "Calibration complete; startup-frame free-acceleration bias: "
                        f"({free_acc_bias[0]:.4f}, {free_acc_bias[1]:.4f}, "
                        f"{free_acc_bias[2]:.4f}) m/s^2"
                    )
                    continue

                try:
                    dt = sample_interval(sample["sample_time_fine"], previous_time_fine)
                except ValueError as error:
                    print(f"Invalid Xsens device-clock interval: {error}; stopping origin-follow.")
                    return 1
                previous_time_fine = sample["sample_time_fine"]
                ax = accel_local[0] - free_acc_bias[0]
                ay = accel_local[1] - free_acc_bias[1]
                if abs(ax) < args.accel_deadband:
                    ax = 0.0
                if abs(ay) < args.accel_deadband:
                    ay = 0.0
                if previous_acceleration is None:
                    previous_acceleration = (ax, ay)
                (position_x, position_y), (velocity_x, velocity_y) = integrate_xy(
                    (position_x, position_y),
                    (velocity_x, velocity_y),
                    previous_acceleration,
                    (ax, ay),
                    dt,
                )
                previous_acceleration = (ax, ay)
                if not all(math.isfinite(value) for value in (
                    position_x, position_y, velocity_x, velocity_y,
                )):
                    print("Non-finite inertial position estimate; stopping origin-follow.")
                    return 1

                origin_x = args.origin_distance_mm / 1000.0
                current_position = (position_x, position_y)
                if segment_approaches_origin(previous_position, current_position, origin_x):
                    print(
                        "Estimated path entered the 10 mm origin-direction singularity zone; "
                        "stopping before sending another motor command."
                    )
                    return 1
                previous_position = current_position
                chassis_yaw_delta = wrap_degrees(
                    sample["yaw"] - math.degrees(initial_yaw)
                )
                target = motor_target_angle(
                    position_x, position_y, origin_x, chassis_yaw_delta
                )
                delta = wrap_degrees(target - last_target)
                now = time.monotonic()
                if abs(delta) >= args.angle_deadband and now - last_command_at >= args.command_period:
                    step = bounded_position_step(
                        delta,
                        args.max_angle_step,
                        args.follow_speed_dps,
                        args.command_period,
                    )
                    if step != 0.0:
                        last_sequence += 1
                        last_command_at = now
                        if not send_position_step(
                            port, args.motor, step, last_sequence,
                            args.follow_speed_dps,
                        ):
                            print(f"Unconfirmed target delta: {step:+.3f} deg")
                            raise RuntimeError(
                                f"No confirmed CAN TX for sequence {last_sequence}; "
                                "not retrying an ambiguous relative move; origin-follow is stopping."
                            )
                        last_target = wrap_degrees(last_target + step)

                if now - last_report_at >= 0.5:
                    print(
                        f"estimate: x={position_x * 1000:+.1f} mm y={position_y * 1000:+.1f} mm "
                        f"v=({velocity_x:+.3f},{velocity_y:+.3f}) m/s "
                        f"target={target:+.2f} deg pending={delta:+.3f} deg "
                        f"command_count={last_sequence}"
                    )
                    last_report_at = now
    except KeyboardInterrupt:
        print("\nStopped by user.")
    except RuntimeError as error:
        print(error)
    finally:
        if port is not None:
            try:
                port.write(f"{args.motor} s\n".encode("ascii"))
                port.flush()
            except serial.SerialException:
                pass
            port.close()
        sensor.close()
    return 0


def open_imu_stream(args: argparse.Namespace):
    sensor = socket.create_connection((args.imu_ip, args.imu_port), timeout=5)
    sensor.settimeout(1.0)
    return sensor


def open_armed_serial(args: argparse.Namespace):
    if not args.arm:
        return None
    port = serial.Serial()
    port.port = args.port
    port.baudrate = args.baud
    port.timeout = 0.1
    port.write_timeout = 1.0
    port.dtr = False
    port.rts = False
    port.open()
    port.reset_input_buffer()
    return port


def verify_dual_motor_ready(port: serial.Serial, motor: str,
                            timeout: float = 2.5) -> bool:
    """Require a read-only motor-state reply before allowing dual-format moves."""
    try:
        port.reset_input_buffer()
        port.write(f"{motor} r\n".encode("ascii"))
        port.flush()
    except serial.SerialException as error:
        print(f"Could not send {motor} read-only preflight: {error}")
        return False
    print(f"Preflight: {motor} r (read-only motor state)")
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            raw = port.readline()
        except serial.SerialException as error:
            print(f"Could not read {motor} preflight response: {error}")
            return False
        if not raw:
            continue
        response = raw.decode("utf-8", errors="replace").rstrip()
        print(f"ESP32> {response}")
        if "Select a motor with m1 or m2." in response or "Invalid command" in response:
            return False
        if "RX id=0x141" in response and "data=9A" in response:
            print(f"{motor} dual-firmware/CAN preflight: PASS")
            return True
        if "no CAN ACK" in response or "TX queue failed" in response:
            return False
    return False


def send_position_step(port, motor: str, delta: float, sequence: int,
                       max_speed_dps: int = FOLLOW_POSITION_SPEED_DPS,
                       timeout: float = 8.0) -> bool:
    """Send one relative move and wait for its matching firmware position reply."""
    command = f"{motor} n {delta:.3f} {max_speed_dps} {sequence} 0 0"
    if port is None:
        print(f"MOTOR> {command} (dry run)")
        return True

    try:
        port.write((command + "\n").encode("ascii"))
        port.flush()
    except serial.SerialException as error:
        print(f"ESP32 serial write failed for sequence {sequence}: {error}")
        return False
    print(f"MOTOR> {command}")
    deadline = time.monotonic() + timeout
    failure_detail_deadline = None
    while time.monotonic() < deadline:
        try:
            line = port.readline()
        except serial.SerialException as error:
            print(f"ESP32 serial read failed for sequence {sequence}: {error}")
            return False
        if not line:
            if (failure_detail_deadline is not None
                    and time.monotonic() >= failure_detail_deadline):
                return False
            continue
        response = line.decode("utf-8", errors="replace").rstrip()
        print(f"ESP32> {response}")
        if response.startswith("LAT,"):
            fields = response.split(",", 2)
            if len(fields) >= 2 and fields[1].isdigit() and int(fields[1]) == sequence:
                return True
        if any(
            marker in response
            for marker in (
                "position TX failed",
                "position TX queue failed",
                "Position command cancelled",
                "position command got CAN ACK but no 0xA4 motor reply",
                "Increment TX failed",
                "Increment command failed",
            )
        ):
            failure_detail_deadline = min(deadline, time.monotonic() + 0.3)
            continue
        if failure_detail_deadline is not None and "TWAI state=" in response:
            return False
    return False


def run_display(args: argparse.Namespace) -> int:
    try:
        sensor = open_imu_stream(args)
    except OSError as error:
        print(f"Cannot connect to IMU TCP {args.imu_ip}:{args.imu_port}: {error}")
        return 1

    print(f"Reading MTi data from {args.imu_ip}:{args.imu_port}; display only, motors untouched.")
    buffer = b""
    last_print = 0.0
    try:
        while True:
            try:
                data = sensor.recv(4096)
            except socket.timeout:
                continue
            if not data:
                print("IMU TCP stream closed.")
                break
            buffer += data
            while b"\n" in buffer:
                raw, buffer = buffer.split(b"\n", 1)
                sample = read_imu_line(raw)
                if sample is None:
                    continue
                now = time.monotonic()
                if now - last_print >= 0.5:
                    print(
                        f"IMU acc[m/s^2]=({sample['acc_x']:+.3f}, {sample['acc_y']:+.3f}, "
                        f"{sample['acc_z']:+.3f}) RPY[deg]=({sample.get('roll', 0):+.2f}, "
                        f"{sample.get('pitch', 0):+.2f}, {sample['yaw']:+.2f})"
                    )
                    last_print = now
    except KeyboardInterrupt:
        print("\nStopped display.")
    finally:
        sensor.close()
    return 0


def run_angle_follow(args: argparse.Namespace) -> int:
    axes = {
        "yaw": (("m1", "yaw"),),
        "pitch": (("m2", "pitch"),),
        "all": (("m1", "yaw"), ("m2", "pitch")),
    }[args.mode]
    try:
        sensor = open_imu_stream(args)
    except OSError as error:
        print(f"Cannot connect to IMU TCP {args.imu_ip}:{args.imu_port}: {error}")
        return 1

    try:
        port = open_armed_serial(args)
    except serial.SerialException as error:
        sensor.close()
        print(f"Cannot open {args.port}: {error}")
        return 1

    for motor, _ in axes:
        if port is not None and not verify_dual_motor_ready(port, motor):
            sensor.close()
            port.close()
            print("Dual-motor firmware/CAN preflight failed; no movement command was sent.")
            return 1

    motor_names = ", ".join(f"{motor} counter-rotates {axis}" for motor, axis in axes)
    mode_label = "ARMED" if args.arm else "DRY RUN"
    print(f"Angle follow ({mode_label}): {motor_names}")
    previous: dict[str, float] = {}
    pending = {motor: 0.0 for motor, _ in axes}
    last_command_at = 0.0
    next_axis = 0
    last_report = 0.0
    sequence = time.monotonic_ns() & 0xFFFFFFFF
    buffer = b""
    try:
        while True:
            try:
                data = sensor.recv(4096)
            except socket.timeout:
                continue
            if not data:
                print("IMU TCP stream closed.")
                break
            buffer += data
            while b"\n" in buffer:
                raw, buffer = buffer.split(b"\n", 1)
                sample = read_imu_line(raw)
                if sample is None:
                    continue
                now = time.monotonic()
                for motor, axis in axes:
                    angle = sample[axis]
                    if axis not in previous:
                        previous[axis] = angle
                        print(f"{axis} baseline={angle:.2f} deg; {motor} starts from current position.")
                        continue
                    delta = counter_rotation_delta(angle, previous[axis], axis)
                    previous[axis] = angle
                    pending[motor] += delta

                if now - last_command_at >= args.command_period:
                    for offset in range(len(axes)):
                        index = (next_axis + offset) % len(axes)
                        motor, _ = axes[index]
                        if abs(pending[motor]) < args.angle_deadband:
                            continue
                        step = bounded_position_step(
                            pending[motor],
                            args.max_angle_step,
                            args.follow_speed_dps,
                            args.command_period * len(axes),
                        )
                        if step == 0.0:
                            continue
                        sequence += 1
                        last_command_at = now
                        if not send_position_step(
                            port, motor, step, sequence, args.follow_speed_dps
                        ):
                            print(
                                "Unconfirmed accumulated angle: "
                                + ", ".join(
                                    f"{name}={pending[name]:+.3f}deg" for name, _ in axes
                                )
                            )
                            raise RuntimeError(
                                f"No confirmed motor acceptance for sequence {sequence}; "
                                "not retrying an ambiguous move; follow mode is stopping."
                            )
                        pending[motor] -= step
                        next_axis = (index + 1) % len(axes)
                        break

                if now - last_report >= 0.5:
                    print(
                        f"tracking yaw={sample['yaw']:+.2f} pitch={sample['pitch']:+.2f} deg "
                        + " ".join(f"{motor}_pending={pending[motor]:+.2f}deg" for motor, _ in axes)
                    )
                    last_report = now
    except KeyboardInterrupt:
        print("\nStopped angle follow.")
    except RuntimeError as error:
        print(error)
    finally:
        if port is not None:
            for motor, _ in axes:
                try:
                    port.write(f"{motor} s\n".encode("ascii"))
                except serial.SerialException:
                    pass
            port.close()
        sensor.close()
    return 0


def normalize_command(text: str) -> str:
    parts = text.strip().lower().split()
    if parts in (["r"], ["s"]):
        return parts[0]

    if len(parts) == 2 and parts[0] == "m":
        try:
            speed = int(parts[1])
        except ValueError as error:
            raise ValueError("Speed must be an integer from 0 to 360.") from error

        if not MIN_SPEED_DPS <= speed <= MAX_SPEED_DPS:
            raise ValueError("Speed must be an integer from 0 to 360.")
        return f"m {speed}"

    if len(parts) == 3 and parts[0] == "n":
        try:
            angle = int(parts[1])
            speed = int(parts[2])
        except ValueError as error:
            raise ValueError("Angle and speed must be integers.") from error

        if not MIN_ANGLE_DEG <= angle <= MAX_ANGLE_DEG:
            raise ValueError("Angle must be an integer from 0 to 360 degrees.")
        if not MIN_SPEED_DPS <= speed <= MAX_SPEED_DPS:
            raise ValueError("Speed must be an integer from 0 to 360 dps.")
        if angle > 0 and speed == 0:
            raise ValueError("Speed must be greater than 0 when angle is not 0.")
        return f"n {angle} {speed}"

    raise ValueError("Use r, m <0..360>, n <0..360> <0..360>, or s.")


def print_ports() -> None:
    ports = list(list_ports.comports())
    if not ports:
        print("No serial ports found.")
        return

    for port in ports:
        print(f"{port.device}: {port.description}")


def read_serial(port: serial.Serial, stop_event: threading.Event) -> None:
    while not stop_event.is_set():
        try:
            line = port.readline()
        except serial.SerialException as error:
            if not stop_event.is_set():
                print(f"\nSerial read failed: {error}")
            return

        if line:
            print(f"ESP32> {line.decode('utf-8', errors='replace').rstrip()}")


def send_command(port: serial.Serial, command: str) -> None:
    port.write((command + "\n").encode("ascii"))
    port.flush()
    print(f"PC   > {command}")


def execute_command(port: serial.Serial, command: str) -> None:
    parts = command.split()
    if parts[0] != "n":
        send_command(port, command)
        return

    angle = int(parts[1])
    speed = int(parts[2])
    if angle == 0:
        send_command(port, "m 0")
        return

    duration = angle / speed
    print(
        f"Timed move: {angle} degrees at {speed} dps "
        f"for {duration:.3f} seconds."
    )
    print("Press Ctrl+C for emergency stop.")
    send_command(port, f"m {speed}")
    time.sleep(duration)
    send_command(port, "m 0")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Send r, m <0..360>, n <angle> <speed>, and s commands to the "
            "ESP32 motor controller."
        )
    )
    parser.add_argument("--port", default="COM7", help="ESP32 serial port (default: COM7)")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate")
    parser.add_argument("--list-ports", action="store_true", help="List serial ports and exit")
    parser.add_argument(
        "--mode",
        choices=("manual", "display", "yaw", "pitch", "all", "origin"),
        default="manual",
        help="display-only, angle-follow, or origin-follow mode",
    )
    parser.add_argument("--follow-origin", action="store_true", help="estimate planar displacement from MTi acceleration and point the motor at a fixed origin")
    parser.add_argument("--imu-ip", default="10.127.162.57", help="MTi reader TCP server address")
    parser.add_argument("--imu-port", type=int, default=5006, help="MTi reader TCP server port")
    parser.add_argument("--origin-distance-mm", type=float, default=200.0, help="initial origin distance along +X")
    parser.add_argument("--motor", choices=("m1", "m2"), default="m1", help="ESP32 motor channel")
    parser.add_argument("--calibration-seconds", type=float, default=2.0, help="keep IMU still during this startup calibration")
    parser.add_argument("--accel-deadband", type=float, default=0.0, help="optional free-acceleration noise deadband in m/s^2")
    parser.add_argument("--angle-deadband", type=float, default=0.01, help="minimum accumulated angle required before sending a motor command")
    parser.add_argument("--command-period", type=float, default=0.2, help="minimum interval between movement commands in seconds")
    parser.add_argument("--max-angle-step", type=float, default=MAX_POSITION_STEP_DEG, help="maximum relative motor move per command (hard limit 10 degrees)")
    parser.add_argument(
        "--follow-speed-dps", type=int, default=FOLLOW_POSITION_SPEED_DPS,
        help="dual-firmware position speed limit for follow moves (1..180 dps)",
    )
    parser.add_argument("--arm", action="store_true", help="send motor commands; otherwise print estimates only")
    parser.add_argument("--command", help="Send one command and exit, for example: --command r")
    parser.add_argument(
        "--wait",
        type=float,
        default=1.5,
        help="Seconds to read replies in one-command mode (default: 1.5)",
    )
    args = parser.parse_args()
    if not math.isfinite(args.command_period) or args.command_period <= 0:
        parser.error("command period must be positive")
    if (not math.isfinite(args.max_angle_step)
            or not 0 < args.max_angle_step <= MAX_POSITION_STEP_DEG):
        parser.error("--max-angle-step must be greater than 0 and at most 10 degrees")
    if not 1 <= args.follow_speed_dps <= MAX_FOLLOW_SPEED_LIMIT_DPS:
        parser.error("--follow-speed-dps must be between 1 and 180")
    if args.mode == "origin" or args.follow_origin:
        if not 1 <= args.imu_port <= 65535:
            parser.error("--imu-port must be between 1 and 65535")
        if not math.isfinite(args.origin_distance_mm) or args.origin_distance_mm <= 0:
            parser.error("--origin-distance-mm must be positive")
        if not math.isfinite(args.calibration_seconds) or args.calibration_seconds <= 0:
            parser.error("--calibration-seconds must be positive")
        if (not math.isfinite(args.accel_deadband) or args.accel_deadband < 0
                or not math.isfinite(args.angle_deadband) or args.angle_deadband < 0):
            parser.error("deadbands cannot be negative")
    return args


def main() -> int:
    args = parse_args()
    if args.list_ports:
        print_ports()
        return 0
    if args.mode == "display":
        return run_display(args)
    if args.mode in {"yaw", "pitch", "all"}:
        return run_angle_follow(args)
    if args.mode == "origin" or args.follow_origin:
        return run_origin_follow(args)

    one_command = None
    if args.command is not None:
        try:
            one_command = normalize_command(args.command)
        except ValueError as error:
            print(f"Invalid command: {error}")
            return 2

    try:
        port = serial.Serial()
        port.port = args.port
        port.baudrate = args.baud
        port.timeout = 0.1
        port.write_timeout = 1.0
        # Avoid toggling the XIAO ESP32-S3 reset/boot control lines.
        port.dtr = False
        port.rts = False
        port.open()
    except serial.SerialException as error:
        print(f"Cannot open {args.port}: {error}")
        return 1

    stop_event = threading.Event()
    reader = threading.Thread(target=read_serial, args=(port, stop_event), daemon=True)
    reader.start()

    try:
        time.sleep(1.2)
        print(f"Connected to {args.port} at {args.baud} baud.")

        if one_command is not None:
            execute_command(port, one_command)
            time.sleep(max(0.0, args.wait))
            return 0

        print("Commands: r | m <0..360> | n <0..360> <0..360> | s | q")
        while True:
            try:
                text = input("motor> ").strip()
            except EOFError:
                break

            if text.lower() in {"q", "quit", "exit"}:
                break
            if not text:
                continue

            try:
                command = normalize_command(text)
            except ValueError as error:
                print(f"Invalid command: {error}")
                continue

            execute_command(port, command)
    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        try:
            send_command(port, "s")
            time.sleep(0.3)
        except serial.SerialException:
            pass
        stop_event.set()
        reader.join(timeout=0.5)
        port.close()
        print("Serial port closed.")

    return 0


if __name__ == "__main__":
    sys.exit(main())
