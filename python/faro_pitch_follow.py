"""Follow FARO elevation with the pitch motor (m2 / MF4015V2).

The FARO adapter sends NDJSON to TCP 5010; the remote Xsens reader is
started over SSH and forwarded to this computer. The ESP32 must run
dual_mf5015v2_sample.ino because this controller uses m2 p/n/s.

At startup the motor is assumed to point at the tracker. There is no
automatic alignment move. Tracker zenith is measured from +Z, so the
elevation from the SMR back toward the tracker is zenith - 90 degrees.
The Xsens is fixed to the motor base; increasing base pitch therefore
requires an equal negative motor correction. Both frames and the m2
positive direction must be checked on the actual mechanism before arming.
"""

from __future__ import annotations

import argparse
import json
import math
import selectors
import socket
import time
from collections.abc import Callable

import faro_yaw_follow as shared


SENSOR_IP = shared.SENSOR_IP
SENSOR_PORT = shared.SENSOR_PORT
REMOTE_USER = shared.REMOTE_USER
REMOTE_ROOT = shared.REMOTE_ROOT
REMOTE_PYTHON = shared.REMOTE_PYTHON
ESP32_PORT = shared.ESP32_PORT
FARO_BIND_HOST = shared.FARO_BIND_HOST
FARO_BIND_PORT = shared.FARO_BIND_PORT
SPEED_DPS = 180
MAX_STEP_DEG = 30.0
ANGLE_DEADBAND_DEG = 0.5
SETTLE_TOLERANCE_DEG = 0.75
REVERSE_MOTION_THRESHOLD_DEG = 0.5
FEEDBACK_PERIOD_S = 0.01
MAX_FEEDBACK_MISSES = 5
MAX_SAMPLE_AGE_MS = 250.0
MAX_ARRIVAL_SKEW_MS = 20.0
MAX_SOURCE_SKEW_MS = 100.0
MAX_PITCH_DEG = 30.0
MAX_PITCH_TRAVEL_DEG = 30.0
IMU_PITCH_NOISE_DEG = 0.01
MAX_PAIR_CHANGE_DEG = 45.0
MOVE_SETTLE_TIMEOUT_S = 2.0
CLOCK_SYNC_PERIOD_S = 60.0
# Set both from the measured multi-turn encoder limits before using --arm.
M2_MIN_POSITION_DEG = None
M2_MAX_POSITION_DEG = None


def desired_motor_pitch(zenith_deg: float, base_pitch_deg: float) -> float:
    """Return joint pitch (degrees) needed to point from SMR to tracker."""
    return zenith_deg - 90.0 - base_pitch_deg


def filter_pitch_step(
    previous_raw_pitch: float | None, accepted_pitch: float | None,
    current_raw_pitch: float | None,
) -> tuple[float | None, float | None]:
    """Discard small steps; resume after invalid data without a catch-up jump."""
    if current_raw_pitch is None:
        return None, accepted_pitch
    if previous_raw_pitch is None:
        return current_raw_pitch, current_raw_pitch if accepted_pitch is None else accepted_pitch
    step = current_raw_pitch - previous_raw_pitch
    if abs(step) + 1e-9 >= IMU_PITCH_NOISE_DEG:
        accepted_pitch += step
    return current_raw_pitch, accepted_pitch


def parse_imu_pitch_line(line: bytes) -> dict[str, float | int] | None:
    if shared.parse_imu_line(line) is None:
        return None
    try:
        packet = json.loads(line.decode("utf-8"))
        pitch = float(packet["pitch"])
        if not math.isfinite(pitch) or abs(pitch) > MAX_PITCH_DEG:
            return None
        return {"pitch_deg": pitch, "source_time_ns": int(packet["host_read_ns"])}
    except (UnicodeDecodeError, json.JSONDecodeError, KeyError, TypeError, ValueError, OverflowError):
        return None


def parse_m2_position(response: str) -> float | None:
    prefix = "POS_CDEG,m2,"
    if not response.startswith(prefix):
        return None
    try:
        return int(response[len(prefix):]) / 100.0
    except ValueError:
        return None


def read_m2_position(port, timeout_s: float = 2.5) -> float | None:
    port.write(b"m2 p\n")
    port.flush()
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        raw = port.readline()
        if not raw:
            continue
        response = raw.decode("utf-8", errors="replace").rstrip()
        print(f"ESP32> {response}")
        position = parse_m2_position(response)
        if position is not None:
            return position
        if response == "m2 Motor position read failed":
            return None
    raise TimeoutError("m2 position response did not finish; serial transaction is unsynchronized.")


def send_m2_increment(port, step_deg: float, sequence: int, imu_ns: int) -> bool | None:
    command = f"m2 n {step_deg:.3f} {SPEED_DPS} {sequence} {imu_ns} {time.time_ns()}"
    print(f"MOTOR> {command}" + (" (dry run)" if port is None else ""))
    if port is None:
        return True
    port.write((command + "\n").encode("ascii"))
    port.flush()
    # The first increment may include an idempotent 0x88 restore transaction.
    deadline = time.monotonic() + 4.5
    while time.monotonic() < deadline:
        raw = port.readline()
        if not raw:
            continue
        response = raw.decode("utf-8", errors="replace").rstrip()
        print(f"ESP32> {response}")
        fields = response.split(",", 2)
        if len(fields) > 1 and fields[0] == "LAT" and fields[1] == str(sequence):
            return True
        if shared.is_position_command_failure(response) or response.startswith("Use:"):
            return False
    return None


def send_m2_stop(port, timeout_s: float = 5.0) -> bool:
    port.write(b"m2 s\n")
    port.flush()
    print("MOTOR> m2 s")
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        raw = port.readline()
        if not raw:
            continue
        response = raw.decode("utf-8", errors="replace").rstrip()
        print(f"ESP32> {response}")
        if response.startswith((
            "MF4015V2 RX id=0x141 dlc=8 data=81 ",
            "MF4015V2 RX id=0x241 dlc=8 data=81 ",
        )):
            return True
        if ("MF4015V2 TX failed" in response or "MF4015V2 TX queue failed" in response
                or "MF4015V2 RX timeout" in response):
            return False
    return False


def synchronize_remote_clock(session: shared.RemoteSensorSession) -> tuple[int, int]:
    python_path = REMOTE_PYTHON.replace("'", "''")
    command = f"& '{python_path}' -c \"import time; print(time.time_ns())\""
    probes = []
    for _ in range(3):
        start_ns = time.time_ns()
        output, error, status = shared.remote_powershell(session.ssh_client, command)
        end_ns = time.time_ns()
        try:
            remote_ns = int(output.strip())
        except ValueError as exc:
            raise RuntimeError(f"Cannot synchronize remote IMU clock: {output} {error}") from exc
        if status != 0:
            raise RuntimeError(f"Remote IMU clock probe failed: {error}")
        probes.append((end_ns - start_ns, (start_ns + end_ns) // 2 - remote_ns))
    rtt_ns, offset_ns = min(probes)
    if rtt_ns > MAX_SAMPLE_AGE_MS * 1_000_000:
        raise RuntimeError("SSH clock uncertainty exceeds the allowed IMU sample age.")
    return offset_ns, rtt_ns // 2


def drain_latest(
    channel, buffer: bytearray, stream: str,
    on_imu_sample: Callable[[dict | None], None] | None = None,
):
    latest = None
    received_at = None
    while True:
        try:
            data = channel.recv(65536)
        except BlockingIOError:
            break
        if not data:
            raise ConnectionError(f"{stream} stream disconnected.")
        buffer.extend(data)
        if len(buffer) > 1_000_000:
            raise ValueError(f"{stream} line buffer exceeded 1 MB.")
        while b"\n" in buffer:
            raw, _, rest = buffer.partition(b"\n")
            buffer[:] = rest
            sample = (parse_imu_pitch_line(raw) if stream == "imu"
                      else shared.parse_faro_line(raw))
            if stream == "imu" and on_imu_sample is not None:
                on_imu_sample(sample)
            latest = sample
            received_at = time.monotonic()
    return latest, received_at


def source_timing_is_plausible(
    source_ns: int, received_at: float, previous: tuple[int, float] | None,
    local_source_clock: bool, clock_sync: tuple[int, int] | None = None,
) -> bool:
    if local_source_clock:
        age_ms = (time.time_ns() - source_ns) / 1_000_000.0
        if not -20.0 <= age_ms <= MAX_SAMPLE_AGE_MS:
            return False
    elif clock_sync is not None:
        offset_ns, uncertainty_ns = clock_sync
        age_upper_ms = (time.time_ns() - source_ns - offset_ns + uncertainty_ns) / 1_000_000.0
        if not -20.0 <= age_upper_ms <= MAX_SAMPLE_AGE_MS:
            return False
    if previous is None:
        return True
    previous_source_ns, previous_received_at = previous
    source_elapsed = (source_ns - previous_source_ns) / 1_000_000_000.0
    receipt_elapsed = received_at - previous_received_at
    return source_elapsed > 0 and receipt_elapsed - source_elapsed <= MAX_SAMPLE_AGE_MS / 1000.0


def source_pair_is_synchronized(
    imu_source_ns: int, faro_source_ns: int, clock_sync: tuple[int, int] | None
) -> bool:
    if clock_sync is None:
        return True
    offset_ns, uncertainty_ns = clock_sync
    skew_upper_ns = abs(imu_source_ns + offset_ns - faro_source_ns) + uncertainty_ns
    return skew_upper_ns <= MAX_SOURCE_SKEW_MS * 1_000_000


def open_faro_listener() -> socket.socket:
    listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    listener.bind((FARO_BIND_HOST, FARO_BIND_PORT))
    listener.listen(1)
    listener.setblocking(False)
    return listener


class PitchFollower:
    def __init__(self, motor_port) -> None:
        self.motor_port = motor_port
        self.start_position: float | None = 0.0 if motor_port is None else None
        self.target: float | None = None
        self.baseline: float | None = None
        self.last_desired: float | None = None
        self.actual: float | None = self.start_position
        self.outstanding_target: float | None = None
        self.outstanding_origin: float | None = None
        self.outstanding_at = 0.0
        self.next_feedback_at = 0.0
        self.next_startup_read_at = 0.0
        self.feedback_misses = 0
        self.sequence = 0
        self.move_attempted = False

    def update_target(self, zenith_deg: float, pitch_deg: float) -> None:
        desired = desired_motor_pitch(zenith_deg, pitch_deg)
        if self.baseline is None:
            baseline = desired
        elif abs(desired - self.last_desired) > MAX_PAIR_CHANGE_DEG:
            raise RuntimeError("Pitch target jumped by over 45 degrees in one sample; no move sent.")
        else:
            baseline = self.baseline
        target = self.start_position + desired - baseline
        if abs(target - self.start_position) > MAX_PITCH_TRAVEL_DEG:
            raise RuntimeError("m2 pitch target exceeds +/-30 degrees from startup.")
        if self.motor_port is not None and not M2_MIN_POSITION_DEG <= target <= M2_MAX_POSITION_DEG:
            raise RuntimeError(f"m2 target {target:+.2f} deg exceeds calibrated soft limits.")
        if self.baseline is None:
            self.baseline = baseline
            print(f"Pitch baseline={desired:+.2f} deg; no startup alignment move.")
        self.last_desired = desired
        self.target = target

    def tick(
        self, imu_ns: int, imu_received_at: float | None = None,
        faro_received_at: float | None = None, faro_source_ns: int | None = None,
        clock_sync: tuple[int, int] | None = None,
    ) -> None:
        if self.target is None:
            return
        now = time.monotonic()
        if now < self.next_feedback_at:
            return
        self.next_feedback_at = now + FEEDBACK_PERIOD_S
        if self.motor_port is None:
            actual = self.actual
        else:
            actual = read_m2_position(self.motor_port)
            if actual is None:
                self.feedback_misses += 1
                print(f"m2 position read failed ({self.feedback_misses}/{MAX_FEEDBACK_MISSES}).")
                if self.feedback_misses >= MAX_FEEDBACK_MISSES:
                    raise RuntimeError("m2 position feedback repeatedly failed; follow stopped.")
                return
            self.feedback_misses = 0
            self.actual = actual

        if abs(actual - self.start_position) > MAX_PITCH_TRAVEL_DEG:
            raise RuntimeError("m2 actual pitch exceeded +/-30 degrees from startup; follow stopped.")

        if self.outstanding_target is not None:
            if ((actual - self.outstanding_origin)
                    * (self.outstanding_target - self.outstanding_origin) < 0
                    and abs(actual - self.outstanding_origin) >= REVERSE_MOTION_THRESHOLD_DEG):
                raise RuntimeError("m2 encoder moved opposite the requested pitch increment.")
            if abs(self.outstanding_target - actual) <= SETTLE_TOLERANCE_DEG:
                self.outstanding_target = None
                self.outstanding_origin = None
            elif now - self.outstanding_at >= MOVE_SETTLE_TIMEOUT_S:
                raise RuntimeError(
                    f"m2 did not reach previous increment: target={self.outstanding_target:+.2f} "
                    f"actual={actual:+.2f} deg."
                )
            else:
                return

        step = shared.bounded_position_correction(self.target, actual, MAX_STEP_DEG)
        if abs(step) < ANGLE_DEADBAND_DEG:
            return
        if (imu_received_at is not None and faro_received_at is not None
                and not shared.received_samples_are_pairable(
                    time.monotonic(), imu_received_at, faro_received_at,
                    MAX_SAMPLE_AGE_MS, MAX_ARRIVAL_SKEW_MS,
                )):
            print("Position feedback delayed; skipping correction on stale FARO/Xsens data.")
            return
        if (faro_source_ns is not None and not source_timing_is_plausible(
                faro_source_ns, time.monotonic(), None, True)):
            print("Tracker measurement expired during position feedback; no move sent.")
            return
        if (clock_sync is not None and not source_timing_is_plausible(
                imu_ns, time.monotonic(), None, False, clock_sync)):
            print("Xsens measurement expired during position feedback; no move sent.")
            return
        if self.motor_port is not None and not M2_MIN_POSITION_DEG <= actual + step <= M2_MAX_POSITION_DEG:
            raise RuntimeError("m2 increment would cross the calibrated soft limit.")
        self.sequence += 1
        self.move_attempted = self.motor_port is not None
        result = send_m2_increment(self.motor_port, step, self.sequence, imu_ns)
        if result is not True:
            raise RuntimeError("m2 increment was not confirmed; not retrying an ambiguous move.")
        self.outstanding_target = actual + step
        self.outstanding_origin = actual
        self.outstanding_at = time.monotonic()
        if self.motor_port is None:
            self.actual = self.outstanding_target


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Follow FARO elevation with Xsens pitch and m2.")
    parser.add_argument("--arm", action="store_true", help="send commands to m2; otherwise dry-run")
    args = parser.parse_args()
    args.sensor_ip = SENSOR_IP
    args.sensor_port = SENSOR_PORT
    args.remote_user = REMOTE_USER
    args.remote_root = REMOTE_ROOT
    args.remote_python = REMOTE_PYTHON
    args.esp_port = ESP32_PORT
    if args.arm and (M2_MIN_POSITION_DEG is None or M2_MAX_POSITION_DEG is None
                     or not all(math.isfinite(value) for value in
                                (M2_MIN_POSITION_DEG, M2_MAX_POSITION_DEG))
                     or M2_MIN_POSITION_DEG >= M2_MAX_POSITION_DEG):
        parser.error("set measured M2_MIN_POSITION_DEG and M2_MAX_POSITION_DEG before --arm")
    return args


def run(args: argparse.Namespace) -> int:
    listener = sensor_session = selector = motor_port = faro_socket = None
    follower = None
    try:
        listener = open_faro_listener()
        print(f"Waiting for FARO NDJSON on {FARO_BIND_HOST}:{FARO_BIND_PORT}.")
        sensor_session = shared.open_remote_sensor_connection(args)
        sensor = sensor_session.sensor_socket
        clock_sync = synchronize_remote_clock(sensor_session) if args.arm else None
        next_clock_sync_at = time.monotonic() + CLOCK_SYNC_PERIOD_S
        if args.arm:
            motor_port = shared.serial.Serial()
            motor_port.port = args.esp_port
            motor_port.baudrate = shared.SERIAL_BAUD
            motor_port.timeout = 0.02
            motor_port.write_timeout = 1.0
            motor_port.dtr = False
            motor_port.rts = False
            motor_port.open()
            motor_port.reset_input_buffer()
        follower = PitchFollower(motor_port)
        selector = shared.create_follow_selector(listener, sensor)
        buffers = {sensor: bytearray()}
        source_times: dict[str, tuple[int, float]] = {}
        latest_imu = latest_faro = None
        imu_received_at = faro_received_at = 0.0
        previous_raw_pitch: float | None = None
        accepted_pitch: float | None = None
        last_pair = None
        last_pairable_at = None
        last_report_at = 0.0
        print("Pitch follow: m2 / MF4015V2; 180 dps; max 30 deg per increment.")
        print("Startup assumes m2 already points toward the tracker; no alignment move.")
        print("ARMED" if args.arm else "DRY RUN: no motor commands")

        def accept_imu_pitch(sample: dict | None) -> None:
            nonlocal previous_raw_pitch, accepted_pitch
            pitch = None if sample is None else float(sample["pitch_deg"])
            previous_raw_pitch, accepted_pitch = filter_pitch_step(
                previous_raw_pitch, accepted_pitch, pitch
            )
            if sample is not None:
                sample["pitch_used_deg"] = accepted_pitch

        while True:
            for key, _ in selector.select(timeout=FEEDBACK_PERIOD_S):
                channel = key.fileobj
                if key.data == "faro_listener":
                    connection, address = listener.accept()
                    if faro_socket is not None:
                        connection.close()
                        print("Rejected an extra FARO adapter connection.")
                        continue
                    faro_socket = connection
                    faro_socket.setblocking(False)
                    buffers[faro_socket] = bytearray()
                    selector.register(faro_socket, selectors.EVENT_READ, "faro")
                    print(f"FARO adapter connected from {address[0]}:{address[1]}.")
                    continue
                try:
                    sample, received_at = drain_latest(
                        channel, buffers[channel], key.data,
                        accept_imu_pitch if key.data == "imu" else None,
                    )
                except ConnectionError:
                    if key.data != "faro":
                        raise
                    selector.unregister(channel)
                    buffers.pop(channel, None)
                    channel.close()
                    faro_socket = None
                    latest_faro = None
                    faro_received_at = 0.0
                    print("FARO adapter disconnected; waiting for reconnect.")
                    continue
                if sample is None:
                    if key.data == "imu" and received_at is not None:
                        latest_imu, imu_received_at = None, 0.0
                    elif key.data == "faro" and received_at is not None:
                        latest_faro, faro_received_at = None, 0.0
                    continue
                source_ns = int(sample["source_time_ns"])
                if not source_timing_is_plausible(
                    source_ns, received_at, source_times.get(key.data),
                    key.data == "faro", clock_sync,
                ):
                    if key.data == "imu":
                        latest_imu, imu_received_at = None, 0.0
                    else:
                        latest_faro, faro_received_at = None, 0.0
                    continue
                source_times[key.data] = (source_ns, received_at)
                if key.data == "imu":
                    latest_imu, imu_received_at = sample, received_at
                else:
                    latest_faro, faro_received_at = sample, received_at

            now = time.monotonic()
            if (args.arm and now >= next_clock_sync_at
                    and (follower is None or follower.outstanding_target is None)):
                clock_sync = synchronize_remote_clock(sensor_session)
                next_clock_sync_at = time.monotonic() + CLOCK_SYNC_PERIOD_S
                latest_imu = latest_faro = None
            if follower.start_position is None:
                if now >= follower.next_startup_read_at:
                    position = read_m2_position(motor_port)
                    follower.next_startup_read_at = time.monotonic() + 1.0
                    if position is not None:
                        if not M2_MIN_POSITION_DEG <= position <= M2_MAX_POSITION_DEG:
                            raise RuntimeError("m2 startup position is outside calibrated soft limits.")
                        follower.start_position = follower.actual = position
                        print(f"m2 startup position={position:+.2f} deg.")
                    else:
                        print("Waiting for m2 startup position; no move sent.")
                continue
            fresh = (latest_imu is not None and latest_faro is not None
                     and shared.received_samples_are_pairable(
                         now, imu_received_at, faro_received_at,
                         MAX_SAMPLE_AGE_MS, MAX_ARRIVAL_SKEW_MS,
                     ) and source_pair_is_synchronized(
                         int(latest_imu["source_time_ns"]),
                         int(latest_faro["source_time_ns"]), clock_sync,
                     ))
            if not fresh:
                if (follower.outstanding_target is not None
                        and last_pairable_at is not None
                        and now - last_pairable_at
                        > MAX_SAMPLE_AGE_MS / 1000.0):
                    raise RuntimeError("FARO/Xsens samples became stale during an m2 move.")
                continue
            last_pairable_at = now
            pair = (latest_imu["source_time_ns"], latest_faro["source_time_ns"])
            if pair != last_pair:
                last_pair = pair
                follower.update_target(latest_faro["zenith_deg"], latest_imu["pitch_used_deg"])
                if now - last_report_at >= 0.5:
                    print(
                        f"FARO zenith={latest_faro['zenith_deg']:+.2f} deg "
                        f"distance={latest_faro['distance_mm']:.1f} mm "
                        f"Xsens pitch={latest_imu['pitch_deg']:+.2f} deg "
                        f"used_pitch={latest_imu['pitch_used_deg']:+.2f} deg "
                        f"m2 target={follower.target:+.2f} actual={follower.actual:+.2f} deg"
                    )
                    last_report_at = now
            follower.tick(
                latest_imu["source_time_ns"], imu_received_at, faro_received_at,
                latest_faro["source_time_ns"], clock_sync,
            )
    except KeyboardInterrupt:
        print("\nStopped by user.")
        return 0
    except (OSError, ValueError, RuntimeError, TimeoutError, ConnectionError,
            shared.paramiko.SSHException, shared.serial.SerialException) as error:
        print(f"Pitch follow stopped: {error}")
        return 1
    finally:
        if motor_port is not None and motor_port.is_open:
            if follower is not None and follower.move_attempted:
                try:
                    if not send_m2_stop(motor_port):
                        print("STOP NOT CONFIRMED: cut motor power and inspect CAN/encoder state.")
                    else:
                        print("CAN stop reply observed; physical stop is not independently verified.")
                except shared.serial.SerialException as error:
                    print(f"STOP NOT CONFIRMED: {error}; cut motor power.")
            motor_port.close()
        if selector is not None:
            selector.close()
        if faro_socket is not None:
            faro_socket.close()
        if listener is not None:
            listener.close()
        if sensor_session is not None:
            sensor_session.close()


if __name__ == "__main__":
    raise SystemExit(run(parse_args()))
