"""Supervised physical single-motor tests for v3; running this file moves the motor."""

from __future__ import annotations

import json
import re
import time
from pathlib import Path

import serial


PORT = "COM7"
BAUD = 115200
REPEATS = 10
MAX_OBSERVED_TRAVEL_DEG = 45.0
MAX_CUMULATIVE_TRAVEL_DEG = 180.0
MAX_OBSERVED_SPEED_DPS = 90.0
LOG_ROOT = Path(__file__).resolve().parents[1] / "logs"
FRAME = re.compile(r"^(TX|RX) id=0x([0-9A-Fa-f]+) dlc=8 data=([0-9A-Fa-f ]+)$")


def frame_payload(command: int, value: int = 0, speed: int = 0) -> bytes:
    if command == 0xA2:
        return bytes([command, 0, 0, 0]) + (value * 100).to_bytes(4, "little", signed=True)
    return bytes([command, 0]) + speed.to_bytes(2, "little") + value.to_bytes(4, "little", signed=True)


class MotorTest:
    def __init__(self, port, log) -> None:
        self.port, self.log = port, log
        self.buffer = bytearray()
        self.events = []
        self.inflight = None
        self.baseline = None
        self.moves = []
        self.ack_times_ms = []
        self.faulted = False
        self.last_position = None
        self.last_position_at = None
        self.last_position_received_ns = 0
        self.cumulative_travel = 0.0
        self.last_motion_send_ns = 0
        self.lease_acquired = False
        self.last_usb_write_ns = 0

    def lease_alive(self) -> bool:
        if self.lease_acquired and time.perf_counter_ns() - self.last_usb_write_ns >= 650_000_000:
            self.lease_acquired = False
        return self.lease_acquired

    def acquire_lease(self) -> None:
        start = self.send("k")
        self.wait(start, lambda e: e["kind"] == "line" and e["text"] == "USB motion lease enabled: 750 ms", 0.3)
        self.lease_acquired = True
        self.last_usb_write_ns = self.events[start]["time_ns"]

    def record(self, kind: str, *, event_time_ns=None, **values) -> None:
        event = dict(time_ns=time.perf_counter_ns() if event_time_ns is None else event_time_ns,
                     kind=kind, **values)
        self.events.append(event)
        self.log.write(json.dumps(event) + "\n")
        self.log.flush()

    def poll(self) -> None:
        incoming = self.port.read(self.port.in_waiting or 1)
        received_at = time.perf_counter_ns()
        self.buffer.extend(incoming)
        while b"\n" in self.buffer:
            raw, _, remaining = self.buffer.partition(b"\n")
            self.buffer[:] = remaining
            line = raw.decode("utf-8", errors="replace").strip()
            if not line:
                continue
            print(f"ESP32> {line}", flush=True)
            self.record("line", event_time_ns=received_at, text=line)
            parsed = FRAME.match(line)
            if parsed and int(parsed[2], 16) in (0x141, 0x241):
                data = bytes.fromhex(parsed[3])
                if len(data) != 8:
                    raise RuntimeError("Invalid motor frame length")
                if parsed[1] == "TX":
                    self.inflight = data.hex()
                else:
                    self.record("rx", event_time_ns=received_at, payload=data.hex())
            elif line == "TX ACK: OK" and self.inflight is not None:
                self.record("ack", event_time_ns=received_at, payload=self.inflight)
                self.inflight = None
            elif line.startswith("POS_CDEG,"):
                position = int(line.split(",", 1)[1]) / 100
                self.record("position", event_time_ns=received_at, degrees=position)
                now = received_at / 1e9
                if self.last_position is not None:
                    delta = abs(position - self.last_position)
                    elapsed = now - self.last_position_at
                    self.cumulative_travel += delta
                    if elapsed >= 0.02 and delta / elapsed > MAX_OBSERVED_SPEED_DPS:
                        raise RuntimeError("Observed motor speed exceeds the test limit")
                self.last_position, self.last_position_at = position, now
                self.last_position_received_ns = received_at
                if self.cumulative_travel > MAX_CUMULATIVE_TRAVEL_DEG:
                    raise RuntimeError("Cumulative motor travel exceeds the test limit")
                if self.baseline is not None and abs(position - self.baseline) > MAX_OBSERVED_TRAVEL_DEG:
                    raise RuntimeError("Observed travel exceeds the test limit")
            elif line.startswith(("TX failed:", "TX queue failed", "Increment TX failed:",
                                  "Increment TX queue failed", "CAN is not ready", "CAN bus off",
                                  "CAN recovering;", "Speed command failed", "Increment command failed",
                                  "CAN BUSY", "BUSY", "Stop command was not acknowledged",
                                  "RX timeout", "Motor position read failed", "MOTOR_STOP_PENDING",
                                  "USB motion lease expired")):
                self.inflight = None
                self.faulted = True
                self.record("fault", text=line)

    def send(self, command: str) -> int:
        self.poll()
        lease_alive = self.lease_alive()
        if self.faulted and command[:1] in {"m", "n", "t"}:
            raise RuntimeError("Fault latched; refusing a new motion command")
        if command[:1] in {"m", "n", "t"} and not lease_alive:
            raise RuntimeError("USB motion lease is not owned; refusing motion")
        start = len(self.events)
        print(f"MOTOR> {command}", flush=True)
        payload = (command + "\n").encode("ascii")
        if command[:1] in {"m", "n", "t"}:
            self.poll()
            if self.faulted:
                raise RuntimeError("CAN fault before write; no motion command sent")
        lease_alive = self.lease_alive()
        if command[:1] in {"m", "n", "t"} and not lease_alive:
            raise RuntimeError("USB lease expired before write; no motion command sent")
        sent_at = time.perf_counter_ns()
        if self.port.write(payload) != len(payload):
            raise OSError("Incomplete serial command write")
        if lease_alive:
            self.last_usb_write_ns = sent_at
        self.record("send", event_time_ns=sent_at, command=command)
        return start

    def release_lease(self) -> None:
        if not self.lease_alive():
            raise RuntimeError("USB lease ownership expired; test mode remains enabled")
        # A possibly delivered release relinquishes authority, even if its ACK is lost.
        self.lease_acquired = False
        start = self.send("k 0")
        self.wait(start, lambda e: e["kind"] == "line" and e["text"] == "USB motion lease disabled", 0.3,
                  allow_fault=True)

    def wait(self, start: int, predicate, timeout: float, allow_fault: bool = False):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.faulted and not allow_fault:
                raise RuntimeError("CAN fault observed; no further motion tests")
            for event in self.events[start:]:
                if predicate(event):
                    return event
                if not allow_fault and event["kind"] == "fault":
                    raise RuntimeError(event["text"])
            start = len(self.events)
            self.poll()
        raise TimeoutError("Motor feedback deadline exceeded")

    def pause(self, seconds: float) -> None:
        deadline = time.monotonic() + seconds
        start = len(self.events)
        while time.monotonic() < deadline:
            self.poll()
            if self.faulted or any(event["kind"] == "fault" for event in self.events[start:]):
                raise RuntimeError("CAN fault during motion")

    def command_ack(self, command: str, expected: bytes) -> None:
        self.acquire_lease()
        start = self.send(command)
        self.last_motion_send_ns = self.events[start]["time_ns"]
        event = self.wait(start, lambda e: e["kind"] == "ack" and e["payload"] == expected.hex(), 0.5)
        elapsed = (event["time_ns"] - self.events[start]["time_ns"]) / 1e6
        self.ack_times_ms.append(elapsed)
        print(f"ACK latency: {elapsed:.1f} ms", flush=True)

    def position(self, allow_fault: bool = False) -> float:
        start = self.send("p")
        return self.wait(start, lambda e: e["kind"] == "position", 0.2, allow_fault)["degrees"]

    def stop(self) -> None:
        # Stop must reach the device even if parsing or disk logging is broken.
        if not self.lease_alive():
            raise RuntimeError("USB lease ownership is unavailable; no stop sent to another controller")
        start = len(self.events)
        sent_at = time.perf_counter_ns()
        if self.port.write(b"s\n") != 2:
            raise OSError("Incomplete serial stop write")
        self.last_usb_write_ns = sent_at
        self.record("send", command="s")
        self.wait(start, lambda e: e["kind"] == "ack" and e["payload"] == bytes([0x81] + [0] * 7).hex(),
                  3.0, allow_fault=True)
        self.wait(start, lambda e: e["kind"] == "rx" and e["payload"].startswith("81"),
                  3.0, allow_fault=True)
        positions = []
        settle_deadline = time.monotonic() + 1.5
        while time.monotonic() < settle_deadline:
            positions.append(self.position(allow_fault=True))
            if time.monotonic() >= settle_deadline:
                break
            positions = positions[-5:]
            if len(positions) == 5 and max(positions) - min(positions) <= 0.15:
                return
            deadline = time.monotonic() + 0.1
            while time.monotonic() < deadline:
                self.poll()
        raise RuntimeError("Motor encoder did not settle within 1.5 seconds after stop")

    def speed_phase(self, speed: int, seconds: float) -> None:
        before = self.position()
        self.command_ack(f"m{speed}", frame_payload(0xA2, speed))
        deadline = time.monotonic() + seconds
        after = before
        first_movement_ms = None
        while time.monotonic() < deadline:
            self.pause(0.04)
            after = self.position()
            if first_movement_ms is None and (after - before) * speed > 0 and abs(after - before) >= 0.2:
                first_movement_ms = (self.last_position_received_ns - self.last_motion_send_ns) / 1e6
        if (after - before) * speed <= 0 or abs(after - before) < 0.2:
            raise RuntimeError("Encoder did not confirm the requested motion direction")
        if first_movement_ms is None or first_movement_ms > 500:
            raise RuntimeError("Encoder did not confirm motion within 500 ms")
        movement = dict(speed_dps=speed, measured_deg=after - before,
                        first_movement_ms=first_movement_ms)
        self.moves.append(movement)
        self.record("phase", result="PASS", **movement)

    def increment(self, angle: float) -> None:
        before = self.position()
        self.command_ack(f"n {angle} 30", frame_payload(0xA8, round(angle * 100), 30))
        deadline = time.monotonic() + 2.0
        after = before
        while time.monotonic() < deadline:
            self.pause(0.05)
            after = self.position()
            if abs(after - before - angle) <= 0.3:
                break
        measured = after - before
        self.moves.append(dict(requested_deg=angle, measured_deg=measured))
        if abs(measured - angle) > 0.3:
            raise RuntimeError(f"Angle mismatch: requested {angle:+.2f}, measured {measured:+.2f}")
        self.record("phase", result="PASS", requested_deg=angle, measured_deg=measured)
        self.stop()

    def run(self) -> dict:
        self.acquire_lease()
        self.send("?")
        start = 0
        self.wait(start, lambda e: e["kind"] == "line" and "t <absolute_deg>" in e["text"], 2.0)
        self.stop()
        # Probe safe mode exit before any motion; older v3 builds lack sticky-mode support.
        self.release_lease()
        self.acquire_lease()
        start = self.send("r")
        state = self.wait(start, lambda e: e["kind"] == "line" and e["text"].startswith("MF5015V2 temp="), 1.0)
        if not state["text"].endswith("error=0x00"):
            raise RuntimeError("Motor reports a protection/error flag")
        self.baseline = self.position()
        for speed in (30, -30):
            self.speed_phase(speed, 0.25)
            self.stop()
        for _ in range(REPEATS):
            self.speed_phase(30, 0.2)
            self.speed_phase(-30, 0.2)
            self.command_ack("m0", frame_payload(0xA2, 0))
            self.stop()
        self.increment(2)
        self.increment(-2)
        self.stop()
        final_position = self.position()
        self.release_lease()
        if self.faulted:
            raise RuntimeError("CAN fault observed during test teardown")
        return dict(result="PASS", ack_count=len(self.ack_times_ms),
                    max_ack_ms=max(self.ack_times_ms), moves=self.moves,
                    final_position_deg=final_position, cycles=REPEATS)


def main() -> int:
    LOG_ROOT.mkdir(exist_ok=True)
    log_path = LOG_ROOT / f"motor_serial_v3_{time.time_ns()}.jsonl"
    print(f"Hardware test log: {log_path}", flush=True)
    with log_path.open("w", encoding="utf-8") as log:
        port = serial.Serial(port=None, baudrate=BAUD, timeout=0.01, write_timeout=0.5)
        port.dtr, port.rts = True, False
        port.port = PORT
        port.open()
        test = MotorTest(port, log)
        result = None
        try:
            time.sleep(1.5)
            result = test.run()
        except (Exception, KeyboardInterrupt) as error:
            owned = test.lease_alive()
            if owned:
                try:
                    sent_at = time.perf_counter_ns()
                    if port.write(b"s\n") == 2:
                        test.last_usb_write_ns = sent_at
                except Exception:
                    pass
            print(f"TEST FAILED: {error}", flush=True)
            try:
                test.record("result", result="FAIL", error=str(error),
                            completed_moves=test.moves, ack_count=len(test.ack_times_ms))
            except Exception:
                pass
            if owned:
                try:
                    test.stop()
                    if test.lease_alive():
                        test.release_lease()
                except Exception as stop_error:
                    print(f"STOP UNCONFIRMED: {stop_error}. Cut motor power if moving.", flush=True)
                    try:
                        test.record("stop_unconfirmed", error=str(stop_error))
                    except Exception:
                        pass
            else:
                print("USB lease was unavailable or expired; no additional motor command sent.", flush=True)
            return 1
        finally:
            port.close()
        test.record("result", **result)
        print(json.dumps(result, indent=2), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
