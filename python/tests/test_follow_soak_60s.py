"""Exercise the armed FARO/IMU controller and motor stream over loopback TCP."""

from contextlib import ExitStack, redirect_stdout
import io
import json
import math
import os
import socket
import statistics
import sys
import threading
import time
import unittest
from unittest.mock import patch

import faro_yaw_follow as follow


LOOPBACK = "127.0.0.1"
HOME_DEG = -12.34
MOTOR_DELAY_S = 0.012
REPLY_DELAY_S = 0.003


def trajectory(elapsed):
    # Both sensor angles cross the wrap boundary. The relative angle keeps
    # moving in one direction, so revisiting a previous wire value is a replay.
    return 178 + 21 * elapsed + 2 * math.sin(elapsed), -179 - 12 * elapsed - math.sin(elapsed)


def wrapped(angle):
    return (angle + 180) % 360 - 180


def ndjson(**packet):
    return json.dumps(packet, allow_nan=False).encode("ascii") + b"\n"


class FakeEsp:
    def __init__(self, fail_at=None, fail_count=1):
        self.commands = []
        self.moves = []
        self.reads = []
        self.failure = None  # (time, sequence) of the latest injected failure
        self.failures = []
        # From the fail_at-th move on, the next fail_count t/p CAN results FAIL
        # (a bus outage); everything before and after succeeds.
        self.fail_at = fail_at
        self.fail_count = fail_count
        self.position = self.target = HOME_DEG
        self.speed = 0
        self.updated_at = time.perf_counter()
        self.pending = None
        self.stop_position = None

    def advance(self, now):
        if self.pending is not None and self.pending[0] <= now:
            apply_at, target, speed = self.pending
            self.pending = None
            self.advance(apply_at)
            self.target, self.speed = target, speed
        remaining = self.target - self.position
        travel = min(abs(remaining), self.speed * (now - self.updated_at))
        self.position += math.copysign(travel, remaining)
        self.updated_at = now

    def serve(self, listener):
        connection, _ = listener.accept()
        with connection:
            connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            try:
                with connection.makefile("rb") as commands:
                    for raw in commands:
                        self.respond(connection, raw.decode("ascii").split(), time.perf_counter())
            except (ConnectionResetError, ConnectionAbortedError):
                # The controller can close after writing s while the reply is unread.
                if self.stop_position is None:
                    raise

    def respond(self, connection, fields, received_at):
        command, *args = fields
        self.commands.append((received_at, command))
        sequence = 0
        receive_us = int(received_at * 1_000_000)
        if command == "t":
            target = float(args[0])
            speed, sequence, imu_ns, host_ns = map(int, args[1:])
            cdeg = round(target * 100)
            if (not -(2**31) <= cdeg < 2**31 or not 1 <= speed <= 720
                    or not 1 <= sequence <= 0xFFFFFFFF or not 0 < imu_ns <= host_ns):
                raise AssertionError(f"Invalid t command: {fields!r}")
            self.moves.append((received_at, sequence, cdeg))
            can_command = 0xA4
        elif command in ("p", "r", "s") and not args:
            can_command = {"p": 0x92, "r": 0x9A, "s": 0x81}[command]
        elif command == "m" and args == ["0"]:
            can_command = 0xA2
        else:
            raise AssertionError(f"Unexpected ESP command: {fields!r}")

        time.sleep(REPLY_DELAY_S)
        now = time.perf_counter()
        self.advance(now)
        # async_motor_engine.h report_result/finish_tx/decode_motor_frame and
        # faro_yaw_follow.ino print_frame. 0x141 is an accepted motor reply ID.
        if (command in ("t", "p") and self.fail_at is not None
                and len(self.moves) >= self.fail_at and len(self.failures) < self.fail_count):
            failed = (f"RESULT,{sequence},FAILED,NO_ACK_OR_BUS_ERROR,cmd=0x{can_command:02X}\n"
                      "TX failed: no CAN ACK or bus error\r\n")
            if command == "p":
                failed += "Motor position read failed\n"
            connection.sendall(failed.encode("ascii"))
            self.failure = (time.perf_counter(), sequence)
            self.failures.append(self.failure)
            return

        result = f"TX ACK: OK\r\nRESULT,{sequence},OK,CAN_TX_SUCCESS,cmd=0x{can_command:02X}\n"
        if command == "t":
            self.pending = (now + MOTOR_DELAY_S, target, speed)
            result += f"LAT,{sequence},{imu_ns},{host_ns},{receive_us},{int(now * 1_000_000)}\n"
        elif command == "p":
            cdeg = round(self.position * 100)
            self.reads.append((now, cdeg / 100))
            data = bytes([can_command]) + cdeg.to_bytes(7, "little", signed=True)
            result += f"RX id=0x141 dlc=8 data={data.hex(' ').upper()}\nPOS_CDEG,{cdeg}\n"
        elif command == "r":
            result += ("RX id=0x141 dlc=8 data=9A 19 60 09 00 00 00 00\n"
                       "MF5015V2 temp=25C voltage=24.00V error=0x00\n")
        else:
            self.pending = None
            self.target, self.speed = self.position, 0
            if command == "s":
                self.stop_position = self.position
                result = "Stop motor\r\n" + result
            result += f"RX id=0x141 dlc=8 data={can_command:02X} 00 00 00 00 00 00 00\n"
        try:
            connection.sendall(result.encode("ascii"))
        except (ConnectionResetError, ConnectionAbortedError, BrokenPipeError):
            if command != "s":
                raise


class FollowScenario:
    def __init__(self, stack, fail_at=None, fail_count=1):
        self.stack = stack
        self.esp = FakeEsp(fail_at, fail_count)
        self.target_sends = []
        self.log = io.StringIO()
        self.errors = []
        self.threads = []
        self.shutdown = threading.Event()
        self.controller_done = threading.Event()
        self.baseline = threading.Event()
        self.listeners_ready = threading.Event()
        self.addresses = []
        self.started_at = None
        self.frozen_at = None
        self.shutdown_at = math.inf
        self.exit_code = None

    def worker(self, name, action, *args):
        def run():
            try:
                action(*args)
            except BaseException as error:
                self.errors.append((name, repr(error)))

        thread = threading.Thread(target=run, name=name, daemon=True)
        self.threads.append(thread)
        thread.start()

    def start(self):
        motor = self.stack.enter_context(socket.create_server((LOOPBACK, 0)))
        telemetry = self.stack.enter_context(socket.create_server((LOOPBACK, 0)))
        for listener in (motor, telemetry):
            listener.settimeout(4)
        motor_address = motor.getsockname()
        real_send = socket.socket.send
        motor_line = bytearray()

        def record_motor_send(channel, data):
            sent = real_send(channel, data)
            sent_at = time.perf_counter()
            if (threading.current_thread().name == "motor-wifi-stream"
                    and channel.getpeername() == motor_address):
                motor_line.extend(data[:sent])
                while b"\n" in motor_line:
                    line, _, rest = motor_line.partition(b"\n")
                    motor_line[:] = rest
                    if line.startswith(b"t "):
                        self.target_sends.append((sent_at, int(line.split()[3])))
            return sent

        self.stack.enter_context(patch.object(socket.socket, "send", record_motor_send))
        real_listener = follow.open_tcp_listener
        real_selector = follow.create_wifi_follow_selector

        def observe_listener(host, port):
            if (host, port) != (LOOPBACK, 0):
                raise AssertionError(f"Expected a loopback ephemeral listener, got {(host, port)}")
            listener = real_listener(host, port)
            self.addresses.append(listener.getsockname())
            return listener

        def interruptible_selector(*args):
            selector = real_selector(*args)
            real_select = selector.select

            def select(timeout):
                if self.shutdown.is_set():
                    raise KeyboardInterrupt
                return real_select(timeout)

            selector.select = select
            self.listeners_ready.set()
            return selector

        self.stack.enter_context(patch.multiple(
            follow, FARO_BIND_HOST=LOOPBACK, FARO_BIND_PORT=0, IMU_BIND_HOST=LOOPBACK,
            IMU_BIND_PORT=0, ESP32_HOST=LOOPBACK, ESP32_TCP_PORT=motor.getsockname()[1],
            YAW_TELEMETRY_HOST=LOOPBACK, YAW_TELEMETRY_PORT=telemetry.getsockname()[1],
            open_tcp_listener=observe_listener, create_wifi_follow_selector=interruptible_selector,
        ))
        with patch.object(sys, "argv", ["faro_yaw_follow.py", "--arm"]):
            args = follow.parse_args()
        self.stack.enter_context(redirect_stdout(self.log))
        self.stack.enter_context(patch.object(
            threading, "excepthook",
            lambda exc: self.errors.append((exc.thread.name, repr(exc.exc_value))),
        ))
        self.worker("fake-esp", self.esp.serve, motor)
        self.worker("telemetry-sink", self.receive_telemetry, telemetry)
        self.worker("armed-follow", self.run_controller, args)
        self.wait_for(self.listeners_ready.is_set, 4, "sensor listeners")
        self.worker("fake-faro-and-imu", self.send_samples)
        self.wait_for(self.baseline.is_set, 4, "encoder heading baseline")
        self.started_at = time.perf_counter()

    def run_controller(self, args):
        try:
            self.exit_code = follow.run(args)
        finally:
            self.controller_done.set()

    def receive_telemetry(self, listener):
        connection, _ = listener.accept()
        with connection, connection.makefile("rb") as samples:
            for line in samples:
                if json.loads(line).get("motor_heading_source") == "encoder":
                    self.baseline.set()

    def elapsed(self, at):
        end = min(at, self.frozen_at) if self.frozen_at is not None else at
        return max(0, end - self.started_at) if self.started_at is not None else 0

    def send_samples(self):
        with ExitStack() as stack:
            faro, imu = [stack.enter_context(socket.create_connection(address, timeout=1))
                         for address in self.addresses]
            for connection in (faro, imu):
                connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            while not self.shutdown.is_set() and not self.controller_done.is_set():
                stamp = time.time_ns()
                azimuth, yaw = trajectory(self.elapsed(time.perf_counter()))
                half_yaw = math.radians(wrapped(yaw)) / 2
                try:
                    imu.sendall(ndjson(
                        stream_version=1, yaw=wrapped(yaw), host_read_ns=stamp, imu_tx_ns=stamp,
                        q_w=math.cos(half_yaw), q_x=0, q_y=0, q_z=math.sin(half_yaw),
                    ))
                    faro.sendall(ndjson(
                        distance_mm=4000, azimuth_deg=wrapped(azimuth), zenith_deg=90,
                        valid=True, timestamp_ns=stamp, measurement_id=stamp,
                    ))
                except (ConnectionResetError, ConnectionAbortedError, BrokenPipeError):
                    if self.shutdown.is_set() or self.controller_done.wait(0.2):
                        break
                    raise
                self.shutdown.wait(0.015)

    def wait_for(self, predicate, timeout, description):
        deadline = time.perf_counter() + timeout
        while not predicate():
            if self.errors or self.controller_done.is_set() or time.perf_counter() >= deadline:
                raise AssertionError(f"Waiting for {description}: {self.diagnostics()}")
            self.shutdown.wait(0.005)

    def diagnostics(self):
        return f"exit={self.exit_code}, workers={self.errors}\n{self.log.getvalue()[-1600:]}"

    def close(self):
        self.shutdown_at = time.perf_counter()
        self.shutdown.set()
        for thread in self.threads:
            thread.join(timeout=4)
        alive = [thread.name for thread in self.threads if thread.is_alive()]
        if alive or self.errors:
            raise AssertionError(f"Threads still active: {alive}. {self.diagnostics()}")


class FollowSoakTests(unittest.TestCase):
    def test_armed_follow_soaks_for_60_seconds(self):
        duration = float(os.environ.get("SMR_SOAK_SECONDS", "60"))
        self.assertTrue(math.isfinite(duration) and duration >= 2, "Use at least two seconds")
        with ExitStack() as stack:
            scenario = FollowScenario(stack)
            try:
                scenario.start()
                moves = scenario.esp.moves
                scenario.wait_for(
                    lambda: moves and moves[-1][0] - moves[0][0] >= duration,
                    duration + 4, "the full continuous motion interval",
                )
                scenario.frozen_at = time.perf_counter()
                scenario.wait_for(
                    lambda: scenario.esp.reads[-1][0] >= scenario.frozen_at + 0.2,
                    2, "settled terminal position read",
                )
            finally:
                scenario.close()

        esp = scenario.esp
        first, last = moves[0][0], moves[-1][0]
        peer_gaps_ms = [(b[0] - a[0]) * 1000 for a, b in zip(moves, moves[1:])]
        sends = scenario.target_sends
        sender_gaps_ms = [(b[0] - a[0]) * 1000 for a, b in zip(sends, sends[1:])]
        sequences = [entry[1] for entry in moves]
        self.assertEqual([sequence for _, sequence in sends], sequences)
        positions = [entry[2] for entry in moves]
        errors = []
        for at, position in esp.reads:
            azimuth, yaw = trajectory(scenario.elapsed(at))
            expected = HOME_DEG + (azimuth - 178) - (yaw + 179)
            errors.append(abs(position - expected))
        polls = [at for at, _ in esp.reads if at >= first]
        poll_gaps_ms = [(b - a) * 1000 for a, b in zip(polls, polls[1:])]
        print(
            f"SOAK motion_s={last-first:.3f} t={len(moves)} "
            f"sender_t_ms(min/mean/max)={min(sender_gaps_ms):.3f}/"
            f"{statistics.mean(sender_gaps_ms):.3f}/{max(sender_gaps_ms):.3f} "
            f"peer_t_ms(min/mean/max)={min(peer_gaps_ms):.3f}/"
            f"{statistics.mean(peer_gaps_ms):.3f}/{max(peer_gaps_ms):.3f} "
            f"p={len(esp.reads)} follow_p={len(polls)} "
            f"p_ms(max)={max(poll_gaps_ms, default=0):.3f} "
            f"error_deg(max/final)={max(errors):.3f}/{errors[-1]:.3f}",
            flush=True,
        )
        with self.subTest(check="t cadence"):
            self.assertGreaterEqual(min(sender_gaps_ms), 49)
            self.assertLessEqual(statistics.mean(sender_gaps_ms), 54)
        with self.subTest(check="no replay"):
            self.assertTrue(all(a < b for a, b in zip(sequences, sequences[1:])))
            self.assertEqual(len(set(positions)), len(positions))
            self.assertLessEqual(last, scenario.frozen_at + 0.2)
        with self.subTest(check="encoder checks"):
            self.assertGreaterEqual(len(polls), max(2, int(duration) - 1))
            self.assertLessEqual(max(b - a for a, b in zip([first, *polls], polls)), 1.1)
            self.assertLessEqual(max(errors), 5)
            self.assertLessEqual(errors[-1], 0.5)
        with self.subTest(check="graceful stop"):
            self.assertEqual(scenario.exit_code, 0, scenario.diagnostics())
            stops = [at for at, command in esp.commands if command == "s"]
            self.assertEqual(len(stops), 1, esp.commands[-10:])
            self.assertGreaterEqual(stops[0], scenario.shutdown_at)
            self.assertEqual(esp.commands[-1][1], "s")
            self.assertIsNotNone(esp.stop_position)
            self.assertEqual(esp.speed, 0)

    def test_isolated_no_ack_is_reported_and_following_continues(self):
        # 12/17 user decision: one dropped frame never stops or replays; the next
        # 50 ms target supersedes it.
        with ExitStack() as stack:
            scenario = FollowScenario(stack, fail_at=8, fail_count=1)
            try:
                scenario.start()
                scenario.wait_for(lambda: scenario.esp.failure is not None, 3, "injected NO_ACK")
                time.sleep(0.5)
            finally:
                scenario.close()

        failed_at, sequence = scenario.esp.failure
        stops = [at for at, command in scenario.esp.commands
                 if command == "s" and failed_at <= at < scenario.shutdown_at]
        later_moves = [seq for at, seq, _ in scenario.esp.moves if at > failed_at]
        with self.subTest(check="no fault stop"):
            self.assertEqual(stops, [], scenario.diagnostics())
        with self.subTest(check="following continues without replay"):
            self.assertGreater(len(later_moves), 3, scenario.diagnostics())
            self.assertNotIn(sequence, later_moves)

    def test_five_consecutive_no_ack_stop_without_dispatching_more_motion(self):
        with ExitStack() as stack:
            scenario = FollowScenario(stack, fail_at=8, fail_count=5)
            try:
                scenario.start()
                scenario.wait_for(lambda: len(scenario.esp.failures) == 5, 3, "five NO_ACK")
                # Keep feeding motion for ten target periods. The operator stop
                # in close() must never satisfy the fault-stop assertion.
                time.sleep(0.5)
            finally:
                scenario.close()

        failed_at, sequence = scenario.esp.failure
        after = [(at, command) for at, command in scenario.esp.commands if failed_at <= at]
        stops = [at for at, command in after if command == "s" and at < scenario.shutdown_at]
        subsequent = sum(command in ("t", "n", "m") for _, command in after)
        delay_ms = (stops[0] - failed_at) * 1000 if stops else None
        print(f"NO_ACK seq={sequence} s_delay_ms={delay_ms} later_motion={subsequent}",
              flush=True)
        with self.subTest(check="immediate s"):
            self.assertTrue(stops, "No s before the test requested shutdown")
            self.assertEqual(sum(command == "s" for _, command in after), 1)
            self.assertLessEqual(delay_ms, 50, scenario.diagnostics())
        with self.subTest(check="no subsequent motion"):
            self.assertEqual(subsequent, 0)
            self.assertEqual(scenario.exit_code, 1, scenario.diagnostics())


if __name__ == "__main__":
    unittest.main()
