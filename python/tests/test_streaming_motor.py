"""Offline TCP peers only; never connects to the physical ESP32."""

import select
import socket
import threading
import time
import unittest
from unittest.mock import patch

from faro_yaw_follow import WifiMotorPort
from streaming_motor import StreamingMotorClient


def wait_until(predicate, timeout=2.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.002)
    return bool(predicate())


class StreamingMotorTests(unittest.TestCase):
    def test_default_wire_cadence_is_50ms_with_one_second_position_reads(self):
        motor = StreamingMotorClient("unused", 5007)
        motor.publish_target(1, 180, 1, 0)
        clock, sequence = [0.0], [1]
        moves, polls, replies = [], [], []

        class Channel:
            def setsockopt(self, *args): pass
            def setblocking(self, *args): pass
            def close(self): pass
            def recv(self, size): return replies.pop(0)
            def send(self, data):
                if data.startswith(b"t "):
                    seq = int(data.split()[3])
                    moves.append(clock[0])
                    replies.append(f"RESULT,{seq},OK\n".encode())
                elif data == b"p\n":
                    polls.append(clock[0])
                    replies.append(b"POS_CDEG,0\n")
                return len(data)

        def ready(r, w, e, timeout):
            clock[0] += 0.01
            sequence[0] += 1
            motor.publish_target(sequence[0], 180, sequence[0], 0)
            if clock[0] >= 2.3:
                motor._closing.set()
            return r if replies else [], w, []

        with patch("streaming_motor.socket.create_connection", return_value=Channel()), \
             patch("streaming_motor.select.select", side_effect=ready), \
             patch("streaming_motor.time.monotonic", side_effect=lambda: clock[0]), \
             patch("streaming_motor.time.perf_counter", side_effect=lambda: clock[0]):
            motor._run()
        self.assertEqual(motor.POLL_PERIOD_S, 1.0)
        self.assertEqual(motor.TARGET_PERIOD_S, 0.05)
        self.assertGreaterEqual(len(moves), 30)
        self.assertTrue(all(b - a >= 0.049 for a, b in zip(moves, moves[1:])))
        self.assertGreaterEqual(len(polls), 2)
        self.assertTrue(all(b - a >= 0.999 for a, b in zip(polls, polls[1:])))

    def test_real_socket_target_period_stays_near_50ms(self):
        """Wall-clock pacing over loopback: >= 50 ms apart, not ~62 ms (Windows 15.6 ms tick)."""
        server = socket.create_server(("127.0.0.1", 0))
        arrivals, done = [], threading.Event()

        def peer():
            connection, _ = server.accept()
            connection.settimeout(0.2)
            buffer = b""
            with connection:
                while not done.is_set():
                    try:
                        data = connection.recv(4096)
                    except socket.timeout:
                        continue
                    if not data:
                        break
                    buffer += data
                    while b"\n" in buffer:
                        line, _, buffer = buffer.partition(b"\n")
                        if line.startswith(b"t "):
                            arrivals.append(time.perf_counter())
                            connection.sendall(f"RESULT,{int(line.split()[3])},OK\n".encode())

        thread = threading.Thread(target=peer, daemon=True)
        thread.start()
        motor = StreamingMotorClient("127.0.0.1", server.getsockname()[1])
        motor._state = motor._state.__class__(position_deg=0.0)  # skip the startup poll
        motor.start()
        try:
            sequence, end = 0, time.monotonic() + 1.5
            while time.monotonic() < end:
                sequence += 1
                motor.publish_target(sequence * 0.01, 180, sequence, 0)
                time.sleep(0.01)
        finally:
            motor.close()
            done.set()
            thread.join(timeout=2)
            server.close()
        gaps = [b - a for a, b in zip(arrivals, arrivals[1:])]
        self.assertGreaterEqual(len(gaps), 20)
        self.assertGreaterEqual(min(gaps), 0.049)
        self.assertLessEqual(sum(gaps) / len(gaps), 0.054)

    def test_sender_side_target_writes_are_never_closer_than_50ms(self):
        """BUG-03: the sender itself never writes two t lines < 50 ms apart.

        The receive-side gap also contains loopback delivery and peer thread
        scheduling (same process, shared GIL); this pins the sender guarantee.
        """
        server = socket.create_server(("127.0.0.1", 0))
        writes, done = [], threading.Event()

        def peer():
            connection, _ = server.accept()
            connection.settimeout(0.2)
            buffer = b""
            with connection:
                while not done.is_set():
                    try:
                        data = connection.recv(4096)
                    except socket.timeout:
                        continue
                    if not data:
                        break
                    buffer += data
                    while b"\n" in buffer:
                        line, _, buffer = buffer.partition(b"\n")
                        if line.startswith(b"t "):
                            connection.sendall(f"RESULT,{int(line.split()[3])},OK\n".encode())
                        elif line == b"p":
                            connection.sendall(b"POS_CDEG,0\n")

        class RecordingSocket:
            def __init__(self, inner):
                self.inner = inner

            def send(self, data):
                if data.startswith(b"t "):
                    writes.append(time.perf_counter())
                return self.inner.send(data)

            def __getattr__(self, name):
                return getattr(self.inner, name)

        real_connect, real_select = socket.create_connection, select.select
        unwrap = lambda items: [s.inner if isinstance(s, RecordingSocket) else s for s in items]
        thread = threading.Thread(target=peer, daemon=True)
        thread.start()
        motor = StreamingMotorClient("127.0.0.1", server.getsockname()[1])
        with patch("streaming_motor.socket.create_connection",
                   side_effect=lambda *a, **k: RecordingSocket(real_connect(*a, **k))), \
             patch("streaming_motor.select.select",
                   side_effect=lambda r, w, x, t: real_select(
                       unwrap(r), unwrap(w), unwrap(x), t)):
            motor.start()
            try:
                sequence, end = 0, time.monotonic() + 2.0
                while time.monotonic() < end:
                    sequence += 1
                    motor.publish_target(sequence * 0.01, 180, sequence, 0)
                    time.sleep(0.005)
            finally:
                motor.close()
                done.set()
                thread.join(timeout=2)
                server.close()
        gaps = [b - a for a, b in zip(writes, writes[1:])]
        self.assertGreaterEqual(len(gaps), 30)
        self.assertGreaterEqual(min(gaps), 0.050)
        self.assertLessEqual(sum(gaps) / len(gaps), 0.054)

    def test_result_sequence_correlation_and_no_false_acceptance(self):
        motor = StreamingMotorClient("unused", 5007)
        motor._pending.update({1: 0, 2: 0, 3: 0})
        for line in (b"TX ACK: OK", b"RESULT,99,OK", b"LAT,2,0,0,10,0",
                     b"RESULT,2,RECEIVED", b"RESULT,not-a-number,OK"):
            motor._accept_line(line)
        self.assertEqual(motor.snapshot().ack_sequence, 0)
        motor._accept_line(b"RESULT,1,FAILED,NO_ACK_OR_BUS_ERROR")
        self.assertEqual(motor.snapshot().consecutive_tx_failures, 1)
        motor._accept_line(b"RESULT,1,FAILED,NO_ACK_OR_BUS_ERROR")
        self.assertEqual(motor.snapshot().consecutive_tx_failures, 1)
        motor._accept_line(b"RESULT,2,OK")
        motor._accept_line(b"LAT,2,0,0,10,20")
        self.assertEqual(motor.snapshot().ack_sequence, 2)
        self.assertEqual(motor.snapshot().consecutive_tx_failures, 0)
        motor._accept_line(b"RESULT,3,SUPERSEDED")
        self.assertEqual(motor.snapshot().ack_sequence, 2)
        self.assertFalse(motor._pending)
        self.assertIn("RESULT,1,FAILED,NO_ACK_OR_BUS_ERROR", motor.drain_messages())

    def test_result_timeout_is_unknown_and_does_not_block_next_target(self):
        motor = StreamingMotorClient("unused", 5007)
        motor._pending[1] = 10
        motor._expire_results(13)
        self.assertIn("LOCAL_RESULT,1,UNKNOWN,RESULT_TIMEOUT", motor.drain_messages())
        self.assertEqual(motor.snapshot().consecutive_tx_failures, 0)
        self.assertIsNone(motor.snapshot().error)
        self.assertIn(1, motor._pending)
        self.assertFalse(motor.drain_messages())
        motor._expire_results(14)
        self.assertFalse(motor.drain_messages())
        motor._accept_line(b"RESULT,1,OK")
        self.assertEqual(motor.snapshot().ack_sequence, 1)
        self.assertNotIn(1, motor._pending)
        motor.publish_target(5, 180, 2, 0)
        self.assertEqual(motor._latest.sequence, 2)

    def test_legacy_results_still_supported_and_unsequenced_errors_not_guessed(self):
        motor = StreamingMotorClient("unused", 5007)
        motor._pending.update({1: 0, 2: 0})
        motor._accept_line(b"TX failed: no CAN ACK")
        self.assertEqual(set(motor._pending), {1, 2})
        motor._accept_line(b"TX_FAIL,1")
        motor._accept_line(b"LAT,2,0,0,10,20")
        self.assertEqual(motor.snapshot().ack_sequence, 2)
        self.assertIsNone(motor.snapshot().error)

    def test_latest_target_replaces_only_unsent_target(self):
        motor = StreamingMotorClient("unused", 5007)
        for seq in range(1, 101):
            motor.publish_target(seq, 180, seq, 0)
        messages = motor.drain_messages()
        self.assertEqual(len(messages), 99)
        self.assertIn("LOCAL_RESULT,1,SUPERSEDED", messages)
        self.assertEqual(motor._latest.sequence, 100)
        self.assertFalse(motor._pending)
        for value in (float("nan"), float("inf"), 1e308, 21474836.48):
            with self.assertRaises(ValueError):
                motor.publish_target(value, 180, 101, 0)
        with self.assertRaises(ValueError):
            motor.publish_target(0, 180, 100, 0)

    def test_position_only_updates_on_valid_telemetry(self):
        motor = StreamingMotorClient("unused", 5007)
        motor._accept_line(b"POS_CDEG,-1234")
        before = motor.snapshot()
        for line in (b"POS_CDEG,invalid", b"RX timeout", b"RESULT,1,FAILED,NO_ACK"):
            motor._accept_line(line)
        self.assertEqual(motor.snapshot().position_deg, -12.34)
        self.assertEqual(motor.snapshot().position_received_at, before.position_received_at)

    def test_partial_write_finishes_before_replacement_and_stop(self):
        sent = bytearray()
        motor = StreamingMotorClient("unused", 5007)
        motor.publish_target(1, 180, 1, 0)

        class PartialSocket:
            calls = 0

            def setsockopt(self, *args): pass
            def setblocking(self, *args): pass
            def close(self): pass

            def send(self, data):
                self.calls += 1
                if self.calls == 1:
                    sent.extend(data[:3])
                    for seq in range(2, 101):
                        motor.publish_target(seq, 180, seq, 0)
                    return 3
                if self.calls == 2:
                    raise BlockingIOError
                sent.extend(data[:3])
                if any(line.startswith(b"t 100.00 ") for line in sent.split(b"\n")[:-1]):
                    with motor._lock:
                        motor._send_stop = True
                        motor._closing.set()
                return min(3, len(data))

        with patch("streaming_motor.socket.create_connection", return_value=PartialSocket()), \
             patch("streaming_motor.select.select", side_effect=lambda r, w, e, t: ([], w, [])):
            motor._run()
        lines = bytes(sent).splitlines()
        targets = [line for line in lines if line.startswith(b"t ")]
        self.assertEqual(len(targets), 2)
        self.assertTrue(targets[0].startswith(b"t 1.00 180 1 "))
        self.assertTrue(targets[1].startswith(b"t 100.00 180 100 "))
        self.assertEqual(lines[-1], b"s")
        self.assertTrue(motor.snapshot().stop_written)
        self.assertEqual(motor.snapshot().ack_sequence, 0)

    def test_adoption_moves_socket_and_buffer_once(self):
        port = object.__new__(WifiMotorPort)
        port.is_open = True
        port._socket = socket.socket()
        port._buffer = bytearray(b"POS_CDEG,12345\n")
        motor = StreamingMotorClient.adopt(port, 100)
        self.assertFalse(port.is_open)
        self.assertEqual(motor._initial_bytes, b"POS_CDEG,12345\n")
        self.assertIsNone(motor.snapshot().position_received_at)
        self.assertEqual(motor.snapshot().position_deg, 100)
        with self.assertRaises(RuntimeError):
            port.detach_socket()
        motor.close()

    def test_continuous_targets_do_not_starve_position_polls(self):
        motor = StreamingMotorClient("unused", 5007)
        motor.publish_target(1, 180, 1, 0)
        lines = []
        clock = [0.0]
        sequence = [1]
        replies = []

        class Channel:
            def setsockopt(self, *args): pass
            def setblocking(self, *args): pass
            def close(self): pass
            def recv(self, size): return replies.pop(0)

            def send(self, data):
                lines.append(data)
                if data.startswith(b"t "):
                    seq = int(data.split()[3])
                    replies.append(f"RESULT,{seq},OK\n".encode())
                    sequence[0] += 1
                    motor.publish_target(sequence[0], 180, sequence[0], 0)
                elif data == b"p\n":
                    replies.append(b"POS_CDEG,0\n")
                if sequence[0] >= 11:
                    with motor._lock:
                        motor._send_stop = True
                        motor._closing.set()
                return len(data)

        def select_ready(r, w, e, timeout):
            clock[0] += 0.011
            return r if replies else [], w, []

        with patch.object(motor, "POLL_PERIOD_S", 0.01), \
             patch("streaming_motor.socket.create_connection", return_value=Channel()), \
             patch("streaming_motor.select.select", side_effect=select_ready), \
             patch("streaming_motor.time.monotonic", side_effect=lambda: clock[0]), \
             patch("streaming_motor.time.perf_counter", side_effect=lambda: clock[0]):
            motor._run()
        self.assertGreaterEqual(lines.count(b"p\n"), 5)
        self.assertEqual(lines[-1], b"s\n")

    def test_stop_backpressure_is_not_confirmation(self):
        motor = StreamingMotorClient("unused", 5007)
        motor._send_stop = True
        motor._closing.set()
        clock = [0.0]

        def blocked(*args):
            clock[0] += 0.05
            return [], [], []

        with patch("streaming_motor.socket.create_connection") as connect, \
             patch("streaming_motor.select.select", side_effect=blocked), \
             patch("streaming_motor.time.monotonic", side_effect=lambda: clock[0]), \
             patch("streaming_motor.time.perf_counter", side_effect=lambda: clock[0]):
            motor._run()
        self.assertFalse(motor.snapshot().stop_written)
        connect.return_value.send.assert_not_called()

    def test_silent_peer_cannot_build_an_unbounded_wire_backlog(self):
        motor = StreamingMotorClient("unused", 5007)
        motor.publish_target(1, 180, 1, 0)
        lines = []
        clock = [0.0]
        sequence = [1]

        class Channel:
            def setsockopt(self, *args): pass
            def setblocking(self, *args): pass
            def close(self): pass

            def send(self, data):
                lines.append(data)
                if data.startswith(b"t "):
                    sequence[0] += 1
                    motor.publish_target(sequence[0], 180, sequence[0], 0)
                return len(data)

        def ready(r, w, e, timeout):
            clock[0] += 0.05
            if clock[0] >= 3.0:
                with motor._lock:
                    motor._send_stop = True
                    motor._closing.set()
            return [], w, []

        with patch("streaming_motor.socket.create_connection", return_value=Channel()), \
             patch("streaming_motor.select.select", side_effect=ready), \
             patch("streaming_motor.time.monotonic", side_effect=lambda: clock[0]), \
             patch("streaming_motor.time.perf_counter", side_effect=lambda: clock[0]):
            motor._run()
        self.assertEqual(sum(line.startswith(b"t ") for line in lines), motor.MAX_INFLIGHT_TARGETS)
        self.assertEqual(lines.count(b"p\n"), 1)
        self.assertEqual(lines[-1], b"s\n")
        self.assertTrue(any("RESULT_TIMEOUT" in m for m in motor.drain_messages()))

    def test_due_poll_survives_socket_backpressure_and_newer_target(self):
        motor = StreamingMotorClient("unused", 5007)
        motor.publish_target(1, 180, 1, 0)
        lines = []
        clock = [0.0]
        selects = [0]

        class Channel:
            def setsockopt(self, *args): pass
            def setblocking(self, *args): pass
            def close(self): pass

            def send(self, data):
                lines.append(data)
                if data.startswith(b"t "):
                    motor.publish_target(2, 180, 2, 0)
                elif data == b"p\n":
                    with motor._lock:
                        motor._send_stop = True
                        motor._closing.set()
                return len(data)

        def ready(r, w, e, timeout):
            selects[0] += 1
            clock[0] += 0.02
            if selects[0] == 2:
                motor.publish_target(3, 180, 3, 0)
                return [], [], []
            return [], w, []

        with patch.object(motor, "POLL_PERIOD_S", 0.01), \
             patch("streaming_motor.socket.create_connection", return_value=Channel()), \
             patch("streaming_motor.select.select", side_effect=ready), \
             patch("streaming_motor.time.monotonic", side_effect=lambda: clock[0]), \
             patch("streaming_motor.time.perf_counter", side_effect=lambda: clock[0]):
            motor._run()
        self.assertTrue(lines[0].startswith(b"t 1.00 "))
        self.assertEqual(lines[1:], [b"p\n", b"s\n"])

    def test_ten_failed_commands_still_send_the_next_target_and_stop(self):
        listener = socket.socket()
        listener.bind(("127.0.0.1", 0))
        listener.listen()
        listener.settimeout(2)
        lines, errors = [], []
        stop = threading.Event()

        def peer():
            try:
                channel, _ = listener.accept()
                with channel:
                    channel.settimeout(0.05)
                    buffer = b""
                    while not stop.is_set():
                        try:
                            data = channel.recv(4096)
                        except socket.timeout:
                            continue
                        if not data:
                            break
                        buffer += data
                        while b"\n" in buffer:
                            line, buffer = buffer.split(b"\n", 1)
                            lines.append(line)
                            if line == b"p":
                                channel.sendall(b"POS_CDEG,10000\n")
                            elif line.startswith(b"t "):
                                seq = int(line.split()[3])
                                result = "FAILED,NO_ACK_OR_BUS_ERROR" if seq <= 10 else "OK"
                                # Split the result to exercise TCP packet framing.
                                reply = f"RESULT,{seq},{result}\n".encode()
                                channel.sendall(reply[:5])
                                channel.sendall(reply[5:])
            except BaseException as error:
                errors.append(error)

        worker = threading.Thread(target=peer)
        worker.start()
        motor = StreamingMotorClient("127.0.0.1", listener.getsockname()[1])
        try:
            motor.start()
            self.assertTrue(wait_until(lambda: motor.snapshot().position_deg == 100))
            for seq in range(1, 12):
                motor.publish_target(100 + seq, 180, seq, 123)
                self.assertTrue(wait_until(lambda: any(
                    line.startswith(f"t {100 + seq:.2f} 180 {seq} ".encode()) for line in lines)))
                self.assertTrue(wait_until(lambda: motor.snapshot().ack_sequence == 11
                    if seq == 11 else motor.snapshot().consecutive_tx_failures == seq))
            self.assertIsNone(motor.snapshot().error)
            self.assertTrue(motor.snapshot().connected)
            messages = motor.drain_messages()
            self.assertEqual(sum(m.startswith("RESULT,") for m in messages), 11)
            self.assertTrue(motor.close(send_stop=True))
            self.assertTrue(wait_until(lambda: b"s" in lines))
        finally:
            motor.close()
            stop.set()
            worker.join(2)
            listener.close()
        self.assertFalse(worker.is_alive())
        self.assertFalse(errors, errors)


    def test_stop_on_failure_latches_fifth_consecutive_failed_and_rejected_but_not_rx_timeout(self):
        # 12/17 user decision: FAILED stops only on the 5th in a row; REJECTED/TX_FAIL at once.
        for line, earlier in ((b"RESULT,7,FAILED,NO_ACK_OR_BUS_ERROR,cmd=0xA4", 4),
                              (b"RESULT,0,FAILED,TX_ABORTED,cmd=0x92", 4),
                              (b"RESULT,0,REJECTED,INVALID_COMMAND,cmd=0x00", 0),
                              (b"TX_FAIL,7", 0)):
            with self.subTest(line=line):
                motor = StreamingMotorClient("unused", 5007, stop_on_failure=True)
                motor._pending[7] = 0
                motor.publish_target(5, 180, 8, 0)
                for _ in range(earlier):
                    motor._accept_line(b"RESULT,0,FAILED,TX_ABORTED,cmd=0x92")
                    self.assertIsNone(motor.snapshot().fault)
                    self.assertIsNotNone(motor._latest)  # an isolated failure keeps following
                motor._accept_line(line)
                self.assertEqual(motor.snapshot().fault, line.decode())
                self.assertIsNone(motor._latest)
                messages = motor.drain_messages()
                self.assertIn("LOCAL_RESULT,8,CANCELLED", messages)
                motor.publish_target(6, 180, 9, 0)  # refused after the fault
                self.assertIsNone(motor._latest)
                motor._accept_line(b"RESULT,9,FAILED,NO_ACK_OR_BUS_ERROR")
                self.assertEqual(motor.snapshot().fault, line.decode())  # first wins
        motor = StreamingMotorClient("unused", 5007, stop_on_failure=True)
        for line in (b"RX timeout: cmd=0x92", b"Motor position read failed",
                     b"RESULT,3,SUPERSEDED,NEWER_MOTION,cmd=0xA4", b"RESULT,4,OK,CAN_TX_SUCCESS"):
            motor._accept_line(line)
        self.assertIsNone(motor.snapshot().fault)
        # An OK result in between resets the count: 4 + OK + 4 failures never stop.
        for line in [b"RESULT,0,FAILED,TX_ABORTED,cmd=0x92"] * 4 + [
                b"RESULT,0,OK,CAN_TX_SUCCESS,cmd=0x92"] + [
                b"RESULT,9,FAILED,NO_ACK_OR_BUS_ERROR,cmd=0xA4"] * 4:
            motor._accept_line(line)
        self.assertIsNone(motor.snapshot().fault)
        self.assertFalse(motor._buffer_would_fault(bytearray(b"RESULT,4,OK,CAN_TX_SUCCESS\n")))
        self.assertTrue(motor._buffer_would_fault(
            bytearray(b"RESULT,10,FAILED,NO_ACK_OR_BUS_ERROR,cmd=0xA4\n")))
        default = StreamingMotorClient("unused", 5007)
        default._accept_line(b"RESULT,1,FAILED,NO_ACK_OR_BUS_ERROR")
        self.assertIsNone(default.snapshot().fault)

    def test_stop_on_failure_latches_silent_result_and_unanswered_poll(self):
        motor = StreamingMotorClient("unused", 5007, stop_on_failure=True)
        motor._pending[1] = 10.0
        motor._expire_results(11.9)
        self.assertIsNone(motor.snapshot().fault)
        motor._expire_results(12.0)
        self.assertEqual(motor.snapshot().fault, "RESULT_TIMEOUT,1")
        motor = StreamingMotorClient("unused", 5007, stop_on_failure=True)
        motor._poll_inflight, motor._poll_sent_at = True, 10.0
        motor._expire_results(11.9)
        self.assertIsNone(motor.snapshot().fault)
        motor._expire_results(12.0)
        self.assertEqual(motor.snapshot().fault, "POSITION_READ_TIMEOUT")

    def test_fifth_consecutive_no_ack_writes_one_stop_and_no_further_motion(self):
        # Target 3 fails alone (reported, following continues); targets 6..10 fail in
        # a row and the 10th stops. Nothing is replayed.
        failing = {3, 6, 7, 8, 9, 10}
        listener = socket.create_server(("127.0.0.1", 0))
        listener.settimeout(2)
        lines, errors, failed = [], [], []
        stop = threading.Event()

        def peer():
            try:
                channel, _ = listener.accept()
                with channel:
                    channel.settimeout(0.05)
                    buffer = b""
                    while not stop.is_set():
                        try:
                            data = channel.recv(4096)
                        except socket.timeout:
                            continue
                        if not data:
                            break
                        buffer += data
                        while b"\n" in buffer:
                            line, buffer = buffer.split(b"\n", 1)
                            lines.append((time.perf_counter(), line))
                            if line == b"p":
                                channel.sendall(b"POS_CDEG,0\n")
                            elif line.startswith(b"t "):
                                seq = int(line.split()[3])
                                count = sum(entry[1].startswith(b"t ") for entry in lines)
                                if count in failing:
                                    failed.append(seq)
                                result = ("FAILED,NO_ACK_OR_BUS_ERROR" if count in failing
                                          else "OK,CAN_TX_SUCCESS")
                                channel.sendall(f"RESULT,{seq},{result},cmd=0xA4\n".encode())
                            elif line == b"s":
                                channel.sendall(b"Stop motor\nRESULT,0,OK,CAN_TX_SUCCESS,cmd=0x81\n")
            except BaseException as error:
                errors.append(error)

        worker = threading.Thread(target=peer)
        worker.start()
        motor = StreamingMotorClient("127.0.0.1", listener.getsockname()[1], stop_on_failure=True)
        motor._state = motor._state.__class__(position_deg=0.0)  # skip the startup poll
        try:
            motor.start()
            sequence, deadline = 0, time.monotonic() + 1.0
            while time.monotonic() < deadline:  # keep publishing like the follow loop
                sequence += 1
                motor.publish_target(sequence * 0.1, 180, sequence, 1)
                time.sleep(0.01)
            snapshot = motor.snapshot()
            self.assertEqual(len(failed), 6)
            self.assertEqual(snapshot.fault,
                             f"RESULT,{failed[-1]},FAILED,NO_ACK_OR_BUS_ERROR,cmd=0xA4")
            self.assertTrue(snapshot.stop_written)
            self.assertTrue(motor.close(send_stop=True))
        finally:
            motor.close()
            stop.set()
            worker.join(2)
            listener.close()
        self.assertFalse(errors, errors)
        wire = [line for _, line in lines]
        targets = [line for line in wire if line.startswith(b"t ")]
        self.assertEqual(len(targets), 10)  # nothing after the 5th consecutive failure
        self.assertEqual(len({line.split()[3] for line in targets}), 10)  # no replay
        self.assertEqual(wire.count(b"s"), 1)  # close() does not write a second stop
        self.assertEqual(int(wire[wire.index(b"s") - 1].split()[3]), failed[-1])
        failed_at = next(at for at, line in lines
                         if line.startswith(b"t ") and int(line.split()[3]) == failed[-1])
        stop_at = next(at for at, line in lines if line == b"s")
        self.assertLess(stop_at - failed_at, 0.05)


if __name__ == "__main__":
    unittest.main()
