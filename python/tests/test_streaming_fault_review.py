"""Deterministic socket schedules for the streaming fault policy."""

from collections import deque
from collections.abc import Callable
from dataclasses import dataclass
import socket
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from streaming_motor import StreamingMotorClient


NO_ACK = b"RESULT,1,FAILED,NO_ACK_OR_BUS_ERROR,cmd=0xA4\n"
POSITION_OK = b"RESULT,0,OK,CAN_TX_SUCCESS,cmd=0x92\n"
POSITION = b"POS_CDEG,123\n"


@dataclass
class SelectStep:
    elapsed: float = 0.001
    reply: bytes | None = None
    writable: bool = False
    max_write: int | None = None
    action: Callable[[], None] | None = None
    pause_after_receive: float = 0.0


class ScriptedSocket:
    def __init__(self, client, steps):
        self.client = client
        self.steps = deque(steps)
        self.step = SelectStep()
        self.now = 10.0
        self.next_clock_step = 0.0
        self.writes = []
        self.received = []
        self.select_waits = []
        self.closed = False

    def clock(self):
        self.now += self.next_clock_step
        self.next_clock_step = 0.0
        return self.now

    def select(self, readers, writers, exceptions, timeout):
        self.select_waits.append((self.now, timeout))
        self.step = self.steps.popleft() if self.steps else SelectStep(reply=b"")
        self.now += self.step.elapsed
        if self.step.action is not None:
            self.step.action()
        readable = readers if self.step.reply is not None else []
        writable = writers if self.step.writable else []
        return readable, writable, []

    def send(self, data):
        data = data[:self.step.max_write]
        self.writes.append((data, self.client.snapshot().fault))
        return len(data)

    def recv(self, size):
        self.received.append((self.now, self.step.reply))
        self.next_clock_step = self.step.pause_after_receive
        return self.step.reply

    def setsockopt(self, *args):
        pass

    def setblocking(self, value):
        pass

    def close(self):
        self.closed = True

    def lines(self):
        partial = bytearray()
        for data, fault in self.writes:
            for value in data:
                if value == ord("\n"):
                    yield partial.decode("ascii"), fault
                    partial.clear()
                else:
                    partial.append(value)


class StreamingFaultReviewTests(unittest.TestCase):
    def client(self, publish=False):
        client = StreamingMotorClient("127.0.0.1", 0, stop_on_failure=True)
        # Stop-path mechanics: one FAILED line is the fault trigger here. The 5-in-a-row
        # threshold itself is covered in test_streaming_motor / test_follow_soak_60s.
        client.MAX_CONSECUTIVE_CAN_FAILURES = 1
        if publish:
            client._accept_line(b"POS_CDEG,0")
            client.publish_target(1, 30, 1, 1)
        return client

    def run_socket(self, client, steps, initial_bytes=None):
        wire = ScriptedSocket(client, steps)
        if initial_bytes is not None:
            port = SimpleNamespace(detach_socket=lambda: (wire, initial_bytes))
            client = StreamingMotorClient.adopt(port, 0, stop_on_failure=True)
            client.MAX_CONSECUTIVE_CAN_FAILURES = 1  # see client()
            wire.client = client
            client.publish_target(1, 30, 1, 1)
        with patch("streaming_motor.socket.create_connection", return_value=wire), \
             patch("streaming_motor.select.select", side_effect=wire.select), \
             patch("streaming_motor.time.perf_counter", side_effect=wire.clock):
            client._run_stream()
        return wire

    def test_partial_target_must_not_complete_after_fault(self):
        client = self.client(publish=True)
        wire = self.run_socket(client, [
            SelectStep(writable=True, action=lambda: client.publish_target(2, 30, 2, 2)),
            SelectStep(elapsed=0.051),
            SelectStep(writable=True, max_write=2, reply=NO_ACK[:-1]),
            SelectStep(writable=True, reply=NO_ACK[-1:]),
        ])
        self.assertEqual([line.split()[3] for line, _ in wire.lines()], ["1"])
        self.assertEqual(wire.writes[-1], (b"t ", None))
        self.assertTrue(wire.closed)
        state = client.snapshot()
        self.assertEqual(state.fault, NO_ACK.decode().strip())
        self.assertFalse(state.stop_written)
        self.assertTrue(state.stop_via_disconnect)
        self.assertIn("LOCAL_RESULT,2,CANCELLED,PARTIAL_LINE_ABANDONED", client.drain_messages())

    def test_readable_no_ack_must_win_over_new_target(self):
        client = self.client(publish=True)
        wire = self.run_socket(client, [
            SelectStep(writable=True, action=lambda: client.publish_target(2, 30, 2, 2)),
            SelectStep(elapsed=0.051),
            SelectStep(writable=True, reply=NO_ACK),
            SelectStep(writable=True),
        ])
        commands = [line.split()[0] for line, _ in wire.lines()]
        self.assertEqual(commands, ["t", "s"])

    def test_close_during_fault_backpressure_must_complete_stop(self):
        client = self.client(publish=True)
        wire = self.run_socket(client, [
            SelectStep(writable=True),
            SelectStep(reply=NO_ACK),
            SelectStep(writable=True, max_write=1, action=lambda: client.close(send_stop=True)),
            SelectStep(elapsed=0.201),
            SelectStep(writable=True),
        ])
        self.assertEqual([line.split()[0] for line, _ in wire.lines()], ["t", "s"])
        self.assertTrue(client.snapshot().stop_written)
        self.assertFalse(client.snapshot().stop_via_disconnect)

    def test_close_without_fault_falls_back_after_one_second_of_backpressure(self):
        client = self.client(publish=True)
        wire = self.run_socket(client, [
            SelectStep(writable=True),
            SelectStep(action=lambda: client.close(send_stop=True)),
            SelectStep(writable=True, max_write=1),
            *[SelectStep(elapsed=0.1) for _ in range(12)],
        ])
        self.assertEqual([line.split()[0] for line, _ in wire.lines()], ["t"])
        self.assertEqual(wire.writes[-1], (b"s", None))
        self.assertTrue(wire.closed)
        self.assertGreaterEqual(wire.now, 11.0)
        self.assertLess(wire.now, 11.12)
        state = client.snapshot()
        self.assertIsNone(state.fault)
        self.assertFalse(state.stop_written)
        self.assertTrue(state.stop_via_disconnect)

    def test_partial_stop_cannot_complete_when_select_returns_after_deadline(self):
        client = self.client(publish=True)
        wire = self.run_socket(client, [
            SelectStep(writable=True),
            SelectStep(reply=NO_ACK),
            SelectStep(writable=True, max_write=1),
            SelectStep(elapsed=0.980),
            SelectStep(elapsed=0.050, writable=True),
        ])
        deadline = wire.received[0][0] + client.STOP_WRITE_TIMEOUT_S
        late_select_started, late_select_timeout = wire.select_waits[4]
        self.assertLess(late_select_started, deadline)
        self.assertAlmostEqual(
            late_select_timeout, min(client.IO_POLL_S, deadline - late_select_started)
        )
        self.assertGreater(wire.now, deadline)
        self.assertEqual([line.split()[0] for line, _ in wire.lines()], ["t"])
        self.assertEqual(wire.writes[-1], (b"s", NO_ACK.decode().strip()))
        self.assertTrue(wire.closed)
        state = client.snapshot()
        self.assertEqual(state.fault, NO_ACK.decode().strip())
        self.assertFalse(state.stop_written)
        self.assertTrue(state.stop_via_disconnect)

    def test_close_while_writing_fault_stop_preserves_oversized_line_error(self):
        client = self.client(publish=True)
        oversized = b"x" * (client.MAX_LINE_BYTES + 1) + b"\n"
        wire = self.run_socket(client, [
            SelectStep(writable=True),
            SelectStep(reply=NO_ACK + oversized),
            SelectStep(writable=True, action=lambda: client.close(send_stop=True)),
        ])
        self.assertEqual([line.split()[0] for line, _ in wire.lines()], ["t", "s"])
        self.assertEqual(b"".join(data for data, fault in wire.writes if fault), b"s\n")
        self.assertTrue(wire.closed)
        state = client.snapshot()
        self.assertEqual(state.fault, NO_ACK.decode().strip())
        self.assertEqual(state.error, client.OVERSIZED_LINE)
        self.assertTrue(state.stop_written)
        self.assertFalse(state.stop_via_disconnect)

    def test_bad_trailing_line_must_not_discard_an_already_latched_stop(self):
        client = self.client(publish=True)
        oversized = b"x" * (client.MAX_LINE_BYTES + 1) + b"\n"
        wire = self.run_socket(client, [
            SelectStep(writable=True, action=lambda: client.publish_target(2, 30, 2, 2)),
            SelectStep(elapsed=0.051),
            SelectStep(writable=True, reply=NO_ACK + oversized),
            SelectStep(writable=True, max_write=1),
            SelectStep(writable=True, action=lambda: client.publish_target(3, 30, 3, 3)),
        ])
        self.assertEqual([line.split()[0] for line, _ in wire.lines()], ["t", "s"])
        self.assertEqual(b"".join(data for data, fault in wire.writes if fault), b"s\n")
        state = client.snapshot()
        self.assertEqual(state.fault, NO_ACK.decode().strip())
        self.assertEqual(state.error, client.OVERSIZED_LINE)
        self.assertTrue(state.stop_written)
        self.assertFalse(state.stop_via_disconnect)

    def test_buffered_poll_reply_must_win_over_timeout(self):
        client = self.client()
        wire = self.run_socket(client, [
            SelectStep(writable=True, reply=POSITION_OK),
            SelectStep(elapsed=1.99, reply=POSITION, pause_after_receive=0.02),
            SelectStep(writable=True),
        ])
        self.assertIsNone(client.snapshot().fault, list(wire.lines()))
        self.assertEqual(client.snapshot().position_deg, 1.23)

    def test_buffered_motion_result_must_win_over_timeout(self):
        client = self.client(publish=True)
        wire = self.run_socket(client, [
            SelectStep(writable=True),
            SelectStep(elapsed=1.99, reply=b"RESULT,1,OK,CAN_TX_SUCCESS,cmd=0xA4\n",
                       pause_after_receive=0.02),
            SelectStep(writable=True),
        ])
        self.assertIsNone(client.snapshot().fault, list(wire.lines()))
        self.assertEqual(client.snapshot().ack_sequence, 1)

    def test_delayed_position_reply_and_normal_close_over_loopback(self):
        with socket.create_server(("127.0.0.1", 0)) as listener:
            listener.settimeout(2)
            client = StreamingMotorClient(*listener.getsockname(), stop_on_failure=True)
            client.start()
            try:
                connection, _ = listener.accept()
                with connection, connection.makefile("rb") as commands:
                    connection.settimeout(2)
                    self.assertEqual(commands.readline(), b"p\n")
                    connection.sendall(POSITION_OK)
                    time.sleep(1.5)
                    connection.sendall(POSITION)
                    end = time.perf_counter() + 1
                    while client.snapshot().position_deg is None and time.perf_counter() < end:
                        time.sleep(0.005)
                    self.assertEqual(client.snapshot().position_deg, 1.23)
                    self.assertIsNone(client.snapshot().fault)
                    start = time.perf_counter()
                    self.assertTrue(client.close(send_stop=True))
                    self.assertLess(time.perf_counter() - start, 0.2)
                    self.assertEqual(commands.read(), b"s\n")
            finally:
                if client.snapshot().connected:
                    client.close()
        self.assertFalse(client.snapshot().connected)
        self.assertFalse(client.snapshot().stop_via_disconnect)

    def test_fault_and_close_during_partial_stop_send_exactly_one_stop(self):
        client = self.client(publish=True)
        wire = self.run_socket(client, [
            SelectStep(writable=True),
            SelectStep(reply=NO_ACK),
            SelectStep(writable=True, max_write=1, reply=NO_ACK,
                       action=lambda: client.close(send_stop=True)),
            SelectStep(writable=True, action=lambda: client.publish_target(2, 30, 2, 2)),
        ])
        self.assertEqual([line.split()[0] for line, _ in wire.lines()], ["t", "s"])
        self.assertTrue(client.snapshot().stop_written)
        self.assertEqual(b"".join(data for data, fault in wire.writes if fault), b"s\n")

    def test_adopt_parses_buffered_failure_before_any_target_or_poll(self):
        wire = self.run_socket(self.client(), [SelectStep(writable=True)],
                               initial_bytes=b"CAN started: 1 Mbps, standard ID 0x141\r\n" + NO_ACK)
        self.assertEqual(list(wire.lines()), [("s", NO_ACK.decode().strip())])

    def test_adopt_accepts_boot_messages_and_successful_position(self):
        initial = (b"MF5015V2 Wi-Fi/CAN sample base (D6 TX, D7 RX; n=A8, t=A4)\r\n"
                   b"CAN controller ready; waiting for a real transmission result.\r\n"
                   + POSITION_OK + POSITION)
        wire = self.run_socket(self.client(), [SelectStep(writable=True)], initial_bytes=initial)
        self.assertIsNone(wire.client.snapshot().fault)
        self.assertEqual(wire.client.snapshot().position_deg, 1.23)
        self.assertEqual([line.split()[0] for line, _ in wire.lines()], ["t"])

    def test_superseded_lat_and_firmware_rx_timeouts_do_not_fault(self):
        client = self.client(publish=True)
        wire = self.run_socket(client, [
            SelectStep(writable=True, action=lambda: client.publish_target(2, 30, 2, 2)),
            SelectStep(elapsed=0.051, reply=b"RESULT,1,SUPERSEDED,NEWER_MOTION,cmd=0xA4\n"),
            SelectStep(writable=True),
            SelectStep(reply=b"LAT,2,2,3,100,101\nRX timeout: cmd=0xA4\n"),
            SelectStep(elapsed=1.0),
            SelectStep(writable=True, reply=POSITION_OK + b"RX timeout: cmd=0x92\n"
                       b"Motor position read failed\r\n"),
            SelectStep(elapsed=2.01),
            SelectStep(writable=True, reply=POSITION_OK + POSITION),
        ])
        state = client.snapshot()
        self.assertIsNone(state.fault)
        self.assertEqual(state.ack_sequence, 2)
        self.assertEqual(state.position_deg, 1.23)
        self.assertEqual([line.split()[0] for line, _ in wire.lines()], ["t", "t", "p", "p"])

    def test_sequence_zero_failed_position_read_latches_and_stops(self):
        client = self.client()
        failure = b"RESULT,0,FAILED,NO_ACK_OR_BUS_ERROR,cmd=0x92\n"
        wire = self.run_socket(client, [
            SelectStep(writable=True, reply=failure + b"Motor position read failed\r\n"),
            SelectStep(writable=True),
        ])
        self.assertEqual(client.snapshot().fault, failure.decode().strip())
        self.assertEqual([line for line, _ in wire.lines()], ["p", "s"])

    def test_pos_cdeg_later_than_two_seconds_stops_even_after_poll_ack(self):
        client = self.client()
        wire = self.run_socket(client, [
            SelectStep(writable=True, reply=POSITION_OK),
            SelectStep(elapsed=2.01),
            SelectStep(writable=True, reply=POSITION),
        ])
        self.assertEqual(client.snapshot().fault, "POSITION_READ_TIMEOUT")
        self.assertEqual([line for line, _ in wire.lines()], ["p", "s"])


if __name__ == "__main__":
    unittest.main()
