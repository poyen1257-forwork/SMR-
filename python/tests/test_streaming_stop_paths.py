"""Developer tests for the fault/close stop paths (BUG-07, -09, -11, -13, -14, -16); no hardware."""

from collections import deque
from dataclasses import dataclass
import unittest
from unittest.mock import patch

from streaming_motor import StreamingMotorClient


NO_ACK = b"RESULT,1,FAILED,NO_ACK_OR_BUS_ERROR,cmd=0xA4\n"


@dataclass
class Step:
    elapsed: float = 0.001
    reply: bytes | None = None
    writable: bool = False
    max_write: int | None = None
    action: object = None


class Wire:
    """select/send/recv script; a step's reply is what is readable at that select."""

    def __init__(self, steps):
        self.steps = deque(steps)
        self.step = Step()
        self.now = 10.0
        self.data = bytearray()
        self.closed = False
        self.timeouts = []

    def clock(self):
        return self.now

    def select(self, readers, writers, exceptions, timeout):
        self.timeouts.append(timeout)
        self.step = self.steps.popleft() if self.steps else Step(reply=b"")
        self.now += self.step.elapsed
        if self.step.action is not None:
            self.step.action()
        return (readers if self.step.reply is not None else [],
                writers if self.step.writable else [], [])

    def send(self, data):
        data = data[:self.step.max_write]
        self.data.extend(data)
        return len(data)

    def recv(self, size):
        return self.step.reply

    def setsockopt(self, *args):
        pass

    def setblocking(self, value):
        pass

    def close(self):
        self.closed = True


def run(client, steps):
    wire = Wire(steps)
    with patch("streaming_motor.socket.create_connection", return_value=wire), \
         patch("streaming_motor.select.select", side_effect=wire.select), \
         patch("streaming_motor.time.perf_counter", side_effect=wire.clock):
        client._run_stream()
    return wire


def armed_client():
    client = StreamingMotorClient("127.0.0.1", 0, stop_on_failure=True)
    # Stop-path mechanics: one FAILED line is the fault trigger here. The 5-in-a-row
    # threshold itself is covered in test_streaming_motor / test_follow_soak_60s.
    client.MAX_CONSECUTIVE_CAN_FAILURES = 1
    client._accept_line(b"POS_CDEG,0")
    client.publish_target(1, 30, 1, 1)
    return client


class StopPathTests(unittest.TestCase):
    def test_fault_after_partial_motion_prefix_abandons_line_and_closes(self):
        """BUG-07: a written t prefix is never completed after a fault."""
        client = armed_client()
        wire = run(client, [
            Step(writable=True,                           # t1 complete
                 action=lambda: client.publish_target(2, 30, 2, 2)),
            Step(elapsed=0.051),
            Step(writable=True, max_write=2),             # t2 prefix only
            Step(reply=NO_ACK),                           # fault for t1
            Step(writable=True), Step(writable=True),     # must not complete t2
        ])
        lines = bytes(wire.data).split(b"\n")
        self.assertEqual(len(lines), 2, wire.data)        # one complete line + prefix
        self.assertTrue(lines[0].startswith(b"t 1.00 30 1 "))
        self.assertEqual(lines[1], b"t ")                 # unterminated, never parsed
        self.assertTrue(wire.closed)
        state = client.snapshot()
        self.assertEqual(state.fault, NO_ACK.decode().strip())
        self.assertFalse(state.stop_written)
        self.assertTrue(state.stop_via_disconnect)
        self.assertIn("LOCAL_RESULT,2,CANCELLED,PARTIAL_LINE_ABANDONED", client.drain_messages())

    def test_stop_write_is_bounded_and_reports_disconnect_fallback(self):
        """BUG-09: a stop that cannot be completed ends at the shared bound."""
        client = armed_client()
        steps = [Step(writable=True), Step(reply=NO_ACK), Step(writable=True, max_write=1)]
        steps += [Step(elapsed=0.1)] * 12                 # 1.2 s of backpressure
        wire = run(client, steps)
        self.assertEqual(bytes(wire.data).split(b"\n")[-1], b"s")
        self.assertTrue(wire.closed)
        self.assertFalse(client.snapshot().stop_written)
        self.assertTrue(client.snapshot().stop_via_disconnect)
        self.assertIsNone(client.snapshot().error)
        self.assertFalse(client.close(send_stop=True))

    def test_oversized_line_after_real_no_ack_still_writes_one_stop(self):
        """BUG-11 with causal order: NO_ACK + oversized line after t was written."""
        client = armed_client()
        oversized = b"x" * (client.MAX_LINE_BYTES + 1) + b"\n"
        wire = run(client, [
            Step(writable=True),
            Step(reply=NO_ACK + oversized),
            Step(writable=True),
        ])
        commands = [line.split()[0] for line in bytes(wire.data).split(b"\n") if line]
        self.assertEqual(commands, [b"t", b"s"])
        state = client.snapshot()
        self.assertEqual(state.fault, NO_ACK.decode().strip())   # first fault kept
        self.assertTrue(state.stop_written)
        self.assertFalse(state.stop_via_disconnect)
        self.assertEqual(state.error, client.OVERSIZED_LINE)

    def test_oversized_line_alone_latches_protocol_fault_and_stops(self):
        client = armed_client()
        wire = run(client, [
            Step(writable=True),
            Step(reply=b"y" * (client.MAX_LINE_BYTES + 1)),
            Step(writable=True),
        ])
        self.assertEqual(bytes(wire.data).split(b"\n")[-2:], [b"s", b""])
        self.assertEqual(client.snapshot().fault, f"PROTOCOL_ERROR,{client.OVERSIZED_LINE}")

    def test_default_client_still_raises_on_oversized_line_without_stop(self):
        client = StreamingMotorClient("127.0.0.1", 0)
        client._accept_line(b"POS_CDEG,0")
        wire = run(client, [Step(reply=b"z" * (client.MAX_LINE_BYTES + 1) + b"\n"),
                            Step(writable=True)])
        self.assertEqual(bytes(wire.data), b"")
        self.assertEqual(client.snapshot().error, client.OVERSIZED_LINE)
        self.assertFalse(client.snapshot().stop_via_disconnect)


    def test_late_select_return_does_not_complete_stop_after_budget(self):
        """BUG-13: select returns writable 31 ms after the 1 s budget: no late write."""
        client = armed_client()
        wire = run(client, [
            Step(writable=True),                          # t1 at 10.001
            Step(reply=NO_ACK),                           # fault; budget ends 11.002
            Step(writable=True, max_write=1),             # "s" only
            Step(elapsed=0.980),                          # backpressure, now 10.983
            Step(elapsed=0.050, writable=True),           # scheduler delay, now 11.033
        ])
        self.assertEqual(bytes(wire.data).split(b"\n")[-1], b"s")   # newline never sent
        self.assertTrue(wire.closed)
        state = client.snapshot()
        self.assertFalse(state.stop_written)
        self.assertTrue(state.stop_via_disconnect)
        # Every wait while the stop was owed stayed inside the remaining budget.
        self.assertLessEqual(wire.timeouts[3], 11.002 - 10.003 + 1e-9)
        self.assertLessEqual(wire.timeouts[4], 11.002 - 10.983 + 1e-9)

    def test_completed_stop_keeps_reading_without_budget_close(self):
        """BUG-13 guard: after s is written the stream is not closed by the budget."""
        client = armed_client()
        wire = run(client, [
            Step(writable=True), Step(reply=NO_ACK), Step(writable=True),  # t1, fault, s
            *[Step(elapsed=0.5, reply=b"POS_CDEG,100\n") for _ in range(4)],
        ])                                                # then the script reports EOF
        state = client.snapshot()
        self.assertTrue(state.stop_written)
        self.assertFalse(state.stop_via_disconnect)
        self.assertEqual(state.position_deg, 1.0)          # read 2 s after the fault
        self.assertEqual(state.error, "ESP32 Wi-Fi connection closed")
        self.assertTrue(all(t == client.IO_POLL_S for t in wire.timeouts[3:]))

    def test_protocol_error_is_kept_when_close_runs_during_stop(self):
        """BUG-14: close(send_stop=True) during the bounded stop keeps OVERSIZED_LINE."""
        client = armed_client()
        oversized = b"x" * (client.MAX_LINE_BYTES + 1) + b"\n"
        wire = run(client, [
            Step(writable=True),
            Step(reply=NO_ACK + oversized),
            Step(writable=True, action=lambda: client.close(send_stop=True)),
        ])
        self.assertEqual(bytes(wire.data).count(b"s\n"), 1)
        state = client.snapshot()
        self.assertEqual(state.fault, NO_ACK.decode().strip())
        self.assertTrue(state.stop_written)
        self.assertEqual(state.error, client.OVERSIZED_LINE)

    def test_protocol_error_wins_over_eof_during_close(self):
        """BUG-16: EOF while only "s" is written, close() running: keep OVERSIZED_LINE."""
        client = armed_client()
        oversized = b"x" * (client.MAX_LINE_BYTES + 1) + b"\n"
        wire = run(client, [
            Step(writable=True),
            Step(reply=NO_ACK + oversized),
            Step(writable=True, max_write=1),
            Step(reply=b"", action=lambda: client.close(send_stop=True)),
        ])
        self.assertEqual(bytes(wire.data).split(b"\n")[-1], b"s")
        self.assertTrue(wire.closed)
        state = client.snapshot()
        self.assertEqual(state.fault, NO_ACK.decode().strip())
        self.assertFalse(state.stop_written)
        self.assertTrue(state.stop_via_disconnect)
        self.assertEqual(state.error, client.OVERSIZED_LINE)

    def test_protocol_error_wins_over_eof_without_close(self):
        """BUG-16 variant: EOF before the stop completes, no close(): still OVERSIZED_LINE."""
        client = armed_client()
        oversized = b"x" * (client.MAX_LINE_BYTES + 1) + b"\n"
        run(client, [
            Step(writable=True),
            Step(reply=NO_ACK + oversized),
            Step(writable=True, max_write=1),
            Step(reply=b""),
        ])
        state = client.snapshot()
        self.assertTrue(state.stop_via_disconnect)
        self.assertEqual(state.error, client.OVERSIZED_LINE)

    def test_eof_without_protocol_error_is_still_reported(self):
        """BUG-16 guard: a plain EOF (no protocol error) keeps its own message."""
        client = armed_client()
        run(client, [Step(writable=True), Step(reply=b"")])
        self.assertEqual(client.snapshot().error, "ESP32 Wi-Fi connection closed")


if __name__ == "__main__":
    unittest.main()
