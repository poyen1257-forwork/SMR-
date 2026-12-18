"""Latest-target Wi-Fi transport; OK results never gate publishing a target.

With stop_on_failure, 5 consecutive FAILED CAN results, any REJECTED result,
or a silent ESP stops. An isolated FAILED is reported only and never replayed.
"""

from __future__ import annotations

import contextlib
import math
import select
import socket
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass, replace


@contextlib.contextmanager
def fine_timer_resolution():
    """Use 1 ms Windows timers while streaming.

    The default 15.6 ms tick turns select(0.002) into ~16 ms waits, so a 50 ms
    target period became 53-70 ms on the wire (measured LAT, 2026-12-16).
    """
    winmm = None
    if sys.platform == "win32":
        try:
            import ctypes
            winmm = ctypes.WinDLL("winmm")
            if winmm.timeBeginPeriod(1) != 0:
                winmm = None
        except (OSError, AttributeError):
            winmm = None
    try:
        yield
    finally:
        if winmm is not None:
            winmm.timeEndPeriod(1)


@dataclass(frozen=True)
class MotorSnapshot:
    connected: bool = False
    position_deg: float | None = None
    position_received_at: float | None = None
    ack_sequence: int = 0
    consecutive_tx_failures: int = 0
    error: str | None = None
    stop_written: bool = False
    # First CAN failure / silent ESP while stop_on_failure is set; latched.
    fault: str | None = None
    # A requested stop line was not completely written and the connection was
    # closed instead: the firmware discards the unterminated line and its
    # disconnect protection (on_control_lost) must stop the motor. Unconfirmed.
    stop_via_disconnect: bool = False


@dataclass(frozen=True)
class Target:
    position_cdeg: int
    speed_dps: int
    sequence: int
    imu_ns: int

    def encode(self) -> bytes:
        return (f"t {self.position_cdeg / 100:.2f} {self.speed_dps} "
                f"{self.sequence} {self.imu_ns} {time.time_ns()}\n").encode("ascii")


class StreamingMotorClient:
    """One socket owner, one replaceable target, no synchronous CAN transaction."""

    POLL_PERIOD_S = 1.0
    TARGET_PERIOD_S = 0.05
    IO_POLL_S = 0.002
    RESULT_TIMEOUT_S = 2.0
    MAX_INFLIGHT_TARGETS = 4
    MAX_LINE_BYTES = 4096
    # Fault stop and close(send_stop=True) share this bound for writing `s\n`.
    STOP_WRITE_TIMEOUT_S = 1.0
    OVERSIZED_LINE = "ESP32 sent an oversized response line"
    # 12/17 user decision: an isolated CAN failure is reported only (the next 50 ms
    # target supersedes it); this many FAILED results in a row stop the motor.
    MAX_CONSECUTIVE_CAN_FAILURES = 5

    def __init__(self, host: str, port: int, stop_on_failure: bool = False) -> None:
        self.address = (host, port)
        # When set, MAX_CONSECUTIVE_CAN_FAILURES FAILED results in a row (any command,
        # reset by an OK result), any REJECTED/TX_FAIL result, a motion result missing for
        # RESULT_TIMEOUT_S, or a position read unanswered for RESULT_TIMEOUT_S
        # latches `fault`, drops the unsent target, refuses new targets and writes
        # one `s` from this thread at once (no main-loop round trip).
        self.stop_on_failure = stop_on_failure
        self._poll_sent_at: float | None = None
        self._lock = threading.Lock()
        self._state = MotorSnapshot()
        self._latest: Target | None = None
        self._messages: deque[str] = deque()
        self._pending: dict[int, float] = {}
        self._unknown_sequences: set[int] = set()
        self._poll_inflight = False
        self._consecutive_can_failures = 0
        self._closing = threading.Event()
        self._send_stop = False
        self._channel: socket.socket | None = None
        self._initial_bytes = b""
        self._last_sequence = 0
        self._thread = threading.Thread(target=self._run, name="motor-wifi-stream", daemon=True)

    @classmethod
    def adopt(cls, port, initial_position_deg: float,
              stop_on_failure: bool = False) -> StreamingMotorClient:
        """Transfer a startup connection once; the old port must not read it again."""
        client = cls("adopted", 0, stop_on_failure=stop_on_failure)
        client._channel, client._initial_bytes = port.detach_socket()
        client._state = MotorSnapshot(position_deg=initial_position_deg)
        return client

    def start(self) -> None:
        self._thread.start()

    def snapshot(self) -> MotorSnapshot:
        with self._lock:
            return self._state

    def publish_target(self, position_deg: float, speed_dps: int,
                       sequence: int, imu_ns: int) -> None:
        if not math.isfinite(position_deg) or not 1 <= speed_dps <= 720:
            raise ValueError("Motor target must be finite; speed must be 1..720 dps")
        scaled = position_deg * 100
        if not math.isfinite(scaled) or not -(1 << 31) <= scaled <= (1 << 31) - 1:
            raise ValueError("Motor target is outside the signed 32-bit CAN position range")
        cdeg = int(math.copysign(math.floor(abs(scaled) + 0.5), scaled))
        if not -(1 << 31) <= cdeg < (1 << 31):
            raise ValueError("Motor target is outside the signed 32-bit CAN position range")
        if not 1 <= sequence <= 0xFFFFFFFF or not 0 <= imu_ns <= 0xFFFFFFFFFFFFFFFF:
            raise ValueError("Sequence or IMU timestamp is outside the wire range")
        with self._lock:
            if self._closing.is_set() or self._state.fault is not None:
                return
            if sequence <= self._last_sequence:
                raise ValueError("Target sequences must increase")
            self._last_sequence = sequence
            if self._latest is not None:
                self._messages.append(f"LOCAL_RESULT,{self._latest.sequence},SUPERSEDED")
            self._latest = Target(cdeg, speed_dps, sequence, imu_ns)

    def drain_messages(self) -> list[str]:
        with self._lock:
            messages = list(self._messages)
            self._messages.clear()
            return messages

    def close(self, send_stop: bool = False) -> bool:
        with self._lock:
            if self._latest is not None:
                self._messages.append(f"LOCAL_RESULT,{self._latest.sequence},CANCELLED")
            self._latest = None
            self._send_stop = send_stop
            self._closing.set()
        if self._thread.ident is not None:
            self._thread.join(timeout=2.0)
        elif self._channel is not None:
            self._channel.close()
            self._channel = None
        # A written stop is not confirmation of CAN acceptance or physical stop.
        return not send_stop or self.snapshot().stop_written

    def _latch_fault_locked(self, reason: str) -> None:
        """Caller holds the lock. First fault wins; later ones are telemetry only."""
        if not self.stop_on_failure or self._state.fault is not None:
            return
        self._state = replace(self._state, fault=reason)
        if self._latest is not None:
            self._messages.append(f"LOCAL_RESULT,{self._latest.sequence},CANCELLED")
            self._latest = None
        self._messages.append(f"LOCAL_FAULT,{reason},STOP_REQUESTED")

    def _accept_line(self, line: bytes) -> None:
        response = line.decode("utf-8", errors="replace").strip()
        if not response:
            return
        with self._lock:
            self._messages.append(response)
            fields = response.split(",")
            # CAN results of any command (motion, p, r or s; sequence 0 included) are
            # counted; failures are never replayed. REJECTED/TX_FAIL stop at once.
            self._consecutive_can_failures = self._next_failure_count(
                fields, self._consecutive_can_failures)
            if self._would_latch(fields, self._consecutive_can_failures):
                self._latch_fault_locked(response)
            try:
                if fields[0] == "POS_CDEG" and len(fields) == 2:
                    position = int(fields[1]) / 100.0
                    if math.isfinite(position):
                        self._state = replace(self._state, position_deg=position,
                                              position_received_at=time.monotonic())
                        self._poll_inflight = False
                    return
                if response.startswith(("Motor position read failed", "Position response timeout")):
                    self._poll_inflight = False
                sequence = None
                result = None
                if fields[0] == "RESULT" and len(fields) >= 3:
                    sequence, result = int(fields[1]), fields[2]
                    if result not in ("OK", "FAILED", "SUPERSEDED", "REJECTED"):
                        return
                elif fields[0] == "LAT" and len(fields) == 6:
                    sequence, result = int(fields[1]), "OK"
                    if int(fields[5]) <= 0:
                        return
                elif fields[0] == "TX_FAIL" and len(fields) == 2:
                    sequence, result = int(fields[1]), "FAILED"
                # Unsequenced legacy ACK/errors stay visible, but are not assigned to a move.
                if sequence is None or sequence not in self._pending:
                    return
                self._pending.pop(sequence)
                self._unknown_sequences.discard(sequence)
                if result == "OK":
                    self._state = replace(self._state,
                                          ack_sequence=max(sequence, self._state.ack_sequence),
                                          consecutive_tx_failures=0)
                elif result in ("FAILED", "REJECTED"):
                    self._state = replace(self._state,
                                          consecutive_tx_failures=self._state.consecutive_tx_failures + 1)
            except (ValueError, OverflowError):
                return

    def _expire_results(self, now: float) -> None:
        with self._lock:
            expired = [seq for seq, sent_at in self._pending.items()
                       if now - sent_at >= self.RESULT_TIMEOUT_S
                       and seq not in self._unknown_sequences]
            for seq in expired:
                # A timeout cannot prove remote consumption. Keep its window slot
                # occupied until a real result arrives, avoiding a growing TCP backlog.
                self._unknown_sequences.add(seq)
                # Silence is ambiguous, not evidence that the motor rejected the move.
                self._messages.append(f"LOCAL_RESULT,{seq},UNKNOWN,RESULT_TIMEOUT")
                self._latch_fault_locked(f"RESULT_TIMEOUT,{seq}")
            if (self._poll_inflight and self._poll_sent_at is not None
                    and now - self._poll_sent_at >= self.RESULT_TIMEOUT_S):
                # Without an answer no further p is sent, so the 1 s readback and
                # the firmware lease refresh would silently end.
                self._latch_fault_locked("POSITION_READ_TIMEOUT")

    def _run(self) -> None:
        with fine_timer_resolution():
            self._run_stream()

    @staticmethod
    def _is_failure_line(fields: list[str]) -> bool:
        return ((fields[0] == "RESULT" and len(fields) >= 3 and fields[2] in ("FAILED", "REJECTED"))
                or (fields[0] == "TX_FAIL" and len(fields) == 2))

    @staticmethod
    def _next_failure_count(fields: list[str], count: int) -> int:
        if fields[0] == "RESULT" and len(fields) >= 3:
            if fields[2] == "FAILED":
                return count + 1
            if fields[2] == "OK":
                return 0
        return count

    def _would_latch(self, fields: list[str], count: int) -> bool:
        return self._is_failure_line(fields) and (
            fields[0] != "RESULT" or fields[2] != "FAILED"
            or count >= self.MAX_CONSECUTIVE_CAN_FAILURES)

    def _buffer_would_fault(self, incoming: bytearray) -> bool:
        """True if applying the buffered lines would latch a fault (read-only check)."""
        if not self.stop_on_failure:
            return False
        lines = bytes(incoming).split(b"\n")
        if len(lines[-1]) > self.MAX_LINE_BYTES:
            return True
        count = self._consecutive_can_failures
        for line in lines[:-1]:
            if len(line) > self.MAX_LINE_BYTES:
                return True
            fields = line.decode("utf-8", errors="replace").strip().split(",")
            count = self._next_failure_count(fields, count)
            if self._would_latch(fields, count):
                return True
        return False

    def _ingest(self, incoming: bytearray, now: float, next_poll: float) -> tuple[float, str | None]:
        """Parse every complete buffered line; return (next_poll, protocol_error)."""
        while b"\n" in incoming:
            line, _, rest = incoming.partition(b"\n")
            if len(line) > self.MAX_LINE_BYTES:
                incoming.clear()
                return next_poll, self.OVERSIZED_LINE
            incoming[:] = rest
            self._accept_line(line)
            if line.startswith(b"POS_CDEG,"):
                next_poll = now + self.POLL_PERIOD_S
        if len(incoming) > self.MAX_LINE_BYTES:
            incoming.clear()
            return next_poll, self.OVERSIZED_LINE
        return next_poll, None

    def _ingest_or_fault(self, incoming: bytearray, now: float,
                         next_poll: float) -> tuple[float, str | None]:
        next_poll, protocol_error = self._ingest(incoming, now, next_poll)
        if protocol_error is not None:
            if not self.stop_on_failure:
                raise ValueError(protocol_error)
            # Keep the first fault (lines before the bad one were applied) and
            # give the latched stop its bounded write chance before failing.
            with self._lock:
                self._latch_fault_locked(f"PROTOCOL_ERROR,{protocol_error}")
        return next_poll, protocol_error

    def _faulted(self) -> bool:
        with self._lock:
            return self._state.fault is not None

    def _run_stream(self) -> None:
        channel = self._channel
        outgoing, offset = b"", 0
        target: Target | None = None
        incoming = bytearray(self._initial_bytes)
        next_poll = (time.perf_counter() + self.POLL_PERIOD_S
                     if self.snapshot().position_deg is not None else 0.0)
        next_target_at = 0.0
        last_was_target = False
        closing_deadline = None
        stop_started = stop_wanted = False
        stop_deadline = None
        protocol_error = None
        try:
            if channel is None:
                channel = socket.create_connection(self.address, timeout=1.0)
            channel.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            channel.setblocking(False)
            with self._lock:
                self._state = replace(self._state, connected=True)
            while True:
                now = time.perf_counter()
                # Replies already received are applied before any timeout check.
                if protocol_error is None:
                    next_poll, protocol_error = self._ingest_or_fault(incoming, now, next_poll)
                self._expire_results(now)
                closing = self._closing.is_set()
                if closing and closing_deadline is None:
                    closing_deadline = now + 0.2
                with self._lock:
                    faulted = self._state.fault is not None
                    stop_wanted = faulted or (closing and self._send_stop)
                if stop_wanted and stop_deadline is None:
                    stop_deadline = now + self.STOP_WRITE_TIMEOUT_S
                if faulted and offset and target is not None:
                    # A motion line already has a written prefix. Completing it would
                    # create a parsable t after the fault, so abandon it unterminated:
                    # closing the socket makes the firmware drop the partial line
                    # (faro_yaw_follow.ino:78-84) and request a stop (on_control_lost).
                    with self._lock:
                        self._messages.append(
                            f"LOCAL_RESULT,{target.sequence},CANCELLED,PARTIAL_LINE_ABANDONED")
                    target = None
                    break
                if stop_started and not outgoing:
                    if closing:
                        break
                    if protocol_error is not None:
                        raise ValueError(protocol_error)
                elif stop_wanted and now >= stop_deadline:
                    break  # bounded: the stop line could not be completed in time
                elif not stop_wanted and closing_deadline is not None and now >= closing_deadline:
                    break
                # Never overwrite a partially written line: complete its framing first.
                if offset == 0 and not stop_started:
                    with self._lock:
                        # Alternate a due position poll with motion under sustained input.
                        preserve_poll = outgoing == b"p\n"
                        window_full = len(self._pending) >= self.MAX_INFLIGHT_TARGETS
                        poll_due = not self._poll_inflight and now >= next_poll
                        if not closing and not faulted and (
                                preserve_poll or window_full or now < next_target_at
                                or (not outgoing and poll_due and last_was_target)):
                            replacement = None
                        else:
                            replacement, self._latest = self._latest, None
                    if closing or faulted:
                        if target is not None:
                            with self._lock:
                                self._messages.append(f"LOCAL_RESULT,{target.sequence},CANCELLED")
                        outgoing, target = b"", None
                        if not stop_wanted:
                            break
                        outgoing, stop_started = b"s\n", True
                    elif replacement is not None:
                        if target is not None:
                            with self._lock:
                                self._messages.append(f"LOCAL_RESULT,{target.sequence},SUPERSEDED")
                        target, outgoing = replacement, replacement.encode()
                    elif not outgoing and poll_due:
                        outgoing = b"p\n"
                        next_poll = now + self.POLL_PERIOD_S
                wait = self.IO_POLL_S
                # Bytes still owed before the stop line is complete (stop or a framed prefix).
                stop_owed = stop_wanted and bool(outgoing)
                if stop_owed:
                    # Never sleep past the bounded stop budget.
                    wait = max(0.0, min(wait, stop_deadline - now))
                readable, writable, exceptional = select.select(
                    [channel], [channel] if outgoing else [], [channel], wait)
                if exceptional:
                    raise ConnectionError("ESP32 Wi-Fi socket failed")
                received = False
                if readable:
                    # Receive before writing. A ready failure reply must win over the
                    # selected motion line: it is applied now and the line is neither
                    # written nor completed (the next pass cancels or abandons it).
                    try:
                        data = channel.recv(16384)
                    except BlockingIOError:
                        data = None
                    if data is not None:
                        if not data:
                            raise ConnectionError("ESP32 Wi-Fi connection closed")
                        if protocol_error is None:
                            incoming.extend(data)
                            received = True
                            if (target is not None and not faulted
                                    and self._buffer_would_fault(incoming)):
                                next_poll, protocol_error = self._ingest_or_fault(
                                    incoming, time.perf_counter(), next_poll)
                                continue
                # select() may return after the stop budget (scheduling delay): recheck
                # the monotonic clock right before writing; a late stop is not completed,
                # the socket is closed instead (stop_via_disconnect).
                stop_late = stop_owed and time.perf_counter() >= stop_deadline
                if writable and outgoing and not stop_late:
                    try:
                        sent = channel.send(outgoing[offset:])
                    except BlockingIOError:
                        sent = None
                    if sent == 0:
                        raise ConnectionError("ESP32 Wi-Fi connection closed during send")
                    if sent is not None:
                        offset += sent
                        if offset == len(outgoing):
                            with self._lock:
                                if target is not None:
                                    self._pending[target.sequence] = time.perf_counter()
                                    next_target_at = time.perf_counter() + self.TARGET_PERIOD_S
                                    self._messages.append(f"MOTOR> {outgoing.decode('ascii').strip()}")
                                elif outgoing == b"p\n":
                                    self._poll_inflight = True
                                    self._poll_sent_at = time.perf_counter()
                                last_was_target = target is not None
                                if stop_started:
                                    self._state = replace(self._state, stop_written=True)
                            outgoing, offset, target = b"", 0, None
                if received:
                    # Apply non-failure replies now, still before the next timeout check.
                    next_poll, protocol_error = self._ingest_or_fault(
                        incoming, time.perf_counter(), next_poll)
                if stop_late:
                    break
            if protocol_error is not None:
                # Kept even when close() ran concurrently with the bounded stop.
                raise ValueError(protocol_error)
        except (OSError, ValueError) as error:
            # A protocol error already parsed from the ESP32 wins over any later
            # socket error (EOF/reset), closing or not; other socket errors caused
            # by our own close are not reported.
            if protocol_error is not None:
                with self._lock:
                    self._state = replace(self._state, error=protocol_error)
            elif isinstance(error, ValueError) or not self._closing.is_set():
                with self._lock:
                    self._state = replace(self._state, error=str(error))
        finally:
            if channel is not None:
                channel.close()
            with self._lock:
                for seq in self._pending:
                    self._messages.append(f"LOCAL_RESULT,{seq},UNKNOWN,CONNECTION_ENDED")
                self._pending.clear()
                self._unknown_sequences.clear()
                if target is not None:
                    status = "UNKNOWN" if offset else "CANCELLED"
                    self._messages.append(f"LOCAL_RESULT,{target.sequence},{status},CONNECTION_ENDED")
                if self._latest is not None:
                    self._messages.append(f"LOCAL_RESULT,{self._latest.sequence},CANCELLED")
                    self._latest = None
                self._state = replace(
                    self._state, connected=False,
                    stop_via_disconnect=stop_wanted and not self._state.stop_written)
