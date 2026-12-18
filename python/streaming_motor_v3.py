"""V3 nonblocking, latest-target Wi-Fi link for the single-motor firmware."""

from __future__ import annotations

import math
import select
import socket
import threading
import time
from collections import deque
from dataclasses import dataclass, replace


@dataclass(frozen=True)
class MotorSnapshot:
    connected: bool = False
    position_deg: float | None = None
    position_received_at: float | None = None
    ack_sequence: int = 0
    consecutive_tx_failures: int = 0
    error: str | None = None
    stop_written: bool = False


@dataclass(frozen=True)
class Target:
    position_cdeg: int
    speed_dps: int
    sequence: int
    imu_ns: int

    def encode(self) -> bytes:
        return (
            f"t {self.position_cdeg / 100:.2f} {self.speed_dps} "
            f"{self.sequence} {self.imu_ns} {time.time_ns()}\n"
        ).encode("ascii")


class StreamingMotorClient:
    """One socket owner; publishing a target never waits for network or feedback."""

    POLL_PERIOD_S = 0.05
    IO_POLL_S = 0.002
    MAX_LINE_BYTES = 4096

    def __init__(self, host: str, port: int) -> None:
        self.address = (host, port)
        self._lock = threading.Lock()
        self._state = MotorSnapshot()
        self._latest: Target | None = None
        self._messages: deque[str] = deque(maxlen=64)
        self._closing = threading.Event()
        self._send_stop = False
        self._thread = threading.Thread(target=self._run, name="motor-wifi-stream", daemon=True)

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
        if not math.isfinite(scaled):
            raise ValueError("Motor target is outside the CAN position range")
        cdeg = math.copysign(math.floor(abs(scaled) + 0.5), position_deg)
        if not -(1 << 31) <= cdeg < (1 << 31):
            raise ValueError("Motor target is outside the signed 32-bit CAN position range")
        target = Target(int(cdeg), speed_dps, sequence, imu_ns)
        with self._lock:
            if self._closing.is_set():
                return
            self._latest = target

    def drain_messages(self) -> list[str]:
        with self._lock:
            messages = list(self._messages)
            self._messages.clear()
            return messages

    def close(self, send_stop: bool = False) -> bool:
        with self._lock:
            self._latest = None
            self._send_stop = send_stop
            self._closing.set()
        if self._thread.ident is not None:
            self._thread.join(timeout=2.0)
        # Written means a complete TCP line, not CAN acceptance or physical stop.
        return not send_stop or self.snapshot().stop_written

    def _accept_line(self, line: bytes) -> None:
        response = line.decode("utf-8", errors="replace").strip()
        with self._lock:
            if response.startswith("POS_CDEG,"):
                try:
                    position = int(response.split(",", 1)[1]) / 100.0
                    if not math.isfinite(position):
                        return
                except (ValueError, OverflowError):
                    return
                self._state = replace(self._state, position_deg=position,
                                      position_received_at=time.monotonic())
                return
            if response.startswith("LAT,"):
                try:
                    fields = response.split(",")
                    if len(fields) != 6:
                        return
                    sequence = int(fields[1])
                except ValueError:
                    return
                self._state = replace(self._state, ack_sequence=max(sequence, self._state.ack_sequence),
                                      consecutive_tx_failures=0)
                return
            if response.startswith("TX_FAIL,"):
                try:
                    failed_sequence = int(response.split(",", 1)[1])
                except ValueError:
                    failed_sequence = 0
                if failed_sequence > 0:
                    self._state = replace(
                        self._state,
                        consecutive_tx_failures=self._state.consecutive_tx_failures + 1,
                    )
            if response.startswith(("BUSY", "Invalid command", "CAN is not ready")):
                self._state = replace(self._state, error=response)
            if response and not response.startswith(("TX ACK:", "RX id=", "TX id=")):
                self._messages.append(response)

    def _run(self) -> None:
        channel: socket.socket | None = None
        outgoing = b""
        offset = 0
        incoming = bytearray()
        next_poll = 0.0
        closing_deadline: float | None = None
        stop_started = False
        try:
            channel = socket.create_connection(self.address, timeout=1.0)
            channel.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            channel.setblocking(False)
            with self._lock:
                self._state = replace(self._state, connected=True)
            while True:
                now = time.monotonic()
                closing = self._closing.is_set()
                if closing and closing_deadline is None:
                    closing_deadline = now + 0.2
                if closing_deadline is not None and now >= closing_deadline:
                    break
                if closing and offset == 0 and not stop_started:
                    outgoing = b""
                if not closing and offset == 0:
                    with self._lock:
                        replacement, self._latest = self._latest, None
                    if replacement is not None:
                        outgoing = replacement.encode()
                if not outgoing:
                    offset = 0
                    with self._lock:
                        target, self._latest = self._latest, None
                        send_stop = self._send_stop
                    if closing:
                        if not send_stop or stop_started:
                            break
                        outgoing, stop_started = b"s\n", True
                    elif target is not None:
                        outgoing = target.encode()
                    elif now >= next_poll:
                        outgoing = b"p\n"
                        next_poll = now + self.POLL_PERIOD_S
                readable, writable, exceptional = select.select(
                    [channel], [channel] if outgoing else [], [channel], self.IO_POLL_S,
                )
                if exceptional:
                    raise ConnectionError("ESP32 Wi-Fi socket failed")
                if writable:
                    try:
                        sent = channel.send(outgoing[offset:])
                    except BlockingIOError:
                        sent = None
                    if sent == 0:
                        raise ConnectionError("ESP32 Wi-Fi connection closed during send")
                    if sent is not None:
                        offset += sent
                        if offset == len(outgoing):
                            if stop_started:
                                with self._lock:
                                    self._state = replace(self._state, stop_written=True)
                            outgoing, offset = b"", 0
                if readable:
                    try:
                        data = channel.recv(16384)
                    except BlockingIOError:
                        continue
                    if not data:
                        raise ConnectionError("ESP32 Wi-Fi connection closed")
                    incoming.extend(data)
                    while b"\n" in incoming:
                        line, _, rest = incoming.partition(b"\n")
                        incoming[:] = rest
                        if len(line) > self.MAX_LINE_BYTES:
                            raise ValueError("ESP32 sent an oversized response line")
                        self._accept_line(line)
                    if len(incoming) > self.MAX_LINE_BYTES:
                        raise ValueError("ESP32 sent an oversized response line")
        except (OSError, ValueError) as error:
            if not self._closing.is_set():
                with self._lock:
                    self._state = replace(self._state, error=str(error))
        finally:
            if channel is not None:
                channel.close()
            with self._lock:
                self._state = replace(self._state, connected=False)
