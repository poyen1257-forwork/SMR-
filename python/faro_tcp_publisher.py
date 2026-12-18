"""遠端 FARO TCP adapter：接收同機官方 SDK 資料並轉送到本機視覺化。

TrackerKeystoneSim 必須由官方 C++ Tracker SDK client 讀取；該 client 透過
127.0.0.1:5022 將 MeasurePointData 原始球座標 JSON 送給此 Python 程式。
此程式不生成量測，僅驗證 status、保持 SDK 原始 rad/m 單位，並以 TCP 轉送。
"""

from __future__ import annotations

import json
import math
import queue
import socket
import sys
import threading
import time
from collections.abc import Iterator


# Official SDK C++ client runs on the same remote computer and connects locally.
SDK_PUBLISHER_BIND = "127.0.0.1"
SDK_PUBLISHER_PORT = 5022

# The SSH reverse forward routes this remote loopback port to the local GUI.
TRACKER_SIMULATOR_HOST = "127.0.0.1"
TRACKER_SIMULATOR_PORT = 5020

CONNECT_TIMEOUT_S = 3.0
SOCKET_TIMEOUT_S = 2.0
RECONNECT_DELAY_S = 1.0
MAX_LINE_BYTES = 16_384


def _is_accurate_status(status: object) -> bool:
    """FARO SDK MeasurePointData::DATA_ACCURATE is 0."""
    return type(status) is int and status == 0 or status in ("0", "Accurate")


def parse_official_measurement(line: bytes) -> dict[str, float | int] | None:
    """Decode one JSON line containing the official SDK's raw measurement."""
    try:
        packet = json.loads(line.decode("utf-8"))
        if not isinstance(packet, dict):
            return None
        if packet.get("type", "faro_measurement") != "faro_measurement":
            return None
        if not _is_accurate_status(packet.get("status")):
            return None

        azimuth_rad = float(packet["azimuth_rad"])
        zenith_rad = float(packet["zenith_rad"])
        distance_m = float(packet["distance_m"])
        values = (azimuth_rad, zenith_rad, distance_m)
        if not all(math.isfinite(value) for value in values):
            return None
        if distance_m <= 0.0 or not 0.0 <= zenith_rad <= math.pi:
            return None

        return {
            "azimuth_rad": azimuth_rad,
            "zenith_rad": zenith_rad,
            "distance_m": distance_m,
            "azimuth_deg": math.degrees(azimuth_rad),
            "zenith_deg": math.degrees(zenith_rad),
            "distance_mm": distance_m * 1000.0,
            "sdk_timestamp_ns": int(packet.get("timestamp_ns", 0)),
        }
    except (UnicodeDecodeError, json.JSONDecodeError, KeyError, TypeError, ValueError, OverflowError):
        return None


def encode_tracker_sample(measurement: dict[str, float | int]) -> bytes:
    """Keep official SDK angular/distance units in the remote simulator stream."""
    packet = {
        "type": "faro_measurement",
        "status": 0,
        "azimuth_rad": float(measurement["azimuth_rad"]),
        "zenith_rad": float(measurement["zenith_rad"]),
        "distance_m": float(measurement["distance_m"]),
        "timestamp_ns": int(measurement.get("sdk_timestamp_ns", 0)) or time.time_ns(),
    }
    return json.dumps(packet, allow_nan=False, separators=(",", ":")).encode("utf-8") + b"\n"


def iter_json_lines(channel: socket.socket) -> Iterator[bytes]:
    """Yield complete NDJSON frames while enforcing a bounded receive buffer."""
    buffer = bytearray()
    while True:
        try:
            chunk = channel.recv(4096)
        except socket.timeout:
            # A quiet SDK (e.g. while changing targets) is still connected.
            continue
        if not chunk:
            raise ConnectionError("FARO SDK stream closed")
        buffer.extend(chunk)
        if len(buffer) > MAX_LINE_BYTES and b"\n" not in buffer:
            raise ValueError("FARO SDK stream line exceeded the size limit")
        while b"\n" in buffer:
            line, _, remainder = buffer.partition(b"\n")
            buffer[:] = remainder
            if len(line) > MAX_LINE_BYTES:
                raise ValueError("FARO SDK stream line exceeded the size limit")
            if line:
                yield bytes(line.rstrip(b"\r"))
        if len(buffer) > MAX_LINE_BYTES:
            raise ValueError("FARO SDK stream line exceeded the size limit")


def forward_latest_samples(samples: queue.Queue[bytes], stop: threading.Event) -> None:
    """Keep receiving SDK data during reconnects; send the newest queued sample."""
    simulator = None
    try:
        while not stop.is_set():
            if simulator is None:
                try:
                    simulator = socket.create_connection(
                        (TRACKER_SIMULATOR_HOST, TRACKER_SIMULATOR_PORT),
                        timeout=CONNECT_TIMEOUT_S,
                    )
                    simulator.settimeout(SOCKET_TIMEOUT_S)
                    simulator.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                except OSError as error:
                    if simulator is not None:
                        simulator.close()
                        simulator = None
                    print(f"Simulator unavailable ({error}); retrying", flush=True)
                    stop.wait(RECONNECT_DELAY_S)
                    continue
            try:
                payload = samples.get(timeout=0.2)
            except queue.Empty:
                continue
            try:
                simulator.sendall(payload)
            except OSError:
                simulator.close()
                simulator = None
    finally:
        if simulator is not None:
            simulator.close()


def forward_stream() -> None:
    """Auto-accept SDK client samples and retry the simulator's input connection."""
    listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    listener.bind((SDK_PUBLISHER_BIND, SDK_PUBLISHER_PORT))
    listener.listen(1)
    listener.settimeout(0.5)
    print(f"Waiting for official FARO SDK publisher at {SDK_PUBLISHER_BIND}:{SDK_PUBLISHER_PORT}", flush=True)
    while True:
        try:
            try:
                source, address = listener.accept()
            except socket.timeout:
                continue
            with source:
                source.settimeout(SOCKET_TIMEOUT_S)
                print(f"Official SDK client connected from {address[0]}:{address[1]}", flush=True)
                samples: queue.Queue[bytes] = queue.Queue(maxsize=1)
                stop = threading.Event()
                sender = threading.Thread(target=forward_latest_samples, args=(samples, stop), daemon=True)
                sender.start()
                try:
                    for line in iter_json_lines(source):
                        measurement = parse_official_measurement(line)
                        if measurement is None:
                            continue
                        payload = encode_tracker_sample(measurement)
                        try:
                            samples.get_nowait()
                        except queue.Empty:
                            pass
                        samples.put_nowait(payload)
                        print(
                            f"FARO SDK az={measurement['azimuth_deg']:+.4f} deg "
                            f"zenith={measurement['zenith_deg']:.4f} deg "
                            f"distance={measurement['distance_mm']:.3f} mm",
                            flush=True,
                        )
                finally:
                    stop.set()
                    sender.join(timeout=CONNECT_TIMEOUT_S + SOCKET_TIMEOUT_S + 0.5)
        except KeyboardInterrupt:
            print("FARO API bridge stopped", flush=True)
            listener.close()
            return
        except (OSError, TimeoutError, ConnectionError, ValueError) as error:
            print(f"FARO API bridge: {error}; reconnecting shortly", flush=True)
            time.sleep(RECONNECT_DELAY_S)


if __name__ == "__main__":
    try:
        forward_stream()
    except KeyboardInterrupt:
        sys.exit(130)
