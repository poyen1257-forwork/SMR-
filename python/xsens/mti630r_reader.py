"""Continuously read an Xsens MTi-630R with the official XDA Python API."""

from __future__ import annotations

import argparse
import csv
import json
import math
import select
import socket
import sys
import time
import threading
from queue import Empty, Full, Queue
from collections import deque
from pathlib import Path
from threading import Lock

import xsensdeviceapi as xda

MAX_CONTROL_SAMPLE_AGE_NS = 250_000_000


class TcpJsonPublisher:
    """Background TCP client that retries and forwards only the newest NDJSON sample."""

    def __init__(self, host: str, port: int) -> None:
        self.address = (host, port)
        self.latest: Queue[bytes] = Queue(maxsize=1)
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._run, name="xsens-tcp-publisher", daemon=True)
        self.thread.start()

    def publish(self, payload: bytes) -> None:
        try:
            self.latest.put_nowait(payload)
        except Full:
            try:
                self.latest.get_nowait()
            except Empty:
                pass
            try:
                self.latest.put_nowait(payload)
            except Full:
                pass

    def _run(self) -> None:
        client = None
        while not self.stop_event.is_set():
            if client is None:
                try:
                    client = socket.create_connection(self.address, timeout=1.0)
                    client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    print(f"TCP publisher connected to {self.address[0]}:{self.address[1]}", flush=True)
                except OSError:
                    self.stop_event.wait(0.5)
                    continue
            try:
                payload = self.latest.get(timeout=0.2)
                client.sendall(payload)
            except Empty:
                continue
            except OSError:
                client.close()
                client = None
        if client is not None:
            client.close()

    def close(self) -> None:
        self.stop_event.set()
        self.thread.join(timeout=1.5)


class PacketCallback(xda.XsCallback):
    """Keep a small thread-safe queue of the newest XDA packets."""

    def __init__(self, max_packets: int = 1000) -> None:
        super().__init__()
        self._packets: deque = deque(maxlen=max_packets)
        self._lock = Lock()
        self._dropped_packets = 0

    def onLiveDataAvailable(self, _device, packet) -> None:
        with self._lock:
            if len(self._packets) == self._packets.maxlen:
                self._dropped_packets += 1
            self._packets.append((xda.XsDataPacket(packet), time.time_ns()))

    def get_packet(self):
        with self._lock:
            if not self._packets:
                return None
            return self._packets.popleft()

    def dropped_packets(self) -> int:
        with self._lock:
            return self._dropped_packets

    def clear_pending(self) -> None:
        with self._lock:
            self._packets.clear()
            self._dropped_packets = 0


def tcp_client_disconnected(client: socket.socket) -> bool:
    """Detect a closed TCP peer even when the sensor has no new packets."""
    try:
        readable, _, _ = select.select([client], [], [], 0)
        return bool(readable) and client.recv(1, socket.MSG_PEEK) == b""
    except OSError:
        return True


def find_mti():
    """Return the first MTi/MTi-G port found by the official scanner."""
    ports = xda.XsScanner_scanPorts()
    for index in range(ports.size()):
        port = ports[index]
        device_id = port.deviceId()
        if device_id.isMti() or device_id.isMtig():
            return port
    raise RuntimeError("No MTi device found. Check its power, cable, and COM port.")


def configure_device(device, rate_hz: int, yaw_only: bool) -> None:
    """Request orientation, calibrated axes, and Xsens SDI increments."""
    if not device.gotoConfig():
        raise RuntimeError("Could not put the MTi into configuration mode.")

    outputs = xda.XsOutputConfigurationArray()
    outputs.push_back(xda.XsOutputConfiguration(xda.XDI_PacketCounter, 0))
    outputs.push_back(xda.XsOutputConfiguration(xda.XDI_SampleTimeFine, 0))
    outputs.push_back(xda.XsOutputConfiguration(xda.XDI_Quaternion, rate_hz))
    if not yaw_only:
        outputs.push_back(xda.XsOutputConfiguration(xda.XDI_Acceleration, rate_hz))
        outputs.push_back(xda.XsOutputConfiguration(xda.XDI_FreeAcceleration, rate_hz))
        outputs.push_back(xda.XsOutputConfiguration(xda.XDI_RateOfTurn, rate_hz))
        outputs.push_back(xda.XsOutputConfiguration(xda.XDI_MagneticField, min(rate_hz, 100)))
        outputs.push_back(xda.XsOutputConfiguration(xda.XDI_DeltaV, rate_hz))
        outputs.push_back(xda.XsOutputConfiguration(xda.XDI_DeltaQ, rate_hz))

    if not device.setOutputConfiguration(outputs):
        raise RuntimeError("The MTi rejected the requested output configuration.")
    if not device.gotoMeasurement():
        raise RuntimeError("Could not put the MTi into measurement mode.")


def packet_values(packet, host_read_ns: int | None = None):
    """Convert one XDA packet into simple Python values."""
    try:
        euler = packet.orientationEuler()
        quaternion = packet.orientationQuaternion()
    except RuntimeError:
        return None

    if host_read_ns is None:
        host_read_ns = time.time_ns()
    values = {
        "time_s": host_read_ns / 1_000_000_000.0,
        "host_read_ns": host_read_ns,
        "packet_counter": int(packet.packetCounter()) if packet.containsPacketCounter() else None,
        "sample_time_fine": int(packet.sampleTimeFine()) if packet.containsSampleTimeFine() else None,
        "acc_x": float("nan"),
        "acc_y": float("nan"),
        "acc_z": float("nan"),
        "gyro_x": float("nan"),
        "gyro_y": float("nan"),
        "gyro_z": float("nan"),
        "mag_x": float("nan"),
        "mag_y": float("nan"),
        "mag_z": float("nan"),
        "free_acc_x": float("nan"),
        "free_acc_y": float("nan"),
        "free_acc_z": float("nan"),
        "dv_x": float("nan"),
        "dv_y": float("nan"),
        "dv_z": float("nan"),
        "roll": float("nan"),
        "pitch": float("nan"),
        "yaw": float("nan"),
        "q_w": float("nan"),
        "q_x": float("nan"),
        "q_y": float("nan"),
        "q_z": float("nan"),
        "dq_w": float("nan"),
        "dq_x": float("nan"),
        "dq_y": float("nan"),
        "dq_z": float("nan"),
    }
    if packet.containsCalibratedData():
        acc = packet.calibratedAcceleration()
        gyro = packet.calibratedGyroscopeData()
        mag = packet.calibratedMagneticField()
        values.update(
            acc_x=acc[0],
            acc_y=acc[1],
            acc_z=acc[2],
            gyro_x=gyro[0],
            gyro_y=gyro[1],
            gyro_z=gyro[2],
            mag_x=mag[0],
            mag_y=mag[1],
            mag_z=mag[2],
        )
    if packet.containsFreeAcceleration():
        free_acc = packet.freeAcceleration()
        values.update(
            free_acc_x=float(free_acc[0]),
            free_acc_y=float(free_acc[1]),
            free_acc_z=float(free_acc[2]),
        )
    if packet.containsVelocityIncrement():
        delta_v = packet.velocityIncrement()
        values.update(dv_x=float(delta_v[0]), dv_y=float(delta_v[1]), dv_z=float(delta_v[2]))
    if packet.containsOrientationIncrement():
        delta_q = packet.orientationIncrement()
        values.update(
            dq_w=float(delta_q[0]),
            dq_x=float(delta_q[1]),
            dq_y=float(delta_q[2]),
            dq_z=float(delta_q[3]),
        )
    values.update(
        roll=euler.x(),
        pitch=euler.y(),
        yaw=euler.z(),
        q_w=float(quaternion[0]),
        q_x=float(quaternion[1]),
        q_y=float(quaternion[2]),
        q_z=float(quaternion[3]),
    )
    return values


def parse_args():
    parser = argparse.ArgumentParser(description="Read Xsens MTi-630R 9-axis data")
    parser.add_argument("--rate", type=int, default=100, help="sensor rate in Hz (default: 100)")
    parser.add_argument(
        "--yaw-only",
        action="store_true",
        help="request only orientation data to maximize the yaw stream rate",
    )
    parser.add_argument(
        "--print-rate", type=float, default=10.0, help="terminal update rate in Hz (default: 10)"
    )
    parser.add_argument(
        "--stream-rate",
        type=float,
        default=100.0,
        help="yaw-only TCP/UDP stream rate; full streams always forward every sample",
    )
    parser.add_argument("--duration", type=float, default=0, help="seconds to run; 0 runs until Ctrl+C")
    parser.add_argument("--csv", type=Path, help="optional CSV output file")
    parser.add_argument("--udp-host", help="optional receiver IP address for JSON UDP packets")
    parser.add_argument("--udp-port", type=int, default=5005, help="UDP receiver port (default: 5005)")
    parser.add_argument(
        "--tcp-host", default="0.0.0.0", help="TCP server bind address (default: all interfaces)"
    )
    parser.add_argument("--tcp-port", type=int, help="optional TCP port that streams newline-delimited JSON")
    parser.add_argument("--tcp-client-host", help="optional TCP destination; auto-reconnecting client mode")
    parser.add_argument("--tcp-client-port", type=int, help="TCP destination port for client mode")
    parser.add_argument(
        "--exit-on-disconnect",
        action="store_true",
        help="exit after the active TCP client disconnects",
    )
    parser.add_argument(
        "--tcp-client-timeout",
        type=float,
        default=0.0,
        help="exit if no TCP client connects within this many seconds (0 disables)",
    )
    args = parser.parse_args()
    if not 1 <= args.rate <= 400:
        parser.error("--rate must be between 1 and 400 Hz")
    if args.print_rate <= 0 or args.stream_rate <= 0:
        parser.error("--print-rate and --stream-rate must be greater than 0")
    if args.duration < 0:
        parser.error("--duration cannot be negative")
    if not math.isfinite(args.tcp_client_timeout) or args.tcp_client_timeout < 0:
        parser.error("--tcp-client-timeout must be finite and non-negative")
    if not 1 <= args.udp_port <= 65535:
        parser.error("--udp-port must be between 1 and 65535")
    if args.tcp_port is not None and not 1 <= args.tcp_port <= 65535:
        parser.error("--tcp-port must be between 1 and 65535")
    if bool(args.tcp_client_host) != bool(args.tcp_client_port):
        parser.error("--tcp-client-host and --tcp-client-port must be used together")
    if args.tcp_client_port is not None and not 1 <= args.tcp_client_port <= 65535:
        parser.error("--tcp-client-port must be between 1 and 65535")
    return args


def main() -> int:
    args = parse_args()
    control = xda.XsControl_construct()
    if control is None:
        print("Failed to create the XDA control object.", file=sys.stderr)
        return 1

    port = None
    device = None
    callback = None
    csv_file = None
    writer = None
    udp_socket = None
    tcp_server = None
    tcp_client = None
    tcp_publisher = None

    try:
        print("Scanning for an Xsens MTi...")
        port = find_mti()
        print(
            f"Found {port.deviceId().toXsString()} on "
            f"{port.portName()} at {port.baudrate()} baud"
        )

        if not control.openPort(port.portName(), port.baudrate()):
            raise RuntimeError(f"Could not open {port.portName()}. Close MT Manager and retry.")

        device = control.device(port.deviceId())
        if device is None:
            raise RuntimeError("XDA opened the port but could not create the device object.")

        print(f"Device: {device.productCode()}")
        callback = PacketCallback()
        device.addCallbackHandler(callback)
        configure_device(device, args.rate, args.yaw_only)
        print(
            "Output: yaw-only orientation"
            if args.yaw_only
            else "Output: 9-axis + free acceleration + quaternion + SDI increments"
        )

        fieldnames = [
            "time_s",
            "host_read_ns",
            "reader_queue_drops",
            "packet_counter",
            "sample_time_fine",
            "acc_x",
            "acc_y",
            "acc_z",
            "gyro_x",
            "gyro_y",
            "gyro_z",
            "mag_x",
            "mag_y",
            "mag_z",
            "free_acc_x",
            "free_acc_y",
            "free_acc_z",
            "dv_x",
            "dv_y",
            "dv_z",
            "dq_w",
            "dq_x",
            "dq_y",
            "dq_z",
            "roll",
            "pitch",
            "yaw",
            "q_w",
            "q_x",
            "q_y",
            "q_z",
        ]
        if args.csv:
            args.csv.parent.mkdir(parents=True, exist_ok=True)
            csv_file = args.csv.open("w", newline="", encoding="utf-8")
            writer = csv.DictWriter(csv_file, fieldnames=fieldnames)
            writer.writeheader()
            print(f"CSV: {args.csv.resolve()}")
        if args.udp_host:
            udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            print(f"UDP: {args.udp_host}:{args.udp_port}")
        if args.tcp_port:
            tcp_server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            tcp_server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            tcp_server.bind((args.tcp_host, args.tcp_port))
            tcp_server.listen(1)
            tcp_server.setblocking(False)
            print(f"TCP: listening on {args.tcp_host}:{args.tcp_port}")
        if args.tcp_client_host:
            tcp_publisher = TcpJsonPublisher(args.tcp_client_host, args.tcp_client_port)
            print(f"TCP: auto-reconnecting publisher to {args.tcp_client_host}:{args.tcp_client_port}")

        print("Reading data. Press Ctrl+C to stop.")
        print("Units: acceleration=m/s^2, gyro=rad/s, magnetic field=a.u., angles=degrees")
        started = time.monotonic()
        next_print = started
        next_stream = started
        print_interval = 1.0 / args.print_rate
        stream_interval = 1.0 / args.stream_rate

        while args.duration == 0 or time.monotonic() - started < args.duration:
            if (tcp_server and tcp_client is None and args.tcp_client_timeout > 0
                    and time.monotonic() - started >= args.tcp_client_timeout):
                print("TCP client did not connect before timeout; exiting reader.")
                break
            if (tcp_client and args.exit_on_disconnect
                    and tcp_client_disconnected(tcp_client)):
                print("TCP client disconnected; exiting reader.")
                tcp_client.close()
                tcp_client = None
                break
            queued = callback.get_packet()
            if queued is None:
                time.sleep(0.001)
                continue
            packet, host_read_ns = queued
            if time.time_ns() - host_read_ns > MAX_CONTROL_SAMPLE_AGE_NS:
                continue

            values = packet_values(packet, host_read_ns)
            if values is None:
                continue
            values["reader_queue_drops"] = callback.dropped_packets()
            if writer:
                writer.writerow(values)
            if tcp_server and tcp_client is None:
                try:
                    tcp_client, address = tcp_server.accept()
                    tcp_client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    tcp_client.settimeout(0.1)
                    callback.clear_pending()
                    print(f"TCP client connected: {address[0]}:{address[1]}")
                except BlockingIOError:
                    pass
            now = time.monotonic()
            if (args.yaw_only and now >= next_stream) or not args.yaw_only:
                next_stream = now + stream_interval
                if args.yaw_only:
                    stream_values = {
                        "stream_version": 1,
                        "time_s": values["time_s"],
                        "host_read_ns": values["host_read_ns"],
                        "imu_tx_ns": time.time_ns(),
                        "yaw": values["yaw"],
                        "packet_counter": values["packet_counter"],
                        "sample_time_fine": values["sample_time_fine"],
                    }
                else:
                    stream_values = {
                        "stream_version": 1,
                        "device_clock_hz": 10_000,
                        "packet_counter_rate_hz": args.rate,
                        "requested_rate_hz": args.rate,
                        "free_acc_frame": "local_earth_default_ENU",
                        "delta_frame": "sensor_fixed",
                        **values,
                    }
                    stream_values["imu_tx_ns"] = time.time_ns()
                    stream_values = {
                        key: value if not isinstance(value, float) or math.isfinite(value) else None
                        for key, value in stream_values.items()
                    }
                required_fields = ("yaw",) if args.yaw_only else (
                    "packet_counter", "sample_time_fine", "free_acc_x", "free_acc_y",
                    "free_acc_z", "q_w", "q_x", "q_y", "q_z",
                )
                packet_is_finite = all(
                    stream_values.get(key) is not None
                    and (not isinstance(stream_values[key], float) or math.isfinite(stream_values[key]))
                    for key in required_fields
                )
                stream_payload = json.dumps(
                    stream_values, allow_nan=False, separators=(",", ":")
                ).encode("utf-8")
                if udp_socket and packet_is_finite:
                    udp_socket.sendto(stream_payload, (args.udp_host, args.udp_port))
                if tcp_client and packet_is_finite:
                    try:
                        tcp_client.sendall(stream_payload + b"\n")
                    except OSError:
                        tcp_client.close()
                        tcp_client = None
                        if args.exit_on_disconnect:
                            print("TCP client disconnected; exiting reader.")
                            break
                if tcp_publisher and packet_is_finite:
                    tcp_publisher.publish(stream_payload + b"\n")

            if now >= next_print:
                print(
                    "ACC[{acc_x:8.3f} {acc_y:8.3f} {acc_z:8.3f}]  "
                    "GYRO[{gyro_x:8.4f} {gyro_y:8.4f} {gyro_z:8.4f}]  "
                    "MAG[{mag_x:7.3f} {mag_y:7.3f} {mag_z:7.3f}]  "
                    "RPY[{roll:7.2f} {pitch:7.2f} {yaw:7.2f}]".format(**values),
                    flush=True,
                )
                next_print = now + print_interval

    except KeyboardInterrupt:
        print("\nStopped by user.")
    except RuntimeError as error:
        print(f"Error: {error}", file=sys.stderr)
        return 1
    finally:
        if csv_file:
            csv_file.close()
        if udp_socket:
            udp_socket.close()
        if tcp_client:
            tcp_client.close()
        if tcp_server:
            tcp_server.close()
        if tcp_publisher:
            tcp_publisher.close()
        if device is not None and callback is not None:
            device.removeCallbackHandler(callback)
        if port is not None:
            control.closePort(port.portName())
        control.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
