"""Offline Windows integration tests for the SAME publisher main + fake tracker.h.

Set FAKE_PUBLISHER_EXE to an absolute path to the compiled fake EXE. No vendor
SDK, device, SSH, GUI, or third-party Python package is used. Each process runs
from a tests-local copy, with tests-local INI/model fixtures and loopback TCP.
"""

import configparser
import io
import json
import math
import os
from pathlib import Path
import shutil
import socket
import subprocess
import tempfile
import threading
import unittest


TESTS_DIR = Path(__file__).resolve().parent
FAKE_MARKER = b"FAKE_SDK_OFFLINE_TEST_DOUBLE_V1"
TRACE_PREFIX = "FAKE_SDK TRACE "
EXE_ENV = os.environ.get("FAKE_PUBLISHER_EXE", "")


def make_config(mode, port, overrides=None):
    config = configparser.ConfigParser(interpolation=None)
    config.read_dict({
        "tracker": {"source_mode": mode, "tracker_address": "192.0.2.10" if mode == "hardware" else "128.128.128.100"},
        "measurement": {"interval_s": "0.125", "samples_per_observation": "17"},
        "output": {"tcp_host": "127.0.0.1", "tcp_port": str(port)},
        "simulation": {"aim_initial_target": "true", "initial_x_m": "1.25", "initial_y_m": "-2.5", "initial_z_m": "0.75"},
    })
    for section, values in (overrides or {}).items():
        for key, value in values.items():
            if value is None:
                config.remove_option(section, key)
            else:
                config[section][key] = value
    result = io.StringIO()
    config.write(result)
    return result.getvalue()


def traces(stdout):
    return [json.loads(line[len(TRACE_PREFIX):]) for line in stdout.splitlines() if line.startswith(TRACE_PREFIX)]


def validate_row(row):
    required = {"type", "status", "azimuth_rad", "zenith_rad", "distance_m", "timestamp_ns"}
    if not isinstance(row, dict) or not required <= row.keys():
        raise AssertionError("Missing common SDK measurement fields")
    if row["type"] != "faro_measurement":
        raise AssertionError("Wrong measurement type")
    if type(row["status"]) is not int:
        raise AssertionError("status must be an integer, not a bool/string")
    if type(row["timestamp_ns"]) is not int or row["timestamp_ns"] <= 0:
        raise AssertionError("timestamp_ns must be a positive integer")
    for field in ("azimuth_rad", "zenith_rad", "distance_m"):
        value = row[field]
        if type(value) not in (int, float) or not math.isfinite(value):
            raise AssertionError(field + " must be a finite number")


class HarnessTests(unittest.TestCase):
    """These tests run even before a Windows fake EXE has been compiled."""

    def test_config_preserves_literal_credentials(self):
        text = make_config("hardware", 12345, {"tracker": {"password": "literal%secret"}})
        parser = configparser.ConfigParser(interpolation=None)
        parser.read_string(text)
        self.assertEqual(parser["tracker"]["password"], "literal%secret")
        self.assertEqual(parser["output"]["tcp_host"], "127.0.0.1")

    def test_missing_key_fixture_really_omits_key(self):
        self.assertNotIn("tracker_address", make_config("hardware", 12345, {"tracker": {"tracker_address": None}}))

    def test_trace_parser_ignores_production_logs(self):
        self.assertEqual(traces('SDK: hello\nFAKE_SDK TRACE {"method":"connect"}\n'), [{"method": "connect"}])

    def test_schema_rejects_missing_or_nonfinite_or_wrong_type(self):
        row = {"type": "faro_measurement", "status": 0, "azimuth_rad": 0.25,
               "zenith_rad": 1.0, "distance_m": 2.5, "timestamp_ns": 1}
        validate_row(row)
        for field, value in (("status", True), ("timestamp_ns", False), ("timestamp_ns", 0),
                             ("distance_m", float("nan")), ("azimuth_rad", "0.25"), ("type", "synthetic")):
            with self.subTest(field=field, value=value), self.assertRaises(AssertionError):
                validate_row(dict(row, **{field: value}))
        with self.assertRaises(AssertionError):
            validate_row({})


@unittest.skipUnless(EXE_ENV, "Set FAKE_PUBLISHER_EXE to the compiled offline fake EXE")
class FakePublisherTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.original_exe = Path(EXE_ENV)
        if not cls.original_exe.is_absolute() or not cls.original_exe.is_file():
            raise AssertionError("FAKE_PUBLISHER_EXE must be an existing absolute path")
        # Fail closed before executing any hardware-mode config against a binary.
        if FAKE_MARKER not in cls.original_exe.read_bytes():
            raise AssertionError("Refusing EXE without offline fake SDK marker; never use a real SDK binary")

    def setUp(self):
        self.scratch = tempfile.TemporaryDirectory(prefix="fake_publisher_", dir=TESTS_DIR)
        self.addCleanup(self.scratch.cleanup)
        self.root = Path(self.scratch.name)
        binary_dir = self.root / "bin"
        binary_dir.mkdir()
        self.exe = binary_dir / "FaroSdkTcpPublisher.fake.exe"
        shutil.copy2(self.original_exe, self.exe)
        # The production main checks existence; the fake SDK NEVER parses this.
        (binary_dir / "temp.dat").write_text("OFFLINE FAKE SDK ONLY; NOT A REAL SIMULATOR MODEL\n", encoding="ascii")

    def run_publisher(self, mode, overrides=None, *, fail_connect=False, missing=False, extra_args=()):
        packets = bytearray()
        reader_errors = []
        done = threading.Event()
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as listener:
            listener.bind(("127.0.0.1", 0))
            listener.listen(1)
            listener.settimeout(0.1)
            port = listener.getsockname()[1]
            config_path = self.root / "explicit_config.ini"
            if not missing:
                config_path.write_text(make_config(mode, port, overrides), encoding="ascii")

            def receive():
                try:
                    while True:
                        try:
                            connection, _ = listener.accept()
                            break
                        except socket.timeout:
                            if done.is_set():
                                return
                            continue
                    with connection:
                        connection.settimeout(0.1)
                        while True:
                            try:
                                chunk = connection.recv(4096)
                            except socket.timeout:
                                if done.is_set():
                                    return
                                continue
                            if not chunk:
                                return
                            packets.extend(chunk)
                except OSError as error:
                    reader_errors.append(str(error))

            thread = threading.Thread(target=receive, daemon=True)
            thread.start()
            environment = os.environ.copy()
            environment.pop("FAKE_SDK_FAIL_CONNECT", None)
            if fail_connect:
                environment["FAKE_SDK_FAIL_CONNECT"] = "1"
            command = [str(self.exe), "--config", str(config_path), *extra_args]
            try:
                process = subprocess.Popen(command, cwd=self.root, env=environment, stdout=subprocess.PIPE,
                                           stderr=subprocess.PIPE, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
                try:
                    stdout, stderr = process.communicate(timeout=15)
                except subprocess.TimeoutExpired:
                    process.kill()
                    stdout, stderr = process.communicate()
                    self.fail("Publisher did not exit after two fake reads:\n" +
                              stdout.decode("utf-8", errors="replace") + stderr.decode("utf-8", errors="replace"))
            finally:
                done.set()
                thread.join(timeout=2)
            self.assertFalse(thread.is_alive(), "loopback reader did not stop")
        self.assertEqual(reader_errors, [], "loopback reader error")
        stdout = stdout.decode("utf-8", errors="replace")
        stderr = stderr.decode("utf-8", errors="replace")
        self.diagnostics = f"exit={process.returncode}\nSTDOUT:\n{stdout}\nSTDERR:\n{stderr}"
        if packets:
            self.assertTrue(packets.endswith(b"\n"), "truncated NDJSON record: " + self.diagnostics)
        rows = [json.loads(line) for line in packets.splitlines()]
        return process.returncode, traces(stdout), rows, stdout, stderr

    def assert_common_measurements(self, result):
        code, calls, rows, _, _ = result
        self.assertEqual(code, 0, self.diagnostics)
        self.assertEqual(len(rows), 2, self.diagnostics)
        expected = ((0.25, 1.0, 2.5), (0.5, 1.25, 3.5))
        for row, values in zip(rows, expected):
            validate_row(row)
            self.assertEqual(row["status"], 0)
            for key, value in zip(("azimuth_rad", "zenith_rad", "distance_m"), values):
                self.assertAlmostEqual(row[key], value, places=10, msg=self.diagnostics)
        methods = [call["method"] for call in calls]
        for method in ("readMeasurePointData", "MeasurePointData.status", "MeasurePointData.azimuth",
                       "MeasurePointData.zenith", "MeasurePointData.distance"):
            self.assertEqual(methods.count(method), 2, self.diagnostics)
        for method in ("startMeasurePoint", "stopMeasurePoint", "disconnect"):
            self.assertEqual(methods.count(method), 1, self.diagnostics)
        self.assertEqual([c["samples"] for c in calls if c["method"] == "MeasureCfg"], [17])
        self.assertEqual([c["seconds"] for c in calls if c["method"] == "IntervalTrigger"], [0.125])
        self.assertIn({"method": "connected", "value": False}, calls)
        self.assertNotIn("startApplicationFrame", methods, self.diagnostics)

    def assert_hardware_safe(self, calls):
        constructors = [c for c in calls if c["method"] == "Tracker"]
        self.assertEqual(constructors, [{"method": "Tracker", "id": "192.0.2.10"}], self.diagnostics)
        self.assertNotIn("move", [c["method"] for c in calls], self.diagnostics)
        self.assertNotIn("startApplicationFrame", [c["method"] for c in calls], self.diagnostics)

    def test_simulator_common_sdk_stream_and_initial_target(self):
        result = self.run_publisher("simulator")
        self.assert_common_measurements(result)
        calls = result[1]
        self.assertEqual([c["id"] for c in calls if c["method"] == "Tracker"], ["TrackerKeystoneSim"])
        moves = [c for c in calls if c["method"] == "move"]
        self.assertEqual(len(moves), 1, self.diagnostics)
        self.assertEqual((moves[0]["x"], moves[0]["y"], moves[0]["z"]), (1.25, -2.5, 0.75))
        for method in ("initialize", "changeMotorState", "changeTrackingState"):
            self.assertIn(method, [c["method"] for c in calls], self.diagnostics)

    def test_simulator_can_disable_initial_move(self):
        result = self.run_publisher("simulator", {"simulation": {"aim_initial_target": "false"}})
        self.assert_common_measurements(result)
        self.assertNotIn("move", [c["method"] for c in result[1]])

    def test_hardware_defaults_do_not_initialize_or_enable_motors(self):
        result = self.run_publisher("hardware")
        self.assert_common_measurements(result)
        self.assert_hardware_safe(result[1])
        for method in ("initialize", "changeMotorState", "changeTrackingState"):
            self.assertNotIn(method, [c["method"] for c in result[1]], self.diagnostics)
        self.assertIn({"method": "connect", "overload": "no_args"}, result[1])

    def test_hardware_ignores_all_invalid_simulation_fields(self):
        result = self.run_publisher("hardware", {"simulation": {
            "aim_initial_target": "garbage", "initial_x_m": "nan", "initial_y_m": "bad", "initial_z_m": "1e9999"}})
        self.assert_common_measurements(result)
        self.assert_hardware_safe(result[1])

    def test_hardware_credentials_overload_does_not_log_password(self):
        result = self.run_publisher("hardware", {"tracker": {"username": "offline_user", "password": "not_a_real_password"}})
        self.assert_common_measurements(result)
        self.assert_hardware_safe(result[1])
        connect_calls = [c for c in result[1] if c["method"] == "connect"]
        self.assertEqual(connect_calls, [{"method": "connect", "overload": "credentials", "address": "192.0.2.10",
                                          "username": "offline_user", "password_provided": True}])
        self.assertNotIn("not_a_real_password", result[3] + result[4])

    def test_hardware_connect_exception_has_no_silent_fallback(self):
        result = self.run_publisher("hardware", fail_connect=True)
        self.assertNotEqual(result[0], 0, self.diagnostics)
        self.assert_hardware_safe(result[1])
        self.assertEqual(result[2], [])
        self.assertIn("injected connect failure", result[4])
        self.assertNotIn("startMeasurePoint", [c["method"] for c in result[1]])
        self.assertIn("trackerDeleteString", [c["method"] for c in result[1]])

    def test_invalid_config_fails_before_constructing_tracker(self):
        cases = [
            ("simulator", {"tracker": {"source_mode": "typo"}}),
            ("hardware", {"tracker": {"tracker_address": ""}}),
            ("hardware", {"tracker": {"tracker_address": "PLACEHOLDER"}}),
            ("hardware", {"tracker": {"tracker_address": None}}),
            ("hardware", {"tracker": {"show_simulator_gui": "true"}}),
            ("simulator", {"tracker": {"enable_tracking": "truthy"}}),
            ("simulator", {"measurement": {"interval_s": "nan"}}),
            ("simulator", {"measurement": {"interval_s": "0"}}),
            ("hardware", {"measurement": {"samples_per_observation": "1.5"}}),
            ("simulator", {"output": {"tcp_host": "999.0.0.1"}}),
            ("hardware", {"output": {"tcp_port": "65536"}}),
            ("simulator", {"simulation": {"initial_x_m": "1.0junk"}}),
        ]
        for mode, overrides in cases:
            with self.subTest(mode=mode, overrides=overrides):
                result = self.run_publisher(mode, overrides)
                self.assertNotEqual(result[0], 0, self.diagnostics)
                self.assertEqual(result[1], [], self.diagnostics)
                self.assertEqual(result[2], [])
                self.assertIn("Configuration error", result[4], self.diagnostics)

    def test_missing_config_fails_before_constructing_tracker(self):
        result = self.run_publisher("hardware", missing=True)
        self.assertNotEqual(result[0], 0, self.diagnostics)
        self.assertEqual(result[1], [], self.diagnostics)
        self.assertEqual(result[2], [])
        self.assertIn("Configuration error", result[4], self.diagnostics)

    def test_check_config_does_not_construct_tracker(self):
        result = self.run_publisher("hardware", extra_args=("--check-config",))
        self.assertEqual(result[0], 0, self.diagnostics)
        self.assertEqual(result[1], [], self.diagnostics)
        self.assertEqual(result[2], [])


if __name__ == "__main__":
    unittest.main(verbosity=2)
