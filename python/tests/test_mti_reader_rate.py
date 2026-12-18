import importlib.util
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch


def load_reader_without_hardware_sdk():
    source = Path(__file__).resolve().parents[1] / "xsens" / "mti630r_reader.py"
    sdk = SimpleNamespace(XsCallback=object, XsDataPacket=lambda packet: packet)
    spec = importlib.util.spec_from_file_location("mti_reader_rate_test", source)
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, {"xsensdeviceapi": sdk}):
        spec.loader.exec_module(module)
    return module


class MtiReaderRateTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.reader = load_reader_without_hardware_sdk()

    def test_default_sensor_and_stream_rates_are_100hz(self):
        with patch.object(sys, "argv", ["mti630r_reader.py"]):
            args = self.reader.parse_args()
        self.assertEqual(args.rate, 100)
        self.assertEqual(args.stream_rate, 100.0)

    def test_packet_receipt_time_is_captured_in_callback(self):
        callback = self.reader.PacketCallback(max_packets=2)
        with patch.object(self.reader.time, "time_ns", side_effect=[100, 200]):
            callback.onLiveDataAvailable(None, "first")
            callback.onLiveDataAvailable(None, "second")
        self.assertEqual(callback.get_packet(), ("first", 100))
        self.assertEqual(callback.get_packet(), ("second", 200))


if __name__ == "__main__":
    unittest.main()
