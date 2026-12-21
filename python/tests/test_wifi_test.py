import unittest
from unittest.mock import patch

from tools import wifi_test


class WifiTestTests(unittest.TestCase):
    def test_stop_waits_through_failed_ramp_until_motor_reply(self):
        class Port:
            def __init__(self):
                self.lines = iter((b"Soft stop: 360 dps\n",
                                   b"TX failed: no CAN ACK\n",
                                   b"Stop command was not acknowledged\n",
                                   b"TX ACK: OK\n",
                                   b"RX id=0x141 dlc=8 data=81 00 00 00 00 00 00 00\n"))
                self.writes = []

            def write(self, data):
                self.writes.append(data)

            def readline(self):
                return next(self.lines)

        port = Port()
        wifi_test.send_stop(port)
        self.assertEqual(port.writes, [b"s\n"])

    def test_stop_pending_is_not_reported_as_success(self):
        class Port:
            def write(self, data):
                pass

            def readline(self):
                return b"MOTOR_STOP_PENDING\n"

        with self.assertRaisesRegex(RuntimeError, "MOTOR_STOP_PENDING"):
            wifi_test.send_stop(Port())

    def test_stop_without_motor_reply_times_out(self):
        class Port:
            def write(self, data):
                pass

            def readline(self):
                return b""

        with self.assertRaisesRegex(TimeoutError, "not confirmed"):
            wifi_test.send_stop(Port(), timeout_s=0.01)

    def test_parse_command_limits(self):
        self.assertEqual(wifi_test.parse_command(["n", "-0.5", "180"]),
                         ("n", -0.5, 180))
        self.assertEqual(wifi_test.parse_command(["m", "30"]),
                         ("m", 30, None))
        for args in (["n", str(wifi_test.MAX_STEP_DEG + 1), "30"],
                     ["n", "2", str(wifi_test.MAX_STEP_SPEED_DPS + 1)],
                     ["m", str(wifi_test.MAX_RUN_SPEED_DPS + 1)],
                     ["m", "30", "1"], ["m", "nan"], ["s", "extra"]):
            with self.subTest(args=args), self.assertRaises(ValueError):
                wifi_test.parse_command(args)

    @patch.object(wifi_test, "send_stop")
    @patch.object(wifi_test, "time")
    @patch.object(wifi_test, "send_position_step", return_value=True)
    @patch.object(wifi_test, "read_motor_position", side_effect=[10.0, 12.01])
    @patch.object(wifi_test, "WifiMotorPort")
    def test_relative_move_reads_back_and_stops(self, port_class, read, send, clock, stop):
        clock.monotonic.side_effect = [0.0, 0.0, 0.0, 4.0]
        self.assertEqual(wifi_test.main(["n", "2", "30"]), 0)
        self.assertEqual(read.call_count, 2)
        send.assert_called_once_with(port_class.return_value, 12.0, 30, 1, 0)
        clock.sleep.assert_called_once()
        stop.assert_called_once_with(port_class.return_value)
        port_class.return_value.close.assert_called_once()

    @patch.object(wifi_test, "SpeedKeepalive")
    @patch.object(wifi_test, "send_stop")
    @patch.object(wifi_test, "time")
    @patch.object(wifi_test, "wait_for_reply")
    @patch.object(wifi_test, "WifiMotorPort")
    def test_speed_run_continues_until_interrupt(self, port_class, reply, clock,
                                                 stop, keepalive_class):
        clock.sleep.side_effect = KeyboardInterrupt
        keepalive_class.return_value.error = None
        self.assertEqual(wifi_test.main(["m", "-20"]), 0)
        port_class.return_value.write.assert_called_once_with(b"m -20\n")
        reply.assert_called_once_with(port_class.return_value, "RX id=0x141 dlc=8 data=A2")
        keepalive_class.return_value.start.assert_called_once()
        stop.assert_called_once_with(port_class.return_value)

    def test_speed_keepalive_does_not_send_can_command(self):
        class Port:
            def __init__(self):
                self.writes = []

            def write(self, data):
                self.writes.append(data)

        class StopAfterOneTick:
            def __init__(self):
                self.calls = 0

            def wait(self, _seconds):
                self.calls += 1
                return self.calls > 1

        port = Port()
        keepalive = wifi_test.SpeedKeepalive(port)
        keepalive._stop = StopAfterOneTick()
        keepalive._run()
        self.assertEqual(port.writes, [b"k\n"])

    @patch.object(wifi_test, "send_stop")
    @patch.object(wifi_test, "send_position_step", return_value=None)
    @patch.object(wifi_test, "read_motor_position", return_value=0.0)
    @patch.object(wifi_test, "WifiMotorPort")
    def test_ambiguous_move_is_not_retried(self, port_class, read, send, stop):
        self.assertEqual(wifi_test.main(["n", "1", "30"]), 1)
        send.assert_called_once()
        stop.assert_called_once_with(port_class.return_value)

    @patch.object(wifi_test, "send_stop")
    @patch.object(wifi_test, "time")
    @patch.object(wifi_test, "send_position_step", return_value=True)
    @patch.object(wifi_test, "read_motor_position", side_effect=[10.0, 10.2])
    @patch.object(wifi_test, "WifiMotorPort")
    def test_short_move_is_reported_as_failure(self, port_class, read, send, clock, stop):
        clock.monotonic.side_effect = [0.0, 0.0, 0.0, 4.0]
        self.assertEqual(wifi_test.main(["n", "2", "30"]), 1)
        stop.assert_called_once_with(port_class.return_value)

    @patch.object(wifi_test, "send_stop")
    @patch.object(wifi_test, "read_motor_position", return_value=12.0)
    @patch.object(wifi_test, "wait_for_reply")
    @patch("builtins.input", side_effect=["r", "p", KeyboardInterrupt])
    @patch.object(wifi_test, "WifiMotorPort")
    def test_interactive_commands_share_one_connection(self, port_class, user_input,
                                                       reply, read, stop):
        self.assertEqual(wifi_test.main([]), 0)
        port_class.assert_called_once()
        port_class.return_value.write.assert_called_once_with(b"r\n")
        read.assert_called_once_with(port_class.return_value)
        stop.assert_not_called()
        port_class.return_value.close.assert_called_once()

    @patch.object(wifi_test, "SpeedKeepalive")
    @patch.object(wifi_test, "send_stop")
    @patch.object(wifi_test, "wait_for_reply")
    @patch("builtins.input", side_effect=["m 20", "s", EOFError])
    @patch.object(wifi_test, "WifiMotorPort")
    def test_interactive_speed_runs_until_s(self, port_class, user_input,
                                            reply, stop, keepalive_class):
        self.assertEqual(wifi_test.main([]), 0)
        port_class.return_value.write.assert_called_once_with(b"m 20\n")
        keepalive_class.return_value.start.assert_called_once()
        stop.assert_called_once_with(port_class.return_value)
        port_class.return_value.close.assert_called_once()

    @patch.object(wifi_test, "send_stop")
    @patch.object(wifi_test, "time")
    @patch.object(wifi_test, "send_position_step", return_value=True)
    @patch.object(wifi_test, "read_motor_position", side_effect=[0.0, 0.0, 20.0])
    @patch.object(wifi_test, "WifiMotorPort")
    def test_long_relative_move_reads_position_during_wait(self, port_class, read,
                                                            send, clock, stop):
        clock.monotonic.side_effect = [0.0, 0.0, 0.0, 0.1, 0.1, 6.0]
        self.assertEqual(wifi_test.main(["n", "20", "10"]), 0)
        self.assertGreater(read.call_count, 2)
        stop.assert_called_once_with(port_class.return_value)


if __name__ == "__main__":
    unittest.main()
