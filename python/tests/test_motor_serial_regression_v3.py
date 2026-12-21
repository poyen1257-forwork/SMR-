import contextlib
import io
import time
import unittest
from unittest.mock import Mock, patch

from tools import motor_serial_regression_v3 as module


class FakePort:
    def __init__(self, incoming=b''):
        self.incoming = incoming
        self.writes = []

    @property
    def in_waiting(self):
        return len(self.incoming)

    def read(self, count):
        result, self.incoming = self.incoming[:count], self.incoming[count:]
        return result

    def write(self, data):
        self.writes.append(data)
        return len(data)


class SerialRegressionTests(unittest.TestCase):
    def test_fixed_payloads_match_motor_protocol(self):
        self.assertEqual(module.frame_payload(0xA2, 360).hex(), 'a2000000a08c0000')
        self.assertEqual(module.frame_payload(0xA2, -30).hex(), 'a200000048f4ffff')
        self.assertEqual(module.frame_payload(0xA8, 200, 30).hex(), 'a8001e00c8000000')

    def test_fault_consumed_before_send_cannot_allow_a_new_move(self):
        port = FakePort(b'TX failed: no CAN ACK\n')
        test = module.MotorTest(port, io.StringIO())
        with contextlib.redirect_stdout(io.StringIO()), self.assertRaises(RuntimeError):
            test.send('m30')
        self.assertEqual(port.writes, [])
        self.assertTrue(test.faulted)

    def test_stop_is_written_before_a_logging_failure(self):
        port = FakePort()
        log = Mock()
        log.write.side_effect = OSError('disk full')
        test = module.MotorTest(port, log)
        test.lease_acquired, test.last_usb_write_ns = True, time.perf_counter_ns()
        with self.assertRaises(OSError):
            test.stop()
        self.assertEqual(port.writes, [b's\n'])

    def test_stop_is_written_before_a_read_failure(self):
        port = FakePort()
        port.read = Mock(side_effect=OSError('read failed'))
        test = module.MotorTest(port, io.StringIO())
        test.lease_acquired, test.last_usb_write_ns = True, time.perf_counter_ns()
        with self.assertRaises(OSError):
            test.stop()
        self.assertEqual(port.writes, [b's\n'])

    def test_241_reply_is_accepted_and_positions_are_signed(self):
        port = FakePort(b'RX id=0x241 dlc=8 data=81 00 00 00 00 00 00 00\nPOS_CDEG,-5304\n')
        test = module.MotorTest(port, io.StringIO())
        with contextlib.redirect_stdout(io.StringIO()):
            test.poll()
        self.assertEqual(test.events[1]['kind'], 'rx')
        self.assertEqual(test.events[-1]['degrees'], -53.04)

    def test_no_motion_without_device_lease_ack(self):
        port = FakePort()
        test = module.MotorTest(port, io.StringIO())
        test.wait = Mock(side_effect=TimeoutError('no device lease'))
        with contextlib.redirect_stdout(io.StringIO()), self.assertRaises(TimeoutError):
            test.command_ack('m30', module.frame_payload(0xA2, 30))
        self.assertEqual(port.writes, [b'k\n'])

    def test_cumulative_travel_is_not_cancelled_by_reversal(self):
        port = FakePort(b'POS_CDEG,0\nPOS_CDEG,1000\nPOS_CDEG,0\n')
        test = module.MotorTest(port, io.StringIO())
        with patch.object(module, 'MAX_CUMULATIVE_TRAVEL_DEG', 15), \
                contextlib.redirect_stdout(io.StringIO()), self.assertRaises(RuntimeError):
            test.poll()
        self.assertEqual(test.cumulative_travel, 20)

    def test_standstill_requires_all_five_samples_to_be_stable(self):
        test = module.MotorTest(FakePort(), io.StringIO())
        test.lease_acquired, test.last_usb_write_ns = True, time.perf_counter_ns()
        test.wait = Mock()
        test.position = Mock(side_effect=lambda **_: test.position.call_count * .2)
        test.poll = Mock()
        clock = [0]

        def tick():
            clock[0] += .01
            return clock[0]

        with patch.object(module.time, 'monotonic', side_effect=tick), self.assertRaises(RuntimeError):
            test.stop()
        self.assertGreaterEqual(test.position.call_count, 5)

    def test_stop_allows_initial_settling_then_requires_five_stable_samples(self):
        test = module.MotorTest(FakePort(), io.StringIO())
        test.lease_acquired, test.last_usb_write_ns = True, time.perf_counter_ns()
        test.wait = Mock()
        test.position = Mock(side_effect=[0, .4, .4, .4, .4, .4])
        test.poll = Mock()
        clock = [0.0]

        def tick():
            clock[0] += .01
            return clock[0]

        with patch.object(module.time, 'monotonic', side_effect=tick):
            test.stop()
        self.assertEqual(test.position.call_count, 6)

    def test_stop_rejects_a_stable_window_completed_after_deadline(self):
        test = module.MotorTest(FakePort(), io.StringIO())
        test.lease_acquired, test.last_usb_write_ns = True, time.perf_counter_ns()
        test.wait = Mock()
        test.poll = Mock()
        clock = [0.0]

        def tick():
            clock[0] += .01
            return clock[0]

        def position(**_):
            if test.position.call_count == 5:
                clock[0] = 2.0
            return 0.0

        test.position = Mock(side_effect=position)
        with patch.object(module.time, 'monotonic', side_effect=tick), self.assertRaises(RuntimeError):
            test.stop()
        self.assertEqual(test.position.call_count, 5)

    def test_no_stop_or_preflight_commands_before_lease_acquisition(self):
        port = FakePort()
        test = module.MotorTest(port, io.StringIO())
        test.acquire_lease = Mock(side_effect=RuntimeError('another controller owns it'))
        test.stop = Mock()
        with self.assertRaises(RuntimeError):
            test.run()
        self.assertEqual(port.writes, [])
        test.stop.assert_not_called()

    def test_expired_lease_cannot_be_revived_by_a_read_or_send_motion(self):
        port = FakePort()
        test = module.MotorTest(port, io.StringIO())
        test.lease_acquired = True
        test.last_usb_write_ns = time.perf_counter_ns() - 2_000_000_000
        with contextlib.redirect_stdout(io.StringIO()):
            test.send('p')
            with self.assertRaises(RuntimeError):
                test.send('m30')
        self.assertEqual(port.writes, [b'p\n'])
        self.assertFalse(test.lease_alive())

    def test_stop_does_not_interfere_with_an_unowned_controller(self):
        port = FakePort()
        test = module.MotorTest(port, io.StringIO())
        with self.assertRaises(RuntimeError):
            test.stop()
        self.assertEqual(port.writes, [])

    def test_blocked_console_cannot_allow_a_motion_write_after_lease_expiry(self):
        port = FakePort()
        test = module.MotorTest(port, io.StringIO())
        clock = [100_000_000]
        test.lease_acquired = True
        test.last_usb_write_ns = 0

        def slow_print(*args, **kwargs):
            clock[0] = 800_000_000

        with patch.object(module.time, 'perf_counter_ns', side_effect=lambda: clock[0]), \
                patch('builtins.print', side_effect=slow_print), self.assertRaises(RuntimeError):
            test.send('m30')
        self.assertEqual(port.writes, [])
        self.assertFalse(test.lease_alive())

    def test_slow_logging_happens_after_motion_write_under_device_lease(self):
        port = FakePort()
        log = Mock()
        test = module.MotorTest(port, log)
        test.lease_acquired = True
        clock = [100_000_000]

        def slow_flush():
            self.assertEqual(port.writes, [b'm30\n'])
            clock[0] = 800_000_000

        log.flush.side_effect = slow_flush
        with patch.object(module.time, 'perf_counter_ns', side_effect=lambda: clock[0]), \
                contextlib.redirect_stdout(io.StringIO()):
            test.send('m30')
        self.assertFalse(test.lease_alive())

    def test_uncertain_release_does_not_retain_control_authority(self):
        port = FakePort()
        test = module.MotorTest(port, io.StringIO())
        test.lease_acquired, test.last_usb_write_ns = True, time.perf_counter_ns()
        test.wait = Mock(side_effect=TimeoutError('no mode release acknowledgement'))
        with contextlib.redirect_stdout(io.StringIO()), self.assertRaises(TimeoutError):
            test.release_lease()
        self.assertEqual(port.writes, [b'k 0\n'])
        self.assertFalse(test.lease_alive())

    def test_cleanup_can_release_test_mode_after_a_recorded_fault(self):
        port = FakePort()
        test = module.MotorTest(port, io.StringIO())
        test.lease_acquired, test.last_usb_write_ns = True, time.perf_counter_ns()
        test.faulted = True
        test.wait = Mock()
        with contextlib.redirect_stdout(io.StringIO()):
            test.release_lease()
        self.assertFalse(test.lease_alive())
        self.assertTrue(test.wait.call_args.kwargs['allow_fault'])


if __name__ == '__main__':
    unittest.main()
