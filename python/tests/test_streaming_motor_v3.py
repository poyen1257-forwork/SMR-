import socket
import threading
import time
import unittest
from unittest.mock import patch

from streaming_motor_v3 import StreamingMotorClient


def wait_until(predicate, timeout=1.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.002)
    return bool(predicate())


class StreamingMotorTests(unittest.TestCase):
    def test_targets_continue_without_ack_or_new_position(self):
        listener = socket.socket()
        listener.bind(('127.0.0.1', 0))
        listener.listen()
        listener.settimeout(2)
        lines, errors = [], []
        stop = threading.Event()

        def peer():
            try:
                channel, _ = listener.accept()
                with channel:
                    channel.settimeout(0.05)
                    buffer = b''
                    while not stop.is_set():
                        try:
                            data = channel.recv(4096)
                        except socket.timeout:
                            continue
                        if not data:
                            break
                        buffer += data
                        while b'\n' in buffer:
                            line, buffer = buffer.split(b'\n', 1)
                            lines.append(line)
                            if line == b'p' and not any(x.startswith(b't ') for x in lines):
                                channel.sendall(b'POS_CDEG,10000\n')
                            # Deliberately never send LAT and never update position after t.
            except BaseException as error:
                errors.append(error)

        worker = threading.Thread(target=peer)
        worker.start()
        motor = StreamingMotorClient('127.0.0.1', listener.getsockname()[1])
        try:
            motor.start()
            self.assertTrue(wait_until(lambda: motor.snapshot().position_deg == 100))
            motor.publish_target(98, 180, 1, 123)
            self.assertTrue(wait_until(lambda: any(x.startswith(b't 98.00 180 1 ') for x in lines)))
            motor.publish_target(97, 180, 2, 124)
            self.assertTrue(wait_until(lambda: any(x.startswith(b't 97.00 180 2 ') for x in lines)))
            self.assertEqual(motor.snapshot().ack_sequence, 0)
            self.assertEqual(motor.snapshot().position_deg, 100)
            self.assertIsNone(motor.snapshot().error)
        finally:
            stop_written = motor.close(send_stop=True)
            wait_until(lambda: b's' in lines)
            stop.set()
            worker.join(2)
            listener.close()
        self.assertFalse(worker.is_alive())
        self.assertFalse(errors, errors)
        self.assertIn(b's', lines)
        self.assertTrue(stop_written)

    def test_pending_targets_are_coalesced_and_validation_is_local(self):
        motor = StreamingMotorClient('unused', 5007)
        for sequence in range(100):
            motor.publish_target(sequence / 100, 180, sequence + 1, 0)
        self.assertEqual(motor._latest.position_cdeg, 99)
        self.assertEqual(motor._latest.sequence, 100)
        for value in (float('nan'), float('inf'), 1e308, 21474836.48):
            with self.assertRaises(ValueError):
                motor.publish_target(value, 180, 101, 0)

    def test_feedback_and_ack_do_not_reset_baseline_or_move(self):
        motor = StreamingMotorClient('unused', 5007)
        motor._accept_line(b'POS_CDEG,-1234')
        self.assertEqual(motor.snapshot().position_deg, -12.34)
        motor._accept_line(b'POS_CDEG,invalid')
        motor._accept_line(b'LAT,9,0,0,10,20')
        motor._accept_line(b'LAT,8,0,0,10,20')
        self.assertEqual(motor.snapshot().ack_sequence, 9)
        self.assertEqual(motor.snapshot().position_deg, -12.34)
        motor._accept_line(b'TX_FAIL,10')
        self.assertEqual(motor.snapshot().consecutive_tx_failures, 1)
        motor._accept_line(b'TX_FAIL,0')
        motor._accept_line(b'POS_CDEG,-1200')
        self.assertEqual(motor.snapshot().consecutive_tx_failures, 1)
        motor._accept_line(b'LAT,11,0,0,10,20')
        self.assertEqual(motor.snapshot().consecutive_tx_failures, 0)
        self.assertIsNone(motor._latest)

    def test_partial_lines_finish_before_newest_target_and_stop(self):
        sent = bytearray()
        motor = StreamingMotorClient('unused', 5007)
        motor.publish_target(1, 180, 1, 0)

        class PartialSocket:
            calls = 0

            def setsockopt(self, *args):
                pass

            def setblocking(self, *args):
                pass

            def send(self, data):
                self.calls += 1
                if self.calls == 1:
                    sent.extend(data[:3])
                    for seq in range(2, 101):
                        motor.publish_target(seq, 180, seq, 0)
                    return 3
                if self.calls == 2:
                    raise BlockingIOError
                sent.extend(data[:3])
                complete = sent.split(b'\n')[:-1]
                if any(line.startswith(b't 100.00 ') for line in complete):
                    with motor._lock:
                        motor._send_stop = True
                        motor._closing.set()
                return min(3, len(data))

            def close(self):
                pass

        channel = PartialSocket()
        with patch('streaming_motor_v3.socket.create_connection', return_value=channel), \
                patch('streaming_motor_v3.select.select', side_effect=lambda r, w, e, t: ([], w, [])):
            motor._run()
        complete = bytes(sent).splitlines()
        targets = [line for line in complete if line.startswith(b't ')]
        self.assertEqual(len(targets), 2, complete)
        self.assertTrue(targets[0].startswith(b't 1.00 180 1 '))
        self.assertTrue(targets[1].startswith(b't 100.00 180 100 '))
        self.assertEqual(complete[-1], b's')
        self.assertTrue(motor.snapshot().stop_written)
        self.assertIsNone(motor.snapshot().error)

    def test_backpressure_does_not_report_an_unwritten_stop_as_sent(self):
        motor = StreamingMotorClient('unused', 5007)
        channel = unittest.mock.Mock()
        motor._send_stop = True
        motor._closing.set()
        clock = [0.0]

        def blocked(*args):
            clock[0] += 0.05
            return [], [], []

        with patch('streaming_motor_v3.socket.create_connection', return_value=channel), \
                patch('streaming_motor_v3.select.select', side_effect=blocked), \
                patch('streaming_motor_v3.time.monotonic', side_effect=lambda: clock[0]):
            motor._run()
        self.assertFalse(motor.close(send_stop=True))
        channel.send.assert_not_called()


if __name__ == '__main__':
    unittest.main()
