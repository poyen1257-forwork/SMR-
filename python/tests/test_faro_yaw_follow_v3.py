import contextlib
import io
import json
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import faro_yaw_follow_v3 as follow
from streaming_motor_v3 import MotorSnapshot


class LatestTargetLoopTests(unittest.TestCase):
    def test_drain_delivers_every_packet_before_coalescing(self):
        source = Mock()
        samples = [dict(stream_version=1, yaw=yaw, host_read_ns=i + 1,
                        q_w=1, q_x=0, q_y=0, q_z=0)
                   for i, yaw in enumerate([170, 179, -179, -170])]
        source.recv.side_effect = [b''.join(json.dumps(s).encode() + b'\n' for s in samples),
                                   BlockingIOError]
        received = []
        latest, _ = follow.drain_latest_sample(source, bytearray(), 'imu', 'azimuth',
                                                received.append)
        self.assertEqual([sample['yaw_deg'] for sample in received], [170, 179, -179, -170])
        self.assertEqual(latest['yaw_deg'], -170)

    def test_busy_source_cannot_drain_forever_and_starve_control(self):
        source = Mock()
        source.recv.return_value = b'{"distance_mm":300,"azimuth_deg":0,"zenith_deg":90,"timestamp_ns":1}\n'
        follow.drain_latest_sample(source, bytearray(), 'faro', 'azimuth')
        self.assertEqual(source.recv.call_count, 4)

    def trace(self, targets, positions, yaw_batch=None, ack_latest=False):
        clock = [10.0]
        step = [-1]
        listener, imu_listener, imu, faro, selector = (Mock() for _ in range(5))
        listener.accept.return_value = (faro, ('127.0.0.1', 1234))
        submitted = []
        closed = []

        def select(timeout):
            step[0] += 1
            if step[0] > len(targets):
                raise KeyboardInterrupt
            clock[0] += 0.0101
            events = []
            if step[0] == 0:
                events.append((SimpleNamespace(fileobj=listener, data='faro_listener'), 1))
            return events + [(SimpleNamespace(fileobj=imu, data='imu'), 1),
                             (SimpleNamespace(fileobj=faro, data='faro'), 1)]

        def drain(channel, buffer, stream, mode, on_imu_sample=None, on_faro_sample=None):
            stamp = int(clock[0] * 1e9)
            if stream == 'imu':
                relative = 0 if step[0] == 0 else targets[step[0] - 1]
                raw_yaws = yaw_batch if yaw_batch is not None and step[0] == 1 else [-relative]
                for raw in raw_yaws:
                    packet = {'yaw_deg': follow.wrap_degrees(raw), 'source_time_ns': stamp}
                    on_imu_sample(packet)
                return packet, clock[0]
            packet = {'azimuth_deg': 0, 'distance_mm': 300, 'zenith_deg': 90,
                      'source_time_ns': stamp}
            on_faro_sample(packet)
            return packet, clock[0]

        class FakeMotor:
            def start(self):
                pass

            def snapshot(self):
                pos = positions[min(step[0], len(positions) - 1)]
                return MotorSnapshot(connected=True, position_deg=pos,
                                     position_received_at=clock[0],
                                     ack_sequence=submitted[-1][2] if ack_latest and submitted else 0)

            def publish_target(self, position, speed, sequence, stamp):
                submitted.append((position, speed, sequence))

            def drain_messages(self):
                return []

            def close(self, send_stop=False):
                closed.append(send_stop)
                return True

        selector.select.side_effect = select
        output = io.StringIO()
        with contextlib.ExitStack() as stack:
            stack.enter_context(patch.object(sys, 'argv', ['faro_yaw_follow_v3.py', '--arm']))
            args = follow.parse_args()
            stack.enter_context(contextlib.redirect_stdout(output))
            stack.enter_context(patch.object(follow.time, 'monotonic', side_effect=lambda: clock[0]))
            stack.enter_context(patch.object(follow, 'open_faro_listener', return_value=listener))
            stack.enter_context(patch.object(follow, 'open_tcp_listener', return_value=imu_listener))
            stack.enter_context(patch.object(follow, 'create_wifi_follow_selector', return_value=selector))
            stack.enter_context(patch.object(follow, 'StreamingMotorClient', return_value=FakeMotor()))
            stack.enter_context(patch.object(follow, 'YawTelemetryPublisher'))
            stack.enter_context(patch.object(follow, 'drain_latest_sample', side_effect=drain))
            stack.enter_context(patch.object(follow, 'read_motor_position', side_effect=AssertionError('blocking p used')))
            stack.enter_context(patch.object(follow, 'send_position_step', side_effect=AssertionError('blocking n used')))
            result = follow.run(args)
        self.assertEqual(result, 0, output.getvalue())
        self.assertEqual(closed, [bool(submitted)])
        return [entry[0] for entry in submitted], output.getvalue()

    def test_baseline_100_targets_98_97_even_if_encoder_and_ack_do_not_advance(self):
        targets, _ = self.trace([-2, -3], [100, 100, 100])
        self.assertEqual(targets, [98, 97])

    def test_reversal_to_current_position_cancels_previous_unfinished_target(self):
        targets, _ = self.trace([10, 0], [0, 0, 0])
        self.assertEqual(targets, [10, 0])

    def test_constant_final_goal_keeps_advancing_bounded_waypoints(self):
        targets, _ = self.trace([100] * 5, [0, 0, 30, 60, 90, 100])
        self.assertEqual(targets, [30, 60, 90, 100])

    def test_startup_receives_sensors_while_waiting_for_encoder_baseline(self):
        targets, _ = self.trace([1, 2, 3, 4], [None, None, 100, 100, 100])
        self.assertEqual(targets, [101, 102])

    def test_outstanding_absolute_target_is_refreshed_without_an_ack_gate(self):
        targets, _ = self.trace([2] * 15, [0] * 16)
        self.assertGreaterEqual(len(targets), 3)
        self.assertEqual(set(targets), {2})

    def test_reached_target_is_not_refreshed_or_accumulated_again(self):
        targets, _ = self.trace([2] * 15, [0, 0] + [2] * 14, ack_latest=True)
        self.assertEqual(targets, [2])

    def test_cancel_old_goal_is_refreshed_even_when_new_goal_equals_encoder(self):
        targets, _ = self.trace([10] + [0] * 15, [0] * 17)
        self.assertEqual(targets[:2], [10, 0])
        self.assertGreaterEqual(len(targets), 4)
        self.assertEqual(set(targets[1:]), {0})

    def test_two_turns_in_one_tcp_batch_are_not_lost(self):
        yaw_batch = list(range(10, 721, 10))
        positions = [0, 0] + [-30 * i for i in range(1, 25)]
        targets, output = self.trace([720] * 55, positions, yaw_batch=yaw_batch, ack_latest=True)
        self.assertEqual(targets, [-30 * i for i in range(1, 25)])
        self.assertIn('target=-720.00', output)


if __name__ == '__main__':
    unittest.main()
