"""Safety contracts for the pure engine; no sockets, clocks, or hardware I/O.

Known safety gaps deliberately remain ordinary failing tests, not expected
failures. The caller owns source-age validation and physical stop guarantees.
"""

import math
import unittest

from python.faro_startup_search import StartupSearch


class SearchTrace:
    def __init__(self, position=0.0, **settings):
        self.engine = StartupSearch(**settings)
        self.now = 10.0
        self.position = position
        self.actions = []

    def sample(self, *, dt=0.1, position=None, fresh=False, source_id=None,
               receipt_age=0.0, imu=True, connected=True):
        self.now += dt
        if position is not None:
            self.position = position
        action = self.engine.advance(
            now=self.now, position_deg=self.position,
            imu_fresh=imu, faro_connected=connected, faro_fresh=fresh,
            measurement_id=source_id,
            faro_received_at=self.now - receipt_age if fresh else None,
        )
        if action is not None:
            self.actions.append(action)
        return action

    def ack(self, action, successful=True, delay=0.0):
        self.now += delay
        self.engine.acknowledge(action, successful, self.now)


class StartupSearchTests(unittest.TestCase):
    def begin_search(self, position=0.0, **settings):
        trace = SearchTrace(position, **settings)
        stop = trace.sample()
        self.assertEqual(stop.kind, "stop")
        trace.ack(stop)
        self.assertIsNone(trace.sample())
        self.assertIsNone(trace.sample())
        move = trace.sample()
        self.assertEqual(move.kind, "move")
        self.assertAlmostEqual(move.degrees, 5.0)
        self.assertEqual(move.speed_dps, 30)
        trace.ack(move)
        return trace

    def begin_candidate(self):
        trace = self.begin_search()
        stop = trace.sample(position=1.0, fresh=True, source_id=100)
        self.assertEqual(stop.kind, "stop")
        self.assertEqual(trace.engine.phase, "stopping")
        trace.ack(stop)
        return trace

    def assert_failed(self, trace):
        self.assertEqual(trace.engine.phase, "failed", trace.engine.reason)
        self.assertTrue(trace.engine.reason)

    def test_precheck_always_stops_before_any_search_move(self):
        trace = SearchTrace()
        action = trace.sample()
        self.assertEqual(action.kind, "stop")
        self.assertEqual(trace.engine.phase, "stopping")
        self.assertIsNone(trace.sample())
        self.assertEqual([a.kind for a in trace.actions], ["stop"])

    def test_existing_signal_reaches_ready_without_scanning(self):
        trace = SearchTrace(position=721.0)
        stop = trace.sample(fresh=True, source_id=1)
        self.assertEqual(stop.kind, "stop")
        trace.ack(stop)
        for source_id in (2, 3):
            self.assertIsNone(trace.sample(fresh=True, source_id=source_id))
            self.assertNotEqual(trace.engine.phase, "ready")
        self.assertIsNone(trace.sample(fresh=True, source_id=4))
        self.assertEqual(trace.engine.phase, "ready")
        self.assertEqual([a.kind for a in trace.actions], ["stop"])
        self.assertEqual(trace.engine.origin, 721.0)

    def test_feedback_outage_rechecks_stop_without_replaying_old_target(self):
        trace = self.begin_search(position=100.0)
        origin, target = trace.engine.origin, trace.engine.target
        trace.engine.feedback_unavailable(trace.now)
        action = trace.sample(dt=10.0, position=102.0)
        self.assertEqual(action.kind, "stop")
        self.assertEqual(trace.engine.phase, "stopping", trace.engine.reason)
        self.assertEqual(trace.engine.origin, origin)
        self.assertIsNone(trace.engine.target)
        self.assertEqual(target, 105.0)
        self.assertEqual(len([a for a in trace.actions if a.kind == "move"]), 1)
        trace.ack(action)
        for _ in range(2):
            self.assertIsNone(trace.sample(position=102.0))
        move = trace.sample(position=102.0)
        self.assertEqual(move.kind, "move")
        self.assertEqual(trace.engine.origin, origin)
        self.assertEqual(trace.engine.target, 107.0)
        self.assertEqual(move.degrees, 5.0)

    def test_feedback_recovery_after_later_steps_stays_forward_and_bounded(self):
        for position in (7.0, 10.0, 354.0, 355.0):
            with self.subTest(position=position):
                trace = self.begin_search()
                trace.engine.feedback_unavailable(trace.now)
                stop = trace.sample(dt=10.0, position=position)
                self.assertEqual(stop.kind, "stop")
                trace.ack(stop)
                trace.sample()
                trace.sample()
                action = trace.sample()
                self.assertNotEqual(trace.engine.phase, "failed", trace.engine.reason)
                if position == 355.0:
                    self.assertEqual(action.kind, "stop")
                    self.assertTrue(trace.engine.finished_sweep)
                else:
                    self.assertEqual(action.kind, "move")
                    self.assertGreater(action.degrees, 0)
                    self.assertLessEqual(action.degrees, 5.0)
                    self.assertLessEqual(trace.engine.target, 355.0)

    def test_feedback_recovery_does_not_restart_active_search_budget(self):
        trace = self.begin_search()
        trace.engine.started_at = trace.now - 50.0
        trace.engine.feedback_unavailable(trace.now)
        stop = trace.sample(dt=10.0, position=2.0)
        trace.ack(stop)
        trace.sample()
        trace.sample()
        action = trace.sample()
        self.assertEqual(action.kind, "move")
        self.assertGreaterEqual(trace.now - trace.engine.started_at, 50.0)

    def test_feedback_outage_requires_new_stop_samples_before_lock(self):
        trace = self.begin_candidate()
        trace.sample(position=1.0, fresh=True, source_id=101)
        trace.engine.feedback_unavailable(trace.now)
        stop = trace.sample(dt=10.0, position=1.0, fresh=True, source_id=102)
        self.assertEqual(stop.kind, "stop")
        trace.ack(stop)
        self.assertNotEqual(trace.engine.phase, "ready")
        self.assertNotEqual(trace.engine.phase, "failed", trace.engine.reason)
        trace.sample(position=1.0, fresh=True, source_id=103)
        trace.sample(position=1.0, fresh=True, source_id=104)
        self.assertNotEqual(trace.engine.phase, "ready")
        trace.sample(position=1.0, fresh=True, source_id=105)
        self.assertEqual(trace.engine.phase, "ready", trace.engine.reason)

    def test_recovered_lock_gets_a_full_new_confirmation_window(self):
        trace = self.begin_candidate()
        for source_id in (101, 102):
            trace.sample(fresh=True, source_id=source_id)
        trace.engine.stop_verified = True
        trace.engine.stop_at = trace.now - 5.0
        trace.engine.confirm_at = trace.now - 1.9
        trace.engine.feedback_unavailable(trace.now)
        stop = trace.sample(dt=10.0, fresh=True, source_id=103)
        self.assertEqual(stop.kind, "stop")
        trace.ack(stop)
        for source_id in (104, 105, 106):
            trace.sample(fresh=True, source_id=source_id)
        self.assertEqual(trace.engine.phase, "ready", trace.engine.reason)

    def test_no_signal_stops_at_355_relative_to_multiturn_origin(self):
        trace = self.begin_search(position=721.0)
        origin = trace.engine.origin
        while trace.actions[-1].kind == "move":
            self.assertLess(len(trace.actions), 75, "Unbounded search")
            action = trace.sample(dt=0.25, position=trace.engine.target)
            self.assertIsNotNone(action)
            if action.kind == "move":
                self.assertGreater(action.degrees, 0.0)
                self.assertLessEqual(action.degrees, 5.0)
                self.assertEqual(action.speed_dps, 30)
                self.assertLessEqual(trace.engine.target - origin, 355.0)
            trace.ack(action)
        self.assertEqual(trace.actions[-1].kind, "stop")
        self.assertAlmostEqual(trace.position - origin, 355.0)
        moves = [a for a in trace.actions if a.kind == "move"]
        self.assertEqual(len(moves), 71)
        self.assertAlmostEqual(sum(a.degrees for a in moves), 355.0)
        for _ in range(3):
            self.assertIsNone(trace.sample())
        self.assert_failed(trace)

    def test_waits_for_each_step_to_arrive_before_next_move(self):
        trace = self.begin_search()
        for position in (0.5, 2.0, 4.7):
            self.assertIsNone(trace.sample(position=position))
        self.assertEqual(len([a for a in trace.actions if a.kind == "move"]), 1)
        action = trace.sample(position=5.0)
        self.assertEqual(action.kind, "move")
        self.assertAlmostEqual(action.degrees, 5.0)
        self.assertAlmostEqual(trace.engine.target, 10.0)

    def test_arrival_tolerance_does_not_allow_a_step_over_five_degrees(self):
        trace = self.begin_search()
        action = trace.sample(position=4.81)
        self.assertIsNotNone(action)
        self.assertEqual(action.kind, "move")
        self.assertLessEqual(action.degrees, 5.0)

    def test_first_signal_stops_then_requires_three_new_ids(self):
        trace = self.begin_candidate()
        for source_id in (101, 102):
            self.assertIsNone(trace.sample(fresh=True, source_id=source_id))
            self.assertNotEqual(trace.engine.phase, "ready")
        self.assertIsNone(trace.sample(fresh=True, source_id=103))
        self.assertEqual(trace.engine.phase, "ready")
        self.assertEqual([a.kind for a in trace.actions], ["stop", "move", "stop"])

    def test_candidate_id_cannot_be_reused_as_post_stop_confirmation(self):
        trace = self.begin_candidate()
        for _ in range(5):
            self.assertIsNone(trace.sample(fresh=True, source_id=100))
        self.assertNotEqual(trace.engine.phase, "ready")
        self.assertEqual(len(trace.engine.measurements), 0)

    def test_three_distinct_ids_still_require_three_stable_encoder_reads(self):
        trace = self.begin_candidate()
        for position, source_id in ((1.0, 101), (1.4, 102), (1.8, 103)):
            self.assertIsNone(trace.sample(position=position, fresh=True, source_id=source_id))
        self.assertNotEqual(trace.engine.phase, "ready")
        for _ in range(2):
            self.assertIsNone(trace.sample(position=1.8, fresh=True, source_id=103))
        self.assertEqual(trace.engine.phase, "ready")

    def test_duplicate_ids_with_new_receipt_times_never_count_as_new_measurements(self):
        trace = self.begin_candidate()
        for _ in range(5):
            self.assertIsNone(trace.sample(fresh=True, source_id=101))
        self.assertNotEqual(trace.engine.phase, "ready")
        self.assertEqual(len(trace.engine.measurements), 1)
        trace.sample(dt=2.1, fresh=True, source_id=101)
        self.assert_failed(trace)

    def test_out_of_order_ids_do_not_complete_confirmation(self):
        trace = self.begin_candidate()
        for source_id in (105, 104, 103, 102):
            self.assertIsNone(trace.sample(fresh=True, source_id=source_id))
        self.assertNotEqual(trace.engine.phase, "ready")
        self.assertEqual(len(trace.engine.measurements), 1)

    def test_missing_or_invalid_ids_do_not_complete_confirmation(self):
        for source_id in (None, 0, -1, True, "101", 101.0):
            with self.subTest(source_id=source_id):
                trace = self.begin_candidate()
                for _ in range(4):
                    trace.sample(fresh=True, source_id=source_id)
                self.assertNotEqual(trace.engine.phase, "ready")
                self.assertEqual(len(trace.engine.measurements), 0)

    def test_expired_or_future_receipt_does_not_count_even_with_fresh_flag(self):
        for receipt_age in (1.01, -0.01):
            with self.subTest(receipt_age=receipt_age):
                trace = self.begin_candidate()
                for source_id in (101, 102, 103):
                    trace.sample(fresh=True, source_id=source_id, receipt_age=receipt_age)
                self.assertNotEqual(trace.engine.phase, "ready")
                self.assertEqual(len(trace.engine.measurements), 0)

    def test_lock_window_eviction_prevents_accumulating_sparse_measurements(self):
        trace = self.begin_candidate()
        trace.sample(fresh=True, source_id=101)
        trace.sample(dt=0.6, fresh=True, source_id=102)
        trace.sample(dt=0.6, fresh=True, source_id=103)
        self.assertNotEqual(trace.engine.phase, "ready")
        self.assertEqual(len(trace.engine.measurements), 2)

    def test_loss_of_freshness_clears_partial_confirmation_and_does_not_rescan(self):
        trace = self.begin_candidate()
        trace.sample(fresh=True, source_id=101)
        trace.sample(fresh=True, source_id=102)
        self.assertIsNone(trace.sample(fresh=False))
        self.assert_failed(trace)
        self.assertEqual(len(trace.engine.measurements), 0)
        self.assertIsNone(trace.sample(fresh=True, source_id=103))
        self.assertEqual([a.kind for a in trace.actions], ["stop", "move", "stop"])

    def test_measurements_received_before_stop_ack_cannot_make_ready(self):
        trace = SearchTrace()
        stop = trace.sample()
        received_before_ack = trace.now + 0.05
        trace.ack(stop, delay=0.2)
        for source_id in (1, 2, 3):
            trace.sample(fresh=True, source_id=source_id,
                         receipt_age=trace.now + 0.1 - received_before_ack)
        self.assertNotEqual(trace.engine.phase, "ready")

    def test_stable_reads_after_stop_deadline_are_not_allowed_to_make_ready(self):
        trace = self.begin_candidate()
        trace.sample(dt=1.9, fresh=True, source_id=101)
        trace.sample(dt=0.05, fresh=True, source_id=102)
        trace.sample(dt=0.15, fresh=True, source_id=103)
        self.assert_failed(trace)

    def test_third_measurement_after_confirmation_deadline_cannot_make_ready(self):
        trace = self.begin_candidate()
        for _ in range(3):
            trace.sample(fresh=True, source_id=101)
        self.assertEqual(trace.engine.phase, "confirming")
        trace.sample(dt=1.2, fresh=True, source_id=102)
        trace.sample(dt=0.7, fresh=True, source_id=103)
        trace.sample(dt=0.2, fresh=True, source_id=104)
        self.assert_failed(trace)

    def test_pending_stop_ack_has_a_timeout(self):
        trace = SearchTrace()
        self.assertEqual(trace.sample().kind, "stop")
        self.assertIsNone(trace.sample(dt=2.1))
        self.assert_failed(trace)

    def test_unstable_encoder_after_confirmed_stop_times_out(self):
        trace = self.begin_candidate()
        for position in (1.0, 1.4, 1.8):
            trace.sample(dt=0.75, position=position, fresh=True, source_id=101)
        self.assert_failed(trace)

    def test_confirmation_without_distinct_ids_times_out(self):
        trace = self.begin_candidate()
        for _ in range(3):
            trace.sample(fresh=True, source_id=101)
        trace.sample(dt=2.1, fresh=True, source_id=101)
        self.assert_failed(trace)

    def test_range_guard_rejects_position_above_origin_plus_360(self):
        trace = self.begin_search(position=721.0)
        self.assertIsNone(trace.sample(position=1081.01))
        self.assert_failed(trace)

    def test_reverse_motion_below_origin_is_rejected(self):
        trace = self.begin_search(position=721.0)
        self.assertIsNone(trace.sample(position=720.4))
        self.assert_failed(trace)

    def test_reverse_motion_after_forward_progress_is_also_rejected(self):
        trace = self.begin_search(position=721.0)
        move = trace.sample(position=726.0)
        trace.ack(move)
        self.assertIsNone(trace.sample(position=725.0))
        self.assert_failed(trace)

    def test_large_encoder_jump_inside_360_guard_is_rejected_immediately(self):
        trace = self.begin_search()
        self.assertIsNone(trace.sample(position=100.0))
        self.assert_failed(trace)

    def test_stationary_encoder_stalls_after_two_seconds(self):
        trace = self.begin_search()
        self.assertIsNone(trace.sample(dt=1.0))
        self.assertEqual(trace.engine.phase, "searching")
        self.assertIsNone(trace.sample(dt=1.1))
        self.assert_failed(trace)

    def test_encoder_progress_refreshes_stall_deadline(self):
        trace = self.begin_search()
        for position in (0.2, 0.4, 0.6):
            self.assertIsNone(trace.sample(dt=1.0, position=position))
            self.assertEqual(trace.engine.phase, "searching")

    def test_search_total_timeout_is_independent_of_encoder_progress(self):
        trace = self.begin_search()
        self.assertIsNone(trace.sample(dt=60.01, position=1.0))
        self.assert_failed(trace)

    def test_failed_or_unknown_move_transaction_is_not_replayed(self):
        for result in (False, None):
            with self.subTest(result=result):
                trace = self.begin_search()
                trace.ack(trace.actions[-1], successful=result)
                self.assert_failed(trace)
                action_count = len(trace.actions)
                for position in (0.0, 2.0, 5.0):
                    self.assertIsNone(trace.sample(position=position))
                self.assertEqual(len(trace.actions), action_count)

    def test_failed_or_unknown_stop_transaction_never_becomes_ready(self):
        for result in (False, None):
            with self.subTest(result=result):
                trace = SearchTrace()
                stop = trace.sample(fresh=True, source_id=1)
                trace.ack(stop, successful=result)
                for source_id in (2, 3, 4):
                    self.assertIsNone(trace.sample(fresh=True, source_id=source_id))
                self.assert_failed(trace)

    def test_faro_disconnect_while_searching_fails_without_next_move(self):
        trace = self.begin_search()
        self.assertIsNone(trace.sample(connected=False))
        self.assert_failed(trace)

    def test_imu_stale_while_searching_fails_without_next_move(self):
        trace = self.begin_search()
        self.assertIsNone(trace.sample(imu=False))
        self.assert_failed(trace)

    def test_faro_disconnect_during_settling_fails_before_three_stable_reads(self):
        trace = self.begin_candidate()
        self.assertIsNone(trace.sample(connected=False))
        self.assert_failed(trace)

    def test_imu_stale_during_settling_fails_before_three_stable_reads(self):
        trace = self.begin_candidate()
        self.assertIsNone(trace.sample(imu=False))
        self.assert_failed(trace)

    def test_source_loss_during_settling_cannot_be_forgotten_after_recovery(self):
        for missing_source in ({"connected": False}, {"imu": False}):
            with self.subTest(missing_source=missing_source):
                trace = self.begin_candidate()
                trace.sample(**missing_source)
                for source_id in (101, 102, 103):
                    self.assertIsNone(trace.sample(fresh=True, source_id=source_id))
                self.assert_failed(trace)

    def test_freshness_loss_during_settling_is_terminal_not_a_new_confirmation(self):
        trace = self.begin_candidate()
        trace.sample(fresh=False)
        for source_id in (101, 102, 103):
            self.assertIsNone(trace.sample(fresh=True, source_id=source_id))
        self.assert_failed(trace)

    def test_faro_disconnect_after_settling_prevents_ready(self):
        trace = self.begin_candidate()
        trace.sample(fresh=True, source_id=101)
        trace.sample(fresh=True, source_id=102)
        self.assertIsNone(trace.sample(connected=False, fresh=True, source_id=103))
        self.assert_failed(trace)

    def test_nonfinite_encoder_and_time_fail_closed(self):
        for value in (math.nan, math.inf, -math.inf):
            for field in ("position_deg", "now"):
                with self.subTest(field=field, value=value):
                    trace = self.begin_search()
                    args = dict(now=trace.now + 0.1, position_deg=0.0,
                                imu_fresh=True, faro_connected=True, faro_fresh=False)
                    args[field] = value
                    self.assertIsNone(trace.engine.advance(**args))
                    self.assert_failed(trace)

    def test_same_or_reversed_local_time_does_not_count_encoder_samples(self):
        trace = self.begin_candidate()
        for source_id in (101, 102, 103):
            trace.sample(dt=0.0, fresh=True, source_id=source_id)
        self.assertEqual(len(trace.engine.stop_positions), 0)
        self.assertNotEqual(trace.engine.phase, "ready")
        trace.sample(dt=-0.1, fresh=True, source_id=104)
        self.assertEqual(len(trace.engine.stop_positions), 0)

    def test_ready_is_terminal_and_does_not_restart_a_search(self):
        trace = self.begin_candidate()
        for source_id in (101, 102, 103):
            trace.sample(fresh=True, source_id=source_id)
        self.assertEqual(trace.engine.phase, "ready")
        action_count = len(trace.actions)
        self.assertIsNone(trace.sample(dt=10.0, imu=False, connected=False))
        self.assertEqual(trace.engine.phase, "ready")
        self.assertEqual(len(trace.actions), action_count)


if __name__ == "__main__":
    unittest.main()
