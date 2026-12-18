"""Bounded, one-way startup acquisition of valid FARO measurements.

This verifies a measurement lock, not the optical normal of an SMR. Call advance
only after a new encoder read. No hardware or network I/O is performed here.
"""

from collections import deque
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class SearchAction:
    kind: str
    degrees: float = 0.0
    speed_dps: int = 30


class StartupSearch:
    def __init__(self, *, sweep_deg=360.0, stop_margin_deg=5.0, step_deg=5.0,
                 speed_dps=30, position_tolerance_deg=0.2,
                 stop_span_deg=0.15, stop_samples=3, lock_samples=3,
                 lock_window_s=1.0, stop_timeout_s=2.0,
                 confirmation_timeout_s=2.0, stall_timeout_s=2.0,
                 search_timeout_s=60.0):
        values = (sweep_deg, stop_margin_deg, step_deg, position_tolerance_deg,
                  stop_span_deg, lock_window_s, stop_timeout_s,
                  confirmation_timeout_s, stall_timeout_s, search_timeout_s)
        if (not all(math.isfinite(v) for v in values)
                or not 0 < stop_margin_deg < sweep_deg <= 360
                or step_deg <= 0 or not 1 <= speed_dps <= 180
                or position_tolerance_deg <= 0 or stop_span_deg <= 0
                or stop_samples < 3 or lock_samples < 2
                or min(values[5:]) <= 0):
            raise ValueError("Invalid startup-search settings")
        self.sweep_deg = float(sweep_deg)
        self.travel_limit_deg = self.sweep_deg - stop_margin_deg
        self.step_deg = float(step_deg)
        self.speed_dps = int(speed_dps)
        self.tolerance = position_tolerance_deg
        self.stop_span = stop_span_deg
        self.lock_window = lock_window_s
        self.stop_timeout = stop_timeout_s
        self.confirmation_timeout = confirmation_timeout_s
        self.stall_timeout = stall_timeout_s
        self.search_timeout = search_timeout_s
        self.phase = "precheck"
        self.reason = ""
        self.origin = None
        self.target = None
        self.last_progress_position = None
        self.last_progress_at = None
        self.started_at = None
        self.stop_at = None
        self.confirm_at = None
        self.stop_acknowledged = False
        self.stop_verified = False
        self.candidate = False
        self.finished_sweep = False
        self.stop_positions = deque(maxlen=stop_samples)
        self.measurements = deque(maxlen=lock_samples)
        self.last_measurement_id = None
        self.last_position_at = None
        self.previous_position = None
        self.feedback_paused_at = None

    def feedback_unavailable(self, now):
        """Pause acquisition until a new position is known; do not replay motion."""
        if self.feedback_paused_at is None:
            self.feedback_paused_at = now

    def fail(self, reason):
        self.phase = "failed"
        self.reason = reason

    def acknowledge(self, action, successful, now):
        if not successful:
            self.fail("Motor transaction was not confirmed; motion is not replayed.")
        elif action.kind == "stop":
            self.stop_acknowledged = True
            self.stop_at = now
            self.stop_verified = False
            self.stop_positions.clear()
            self.measurements.clear()

    def _stop(self, now, candidate=False):
        self.phase = "stopping"
        self.candidate = candidate
        self.stop_acknowledged = False
        self.stop_verified = False
        self.stop_at = now
        self.stop_positions.clear()
        self.measurements.clear()
        self.target = None
        return SearchAction("stop")

    def confirm_initial_stop(self, now):
        """Begin encoder verification after the transport completed initial m 0."""
        if self.phase != "precheck":
            raise RuntimeError("Initial stop can only initialize a new acquisition.")
        action = self._stop(now)
        self.acknowledge(action, True, now)

    def advance(self, *, now, position_deg, imu_fresh, faro_connected,
                faro_fresh, measurement_id=None, faro_received_at=None):
        if self.phase in ("ready", "failed"):
            return None
        if not math.isfinite(now) or not math.isfinite(position_deg):
            self.fail("Invalid encoder feedback.")
            return None
        feedback_recovered = self.feedback_paused_at is not None
        if feedback_recovered:
            # Preserve the remaining active-search budget and physical boundary.
            if self.started_at is not None:
                self.started_at += max(0.0, now - self.feedback_paused_at)
            self.feedback_paused_at = None
        if self.last_position_at is not None and now <= self.last_position_at:
            return None
        self.last_position_at = now

        if not faro_fresh:
            self.measurements.clear()
        elif (type(measurement_id) is int and measurement_id > 0
              and (self.last_measurement_id is None
                   or measurement_id > self.last_measurement_id)
              and faro_received_at is not None
              and 0 <= now - faro_received_at <= self.lock_window):
            self.last_measurement_id = measurement_id
            if (self.phase in ("stopping", "confirming") and self.stop_acknowledged
                    and faro_received_at > self.stop_at):
                self.measurements.append((measurement_id, faro_received_at))
        while self.measurements and now - self.measurements[0][1] > self.lock_window:
            self.measurements.popleft()

        if self.phase == "precheck":
            return self._stop(now)
        if self.origin is not None and (
            position_deg - self.origin > self.sweep_deg
            or position_deg < self.origin - 0.5
            or (self.previous_position is not None
                and position_deg < self.previous_position - 0.5)
        ):
            self.fail("Encoder exceeded the search range or moved backwards.")
            return None
        self.previous_position = position_deg
        if self.started_at is not None and now - self.started_at > self.search_timeout:
            self.fail("Startup search timed out.")
            return None
        if feedback_recovered:
            # Firmware may have stopped during RX loss; verify a fresh stop
            # instead of waiting for or replaying the previous relative move.
            self.last_progress_position = position_deg
            self.last_progress_at = now
            self.confirm_at = None
            return self._stop(now, candidate=faro_fresh)

        if self.phase in ("stopping", "confirming"):
            if (self.confirm_at is not None
                    and now - self.confirm_at > self.confirmation_timeout):
                self.fail("Stable fresh FARO measurements were not confirmed in time.")
                return None
            if self.candidate and (not imu_fresh or not faro_connected or not faro_fresh):
                self.fail("A required source disappeared during lock confirmation.")
                return None
            if not self.stop_verified and now - self.stop_at > self.stop_timeout:
                self.fail("Stop acknowledgement or encoder settling timed out.")
                return None
            if not self.stop_acknowledged:
                return None
            self.stop_positions.append(position_deg)
            stable = (len(self.stop_positions) == self.stop_positions.maxlen
                      and max(self.stop_positions) - min(self.stop_positions) <= self.stop_span)
            if not stable:
                if self.stop_verified:
                    self.fail("Encoder moved again during lock confirmation.")
                return None
            self.stop_verified = True
            if not imu_fresh or not faro_connected:
                if self.candidate:
                    self.fail("A required source disappeared during lock confirmation.")
                return None
            if self.origin is None:
                self.origin = position_deg
            if len(self.measurements) == self.measurements.maxlen and faro_fresh:
                self.phase = "ready"
                return None
            if self.candidate or faro_fresh:
                self.candidate = True
                self.phase = "confirming"
                if self.confirm_at is None:
                    self.confirm_at = now
                if not faro_fresh or now - self.confirm_at > self.confirmation_timeout:
                    self.fail("Stable fresh FARO measurements were not confirmed.")
                return None
            if self.finished_sweep:
                self.fail("No FARO measurement acquired within the one-turn search budget.")
                return None
            self.phase = "searching"
            if self.started_at is None:
                self.started_at = now

        if not imu_fresh or not faro_connected:
            self.fail("A required source disappeared while searching.")
            return None
        if faro_fresh:
            self.confirm_at = None
            return self._stop(now, candidate=True)
        if self.target is not None:
            if position_deg > self.target + 0.5:
                self.fail("Unexpected encoder jump beyond the commanded search step.")
                return None
            if abs(position_deg - self.last_progress_position) >= 0.1:
                self.last_progress_position = position_deg
                self.last_progress_at = now
            if abs(position_deg - self.target) > self.tolerance:
                if now - self.last_progress_at > self.stall_timeout:
                    self.fail("Encoder made no progress toward the search target.")
                return None
        completed_target = max(self.origin, position_deg) if self.target is None else self.target
        if completed_target >= self.origin + self.travel_limit_deg - self.tolerance:
            self.finished_sweep = True
            return self._stop(now)
        self.target = min(completed_target + self.step_deg, position_deg + self.step_deg,
                          self.origin + self.travel_limit_deg)
        delta = self.target - position_deg
        if delta <= 0:
            self.fail("Search target is not forward of the measured position.")
            return None
        self.last_progress_at = now
        self.last_progress_position = position_deg
        return SearchAction("move", delta, self.speed_dps)
