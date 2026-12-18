"""Small, testable helpers for short-term MTi inertial dead reckoning."""

from __future__ import annotations

import math


SAMPLE_TIME_FINE_HZ = 10_000


def enu_to_startup_xy(
    acceleration_enu: tuple[float, float, float], yaw0_radians: float
) -> tuple[float, float, float]:
    """Express Xsens ENU vectors in the horizontal frame used at startup."""
    east, north, up = acceleration_enu
    c = math.cos(yaw0_radians)
    s = math.sin(yaw0_radians)
    return c * east + s * north, -s * east + c * north, up


def sample_interval(
    current_time_fine: int,
    previous_time_fine: int,
) -> float:
    """Return elapsed device-clock seconds without checking packet continuity."""
    tick_delta = (current_time_fine - previous_time_fine) & 0xFFFFFFFF
    dt = tick_delta / SAMPLE_TIME_FINE_HZ
    if not 0.001 <= dt <= 0.05:
        raise ValueError(f"invalid SampleTimeFine interval: {dt:.6f}s")

    return dt


def integrate_xy(
    position: tuple[float, float],
    velocity: tuple[float, float],
    acceleration_previous: tuple[float, float],
    acceleration_current: tuple[float, float],
    dt: float,
) -> tuple[tuple[float, float], tuple[float, float]]:
    """Integrate horizontal acceleration using trapezoidal sample averaging."""
    average_ax = 0.5 * (acceleration_previous[0] + acceleration_current[0])
    average_ay = 0.5 * (acceleration_previous[1] + acceleration_current[1])
    next_position = (
        position[0] + velocity[0] * dt + 0.5 * average_ax * dt * dt,
        position[1] + velocity[1] * dt + 0.5 * average_ay * dt * dt,
    )
    next_velocity = (
        velocity[0] + average_ax * dt,
        velocity[1] + average_ay * dt,
    )
    return next_position, next_velocity
