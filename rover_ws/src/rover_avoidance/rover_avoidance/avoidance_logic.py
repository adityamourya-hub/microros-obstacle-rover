"""Reactive obstacle-avoidance state machine for a rover with ONE forward ultrasonic sensor
and a gyro (ROS-free, unit-tested).

States
    WAIT      no fresh sensor data yet (or data went stale) -> stand still
    CRUISE    path clear -> cruise_speed
    SLOW      obstacle inside slow_distance -> slow_speed (gives the sensor time to confirm)
    BACKUP    obstacle inside stop_distance -> reverse for backup_time
    TURN      rotate in place, angle measured by integrating the gyro, until turn_angle
              (110 deg) is reached AND clear_distance is free ahead; alternate direction
    STUCK     turned a full circle and everything is blocked -> stop, need a human

Inputs are filtered: median of the last 5 ranges, because HC-SR04 readings spike
(multipath, soft surfaces, missed echoes) and a single bad reading must not trigger a backup.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from enum import Enum
from statistics import median
from typing import Optional, Tuple


class State(str, Enum):
    WAIT = 'WAIT'
    CRUISE = 'CRUISE'
    SLOW = 'SLOW'
    BACKUP = 'BACKUP'
    TURN = 'TURN'
    STUCK = 'STUCK'


@dataclass
class AvoidConfig:
    cruise_speed: float = 0.15       # m/s
    slow_speed: float = 0.07
    slow_distance: float = 0.50      # m
    stop_distance: float = 0.30      # > firmware REFLEX_STOP_M (0.15): host acts first
    clear_distance: float = 0.80     # leave TURN only when this much free space is ahead
    backup_speed: float = -0.08
    backup_time: float = 0.8         # s
    turn_rate: float = 1.2           # rad/s
    # Turn MORE than 90 deg: after a head-on stop the new heading points away from that wall
    # instead of running parallel to it, where a forward sensor sees nothing. In the closed-loop
    # room test (20 x 10 min) this raised the minimum wall clearance from ~2 cm (80 deg) to 5 cm.
    turn_angle: float = math.radians(110)
    max_range: float = 4.0           # +inf readings are clamped to this
    sensor_timeout: float = 0.5      # s without range -> WAIT
    median_window: int = 5


class Avoider:

    def __init__(self, cfg: Optional[AvoidConfig] = None):
        self.cfg = cfg or AvoidConfig()
        self.state = State.WAIT
        self._ranges = deque(maxlen=self.cfg.median_window)
        self._last_range_t: Optional[float] = None
        self._gyro_z = 0.0
        self._last_t: Optional[float] = None
        self._state_t0 = 0.0
        self._turned = 0.0           # |rad| rotated in current TURN
        self._turn_dir = 1.0         # +1 left (CCW), -1 right
        self._total_turn = 0.0       # rad rotated since last forward progress

    # ---------------- inputs
    def on_range(self, t: float, r: float) -> None:
        if math.isinf(r) or math.isnan(r) or r > self.cfg.max_range:
            r = self.cfg.max_range
        self._ranges.append(r)
        self._last_range_t = t

    def on_gyro(self, gz: float) -> None:
        self._gyro_z = gz

    @property
    def filtered_range(self) -> Optional[float]:
        return median(self._ranges) if self._ranges else None

    # ---------------- control step
    def step(self, t: float) -> Tuple[float, float]:
        """Advance the state machine; returns (linear.x, angular.z)."""
        c = self.cfg
        dt = 0.0 if self._last_t is None else max(0.0, t - self._last_t)
        self._last_t = t

        if self.state == State.STUCK:          # latched until reset()
            return 0.0, 0.0

        stale = self._last_range_t is None or (t - self._last_range_t) > c.sensor_timeout
        if stale:
            self._set(State.WAIT, t)
            return 0.0, 0.0
        r = self.filtered_range

        if self.state == State.WAIT:
            self._set(State.CRUISE, t)

        if self.state in (State.CRUISE, State.SLOW):
            if r < c.stop_distance:
                self._set(State.BACKUP, t)
            elif r < c.slow_distance:
                self.state = State.SLOW
                return c.slow_speed, 0.0
            else:
                self.state = State.CRUISE
                self._total_turn = 0.0          # forward progress resets the stuck counter
                return c.cruise_speed, 0.0

        if self.state == State.BACKUP:
            if t - self._state_t0 < c.backup_time:
                return c.backup_speed, 0.0
            self._turned = 0.0
            self._set(State.TURN, t)

        if self.state == State.TURN:
            # integrate the gyro: |angle| rotated so far in this turn
            self._turned += abs(self._gyro_z) * dt
            self._total_turn += abs(self._gyro_z) * dt
            if self._total_turn >= 2 * math.pi:
                self._set(State.STUCK, t)
                return 0.0, 0.0
            if self._turned >= c.turn_angle and r >= c.clear_distance:
                self._turn_dir = -self._turn_dir   # next time turn the other way
                self._set(State.CRUISE, t)
                return c.cruise_speed, 0.0
            return 0.0, self._turn_dir * c.turn_rate

        return 0.0, 0.0

    def reset(self):
        """Clear STUCK (e.g. after a human moved the robot)."""
        self.state = State.WAIT
        self._total_turn = 0.0
        self._ranges.clear()

    def _set(self, s: State, t: float):
        if s != self.state:
            self.state = s
            self._state_t0 = t
