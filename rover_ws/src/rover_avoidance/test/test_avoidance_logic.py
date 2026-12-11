"""Avoidance FSM tests, including a closed-loop run in a simulated room (no ROS needed).

    cd src/rover_avoidance && python3 -m pytest -q test/
"""
import math
import random

import pytest

from rover_avoidance.avoidance_logic import AvoidConfig, Avoider, State


def feed(av, t, r, gz=0.0):
    av.on_range(t, r)
    av.on_gyro(gz)
    return av.step(t)


def test_waits_without_sensor_data():
    av = Avoider()
    assert av.step(0.0) == (0.0, 0.0)
    assert av.state == State.WAIT


def test_cruises_when_clear():
    av = Avoider()
    v, w = feed(av, 0.0, 2.0)
    assert av.state == State.CRUISE and v == pytest.approx(0.15) and w == 0.0


def test_slows_then_backs_up():
    av = Avoider()
    for i in range(5):
        feed(av, i * 0.06, 0.4)
    assert av.state == State.SLOW
    for i in range(5, 10):
        v, _ = feed(av, i * 0.06, 0.2)
    assert av.state == State.BACKUP and v < 0


def test_single_spike_is_filtered():
    av = Avoider()
    for i in range(5):
        feed(av, i * 0.06, 2.0)
    feed(av, 0.30, 0.05)                 # one bogus echo
    assert av.state == State.CRUISE


def test_inf_reading_means_clear():
    av = Avoider()
    for i in range(5):
        feed(av, i * 0.06, math.inf)
    assert av.state == State.CRUISE


def test_stale_sensor_stops_the_robot():
    av = Avoider()
    feed(av, 0.0, 2.0)
    av.on_gyro(0.0)
    assert av.step(1.0) == (0.0, 0.0)    # no range for 1 s
    assert av.state == State.WAIT


def test_turn_uses_gyro_angle_and_alternates_direction():
    cfg = AvoidConfig()
    av = Avoider(cfg)
    t = 0.0
    for _ in range(6):
        feed(av, t, 0.1)
        t += 0.05
    while av.state == State.BACKUP:
        feed(av, t, 0.3)
        t += 0.05
    assert av.state == State.TURN
    first_dir = None
    while av.state == State.TURN:
        v, w = feed(av, t, 2.0, gz=1.2 if first_dir is None else first_dir * 1.2)
        first_dir = first_dir or math.copysign(1, w)
        t += 0.05
    assert av.state == State.CRUISE
    assert av._turn_dir == -first_dir


def test_full_circle_blocked_means_stuck():
    av = Avoider()
    t = 0.0
    for _ in range(200):                # 10 s boxed in on every side
        feed(av, t, 0.1, gz=1.2)
        t += 0.05
    assert av.state == State.STUCK
    assert av.step(t) == (0.0, 0.0)
    av.reset()
    assert av.state == State.WAIT


# ------------------------------------------------------------------ closed loop in a room

def raycast_box(x, y, th, half=1.5):
    """Distance along heading th from (x, y) to the walls of a square room [-half, half]^2."""
    dists = []
    c, s = math.cos(th), math.sin(th)
    if c > 1e-9:
        dists.append((half - x) / c)
    if c < -1e-9:
        dists.append((-half - x) / c)
    if s > 1e-9:
        dists.append((half - y) / s)
    if s < -1e-9:
        dists.append((-half - y) / s)
    return min(dists)


def ultrasonic(x, y, th, half_cone=math.radians(15)):
    """HC-SR04-like reading: nearest return inside a +/-15 deg cone (5 rays)."""
    return min(raycast_box(x, y, th + k * half_cone / 2) for k in (-2, -1, 0, 1, 2))


@pytest.mark.parametrize('seed', [0, 1, 2, 3, 4])
def test_closed_loop_room_never_hits_a_wall(seed):
    """2 minutes in a 3x3 m room: 15 deg sensor cone, noise, bogus echoes, 60 ms ping rate."""
    rng = random.Random(seed)
    av = Avoider()
    x, y, th = rng.uniform(-0.5, 0.5), rng.uniform(-0.5, 0.5), rng.uniform(-math.pi, math.pi)
    dt = 0.02
    v = w = 0.0
    min_clearance = 10.0
    distance = 0.0
    for i in range(int(120 / dt)):
        t = i * dt
        if i % 3 == 0:                                           # ultrasonic at ~16 Hz
            r = ultrasonic(x, y, th) + rng.gauss(0, 0.01)
            if rng.random() < 0.03:
                r = rng.choice([0.05, math.inf])                 # occasional bogus echo
            av.on_range(t, r)
        av.on_gyro(w + rng.gauss(0, 0.02))
        v, w = av.step(t)
        # robot motion (unicycle)
        x += v * math.cos(th) * dt
        y += v * math.sin(th) * dt
        th += w * dt
        distance += abs(v) * dt
        # clearance of a 0.12 m-wide robot body (half-width 0.06 m) to the nearest wall
        min_clearance = min(min_clearance, 1.5 - abs(x) - 0.06, 1.5 - abs(y) - 0.06)
    assert min_clearance > 0.0, 'robot body touched a wall'
    assert av.state != State.STUCK
    assert distance > 5.0, 'robot should keep exploring, not freeze'
