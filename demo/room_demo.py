#!/usr/bin/env python3
"""Animate the closed-loop room run from test/test_avoidance_logic.py (no ROS, no ESP32).

Same setup as the unit test: 3 x 3 m room, HC-SR04-like reading = nearest return in a +/-15 deg
cone (the test's own ultrasonic() helper), ~16 Hz pings with 1 cm noise and 3 % bogus echoes,
noisy gyro, unicycle motion, and the repo's Avoider state machine with its default
AvoidConfig (= config/avoider.yaml). Only the drawing is new.

Usage:  python3 demo/room_demo.py --out docs/demo [--seed 3] [--seconds 90]
"""
import argparse
import math
import os
import random
import sys

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PKG = os.path.join(ROOT, "rover_ws/src/rover_avoidance")
sys.path.insert(0, PKG)
sys.path.insert(0, os.path.join(PKG, "test"))
from rover_avoidance.avoidance_logic import Avoider, State  # noqa: E402
from test_avoidance_logic import ultrasonic  # noqa: E402

COL = {State.WAIT: (150, 150, 150), State.CRUISE: (80, 170, 60), State.SLOW: (40, 190, 230),
       State.BACKUP: (60, 90, 230), State.TURN: (220, 130, 40), State.STUCK: (40, 40, 200)}  # BGR


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(ROOT, "docs/demo"))
    ap.add_argument("--seed", type=int, default=3)
    ap.add_argument("--seconds", type=float, default=90.0)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    rng = random.Random(a.seed)
    av = Avoider()
    x, y, th = rng.uniform(-0.5, 0.5), rng.uniform(-0.5, 0.5), rng.uniform(-math.pi, math.pi)
    dt, v, w = 0.02, 0.0, 0.0
    trail, frames = [], []
    min_clear, dist, counts, last_state = 10.0, 0.0, {}, None
    r = None
    S, PAD = 200, 30                                   # px per metre, margin
    size = int(3 * S + 2 * PAD)
    to_px = lambda px, py: (int(PAD + (px + 1.5) * S), int(PAD + (1.5 - py) * S))  # noqa: E731
    for i in range(int(a.seconds / dt)):
        t = i * dt
        if i % 3 == 0:
            r = ultrasonic(x, y, th) + rng.gauss(0, 0.01)
            if rng.random() < 0.03:
                r = rng.choice([0.05, math.inf])
            av.on_range(t, r)
        av.on_gyro(w + rng.gauss(0, 0.02))
        v, w = av.step(t)
        if av.state != last_state:
            counts[av.state] = counts.get(av.state, 0) + 1
            last_state = av.state
        x += v * math.cos(th) * dt
        y += v * math.sin(th) * dt
        th += w * dt
        dist += abs(v) * dt
        min_clear = min(min_clear, 1.5 - abs(x) - 0.06, 1.5 - abs(y) - 0.06)
        trail.append((x, y))
        if i % 25 == 0:                                # one frame every 0.5 s
            img = np.full((size + 100, size, 3), 250, np.uint8)
            cv2.rectangle(img, to_px(-1.5, 1.5), to_px(1.5, -1.5), (40, 40, 40), 4)
            for gx in np.arange(-1.0, 1.01, 0.5):
                cv2.line(img, to_px(gx, -1.5), to_px(gx, 1.5), (228, 228, 228), 1)
                cv2.line(img, to_px(-1.5, gx), to_px(1.5, gx), (228, 228, 228), 1)
            if len(trail) > 1:
                cv2.polylines(img, [np.array([to_px(*p) for p in trail[::5]], np.int32)], False, (210, 160, 120), 2, cv2.LINE_AA)
            # sensor cone
            fr = av.filtered_range or 0.0
            rr = min(fr, 4.0)
            cone = [to_px(x, y)] + [to_px(x + rr * math.cos(th + k), y + rr * math.sin(th + k))
                                    for k in np.linspace(-math.radians(15), math.radians(15), 9)]
            overlay = img.copy()
            cv2.fillPoly(overlay, [np.array(cone, np.int32)], (120, 200, 255))
            img = cv2.addWeighted(overlay, 0.35, img, 0.65, 0)
            # rover body 0.16 x 0.12 m
            c, s = math.cos(th), math.sin(th)
            body = [(0.08, 0.06), (0.08, -0.06), (-0.08, -0.06), (-0.08, 0.06)]
            pts = np.array([to_px(x + c * bx - s * by, y + s * bx + c * by) for bx, by in body], np.int32)
            cv2.fillPoly(img, [pts], COL[av.state], cv2.LINE_AA)
            cv2.polylines(img, [pts], True, (30, 30, 30), 2, cv2.LINE_AA)
            cv2.line(img, to_px(x, y), to_px(x + 0.12 * c, y + 0.12 * s), (30, 30, 30), 2, cv2.LINE_AA)
            y0 = size + 12
            cv2.rectangle(img, (PAD, y0), (PAD + 170, y0 + 34), COL[av.state], -1)
            cv2.putText(img, av.state.value, (PAD + 12, y0 + 25), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2, cv2.LINE_AA)
            cv2.putText(img, f"t {t:5.1f} s   sonar (median of 5) {fr:4.2f} m", (PAD + 185, y0 + 14),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (40, 40, 40), 1, cv2.LINE_AA)
            cv2.putText(img, f"cmd_vel  v {v:+.2f} m/s   w {w:+.2f} rad/s", (PAD + 185, y0 + 36),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (40, 40, 40), 1, cv2.LINE_AA)
            cv2.putText(img, f"min wall clearance so far {min_clear * 100:4.1f} cm    distance driven {dist:4.1f} m",
                        (PAD, y0 + 70), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (40, 40, 40), 1, cv2.LINE_AA)
            frames.append(img)
    print(f"seed {a.seed}: {a.seconds:.0f} s in a 3 x 3 m room, distance {dist:.1f} m, min wall clearance "
          f"{min_clear * 100:.1f} cm, final state {av.state.value}")
    print("state entries: " + ", ".join(f"{k.value} x{v}" for k, v in counts.items()))
    from PIL import Image
    pil = [Image.fromarray(cv2.cvtColor(cv2.resize(f, (f.shape[1] * 3 // 4, f.shape[0] * 3 // 4), interpolation=cv2.INTER_AREA),
                                        cv2.COLOR_BGR2RGB)) for f in frames]
    pil[0].save(os.path.join(a.out, "room_run.gif"), save_all=True, append_images=pil[1:], duration=70, loop=0)
    print(f"wrote {len(frames)} frames -> {a.out}/room_run.gif")


if __name__ == "__main__":
    main()
