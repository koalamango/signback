"""ASL Sign: 'YES' — closed 'S' fist at chest height, nodding the wrist up and down."""

import argparse
import math
import sys
import time
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from controllers import SO101Arm, load_config, load_side, min_jerk

CONFIG_PATH = ROOT / "config" / "robot.toml"


def move_arms_smooth(arms_and_targets: list[tuple[SO101Arm, dict[int, int]]], duration: float = 1.2, hz: int = 50):
    starts = [arm.read_positions() for arm, _ in arms_and_targets]
    for arm, _ in arms_and_targets:
        arm.configure_streaming()

    steps = max(1, int(duration * hz))
    dt = 1.0 / hz
    for step in range(1, steps + 1):
        t0 = time.monotonic()
        s = min_jerk(step / steps)
        for (arm, target), start in zip(arms_and_targets, starts):
            cmd = {jid: start[jid] + s * (target[jid] - start[jid]) for jid in target}
            arm.sync_write_positions(cmd)
        time.sleep(max(0.0, dt - (time.monotonic() - t0)))


def main():
    parser = argparse.ArgumentParser(description="ASL Sign: YES")
    parser.add_argument("--side", choices=["right", "left", "both"], default="right")
    parser.add_argument("--nods", type=int, default=3, help="Number of wrist nods (default: 3)")
    parser.add_argument("--r-lift-dir", type=int, choices=[1, -1], default=1)
    parser.add_argument("--l-lift-dir", type=int, choices=[1, -1], default=1)
    parser.add_argument("--wrist-dir", type=int, choices=[1, -1], default=1)
    args = parser.parse_args()

    cfg = load_config()
    devices = []

    if args.side in ("right", "both"):
        r_arm, r_hand = load_side("right", cfg)
        devices.append(("right", r_arm, r_hand, args.r_lift_dir))

    if args.side in ("left", "both"):
        l_arm, l_hand = load_side("left", cfg)
        devices.append(("left", l_arm, l_hand, args.l_lift_dir))

    rest_arms, rest_hands = {}, {}
    lift = 520
    wrist_base = 180 * args.wrist_dir

    try:
        for name, arm, hand, _ in devices:
            rest_arms[name] = arm.read_positions()
            rest_hands[name] = hand.read_positions_rad()
            arm.set_torque(True)
            hand.set_torque(True)

        # 1. Lift to signing height & form closed 'S' fist
        print("1) Forming 'YES' fist at signing height...")
        targets = []
        for name, arm, hand, ldir in devices:
            t = dict(rest_arms[name])
            t[2] += lift * ldir
            t[3] -= lift * ldir
            t[4] += wrist_base
            targets.append((arm, t))
            hand.close_hand(speed=5)
        move_arms_smooth(targets, duration=1.4)

        # 2. Smoothly nod wrist up and down (ASL 'YES')
        print(f"2) Signing 'YES' ({args.nods} nods)...")
        hz = 50
        dt = 1.0 / hz
        nod_freq = 1.3  # Hz
        duration = args.nods / nod_freq
        t_start = time.monotonic()

        while time.monotonic() - t_start < duration:
            t0 = time.monotonic()
            elapsed = t0 - t_start
            # Smooth nod downward and back up: 0 -> 1 -> 0 per nod
            nod = 0.5 * (1.0 - math.cos(2.0 * math.pi * nod_freq * elapsed))
            for name, arm, _, ldir in devices:
                t = dict(rest_arms[name])
                t[2] += lift * ldir
                t[3] -= lift * ldir
                t[4] += wrist_base + int(260 * nod * args.wrist_dir)
                arm.sync_write_positions(t)
            time.sleep(max(0.0, dt - (time.monotonic() - t0)))

        # 3. Return smoothly to resting pose
        print("3) Returning smoothly to resting pose...")
        for name, _, hand, _ in devices:
            hand.move_raw_rad(rest_hands[name], speed=7)
        move_arms_smooth([(arm, rest_arms[name]) for name, arm, _, _ in devices], duration=1.4)
        time.sleep(0.3)
        print("Done!")
    finally:
        for _, arm, hand, _ in devices:
            arm.close()
            hand.set_torque(False)


if __name__ == "__main__":
    main()
