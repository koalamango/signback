"""Rock-Paper-Scissors bounce + Finger Counting (1-2-3-4) demo."""

import argparse
import sys
import time
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from controllers import SO101Arm, load_config, load_side, min_jerk

CONFIG_PATH = ROOT / "config" / "robot.toml"


def move_arms_smooth(arms_and_targets: list[tuple[SO101Arm, dict[int, int]]], duration: float = 0.6, hz: int = 50):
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
    parser = argparse.ArgumentParser(description="Rock-Paper-Scissors + Finger Counting")
    parser.add_argument("--side", choices=["both", "right", "left"], default="both")
    parser.add_argument("--r-lift-dir", type=int, choices=[1, -1], default=1)
    parser.add_argument("--l-lift-dir", type=int, choices=[1, -1], default=1)
    parser.add_argument("--wrist-dir", type=int, choices=[1, -1], default=1)
    args = parser.parse_args()

    cfg = load_config()
    devices = []

    if args.side in ("both", "right"):
        r_arm, r_hand = load_side("right", cfg)
        devices.append(("right", r_arm, r_hand, args.r_lift_dir))

    if args.side in ("both", "left"):
        l_arm, l_hand = load_side("left", cfg)
        devices.append(("left", l_arm, l_hand, args.l_lift_dir))

    rest_arms, rest_hands = {}, {}
    wrist_fwd = 200 * args.wrist_dir

    def pose(lift_offset=500, pan_offset=0, wrist_roll=0):
        res = []
        for name, arm, _, ldir in devices:
            t = dict(rest_arms[name])
            sign = 1 if name == "right" else -1
            t[1] += pan_offset * sign
            t[2] += lift_offset * ldir
            t[3] -= lift_offset * ldir
            t[4] += wrist_fwd
            t[5] += wrist_roll * sign
            res.append((arm, t))
        return res

    try:
        for name, arm, hand, _ in devices:
            rest_arms[name] = arm.read_positions()
            rest_hands[name] = hand.read_positions_rad()
            arm.set_torque(True)
            hand.set_torque(True)

        # 1. Ready fist at mid-height
        print("1) Ready...")
        for _, _, hand, _ in devices:
            hand.close_hand(speed=5)
        move_arms_smooth(pose(500), duration=1.4)

        # 2. Rock-Paper-Scissors: 3 bounces + Scissors!
        print("2) Rock... Paper... Scissors!")
        for beat in range(3):
            move_arms_smooth(pose(620), duration=0.35)
            if beat == 2:
                for _, _, hand, _ in devices:
                    hand.victory(speed=7)  # Scissors on the 3rd downbeat!
            move_arms_smooth(pose(440), duration=0.35)
        time.sleep(1.0)

        # 3. Paper -> Rock -> OK
        print("3) Paper -> Rock -> OK!")
        for _, _, hand, _ in devices:
            hand.spread_hand(speed=7)
        time.sleep(1.0)

        for _, _, hand, _ in devices:
            hand.close_hand(speed=4)
        time.sleep(1.2)

        for _, _, hand, _ in devices:
            hand.perfect(speed=7)
        move_arms_smooth(pose(540, wrist_roll=220), duration=0.8)
        time.sleep(1.0)

        # 4. Count 1 - 2 - 3 - 4 with subtle arm step
        print("4) Counting 1, 2, 3, 4...")
        for n in (1, 2, 3, 4):
            for _, _, hand, _ in devices:
                hand.count(n, speed=7)
            move_arms_smooth(pose(480 + n * 40, pan_offset=(n - 2) * 80), duration=0.55)
            time.sleep(0.5)

        # 5. Smooth return
        print("5) Returning smoothly to resting pose...")
        for name, _, hand, _ in devices:
            hand.move_raw_rad(rest_hands[name], speed=7)
        move_arms_smooth([(arm, rest_arms[name]) for name, arm, _, _ in devices], duration=1.6)
        time.sleep(0.3)
        print("Done!")
    finally:
        for _, arm, hand, _ in devices:
            arm.close()
            hand.set_torque(False)


if __name__ == "__main__":
    main()
