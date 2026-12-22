"""Expressive dance, waving, and jazz-hands demo using 50 Hz minimum-jerk motion."""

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


def move_arms_smooth(arms_and_targets: list[tuple[SO101Arm, dict[int, int]]], duration: float = 1.5, hz: int = 50):
    """Move any number of SO-ARM 101 arms in lockstep using minimum-jerk interpolation."""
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
    parser = argparse.ArgumentParser(description="Dancing arms + waving & jazz hands")
    parser.add_argument("--side", choices=["both", "right", "left"], default="both")
    parser.add_argument("--r-lift-dir", type=int, choices=[1, -1], default=1)
    parser.add_argument("--l-lift-dir", type=int, choices=[1, -1], default=1)
    parser.add_argument("--wrist-dir", type=int, choices=[1, -1], default=1, help="Flip to -1 if wrist leans back")
    parser.add_argument("--lift-ticks", type=int, default=650, help="Arm rise height in ticks (default: 650)")
    args = parser.parse_args()

    cfg = load_config()
    devices = []

    if args.side in ("both", "right"):
        r_arm, r_hand = load_side("right", cfg)
        devices.append(("right", r_arm, r_hand, args.r_lift_dir))

    if args.side in ("both", "left"):
        l_arm, l_hand = load_side("left", cfg)
        devices.append(("left", l_arm, l_hand, args.l_lift_dir))

    rest_arms = {}
    rest_hands = {}

    try:
        for name, arm, hand, _ in devices:
            rest_arms[name] = arm.read_positions()
            rest_hands[name] = hand.read_positions_rad()
            arm.set_torque(True)
            hand.set_torque(True)

        # 1. Smooth rise + wrist forward + open hands
        print("1) Smoothly rising arms & opening hands...")
        lift = args.lift_ticks
        wrist_fwd = 220 * args.wrist_dir
        up_targets = []
        for name, arm, hand, ldir in devices:
            t = dict(rest_arms[name])
            t[2] += lift * ldir   # shoulder_lift
            t[3] -= lift * ldir   # elbow_flex
            t[4] += wrist_fwd     # wrist_flex forward so hand stays upright
            up_targets.append((arm, t))
            hand.open_hand(speed=7)
        move_arms_smooth(up_targets, duration=1.8)

        # 2. Jazz Hands! Sway arms + twist wrists + flutter splayed fingers
        print("2) Jazz hands!")
        hz = 50
        dt = 1.0 / hz
        jazz_duration = 4.5
        t_start = time.monotonic()
        last_flap = -1.0
        flap_state = False

        while time.monotonic() - t_start < jazz_duration:
            t0 = time.monotonic()
            elapsed = t0 - t_start
            sway = math.sin(2.0 * math.pi * 0.7 * elapsed)
            wrist_twist = math.sin(2.0 * math.pi * 1.4 * elapsed)

            for name, arm, hand, ldir in devices:
                base = dict(rest_arms[name])
                sign = 1 if name == "right" else -1
                base[1] += int(380 * sway * sign)          # bigger shoulder_pan left/right sway
                base[2] += int((lift + 80 * math.sin(elapsed * 3.0)) * ldir)
                base[3] -= int(lift * ldir)
                base[4] += wrist_fwd                       # keep wrist forward
                base[5] += int(260 * wrist_twist * sign)   # wrist_roll jazz twist
                arm.sync_write_positions(base)

            if elapsed - last_flap >= 0.35:
                last_flap = elapsed
                flap_state = not flap_state
                for _, _, hand, _ in devices:
                    if flap_state:
                        hand.spread_hand(speed=7)
                    else:
                        hand.open_hand(speed=7)

            time.sleep(max(0.0, dt - (time.monotonic() - t0)))

        # 3. Waving Hands! Gentle wrist_flex wave + finger ripple
        print("3) Waving goodbye + finger ripple...")
        wave_duration = 3.5
        t_start = time.monotonic()
        while time.monotonic() - t_start < wave_duration:
            t0 = time.monotonic()
            elapsed = t0 - t_start
            wave = math.sin(2.0 * math.pi * 1.1 * elapsed)

            for name, arm, hand, ldir in devices:
                base = dict(rest_arms[name])
                base[2] += lift * ldir
                base[3] -= lift * ldir
                base[4] += wrist_fwd + int(220 * wave)  # wave around forward wrist pose
                arm.sync_write_positions(base)

                # Smooth finger ripple across Index -> Middle -> Ring
                for f_idx in range(3):
                    phase = elapsed * 4.5 - f_idx * 0.8
                    curl = 25.0 + 40.0 * (0.5 + 0.5 * math.sin(phase))
                    hand.move_finger(f_idx, curl - 35.0, -(curl - 35.0), speed=7)

            time.sleep(max(0.0, dt - (time.monotonic() - t0)))

        # 4. Smoothly return everything to exact starting pose
        print("4) Returning smoothly to resting positions...")
        for name, _, hand, _ in devices:
            hand.move_raw_rad(rest_hands[name], speed=7)
        move_arms_smooth([(arm, rest_arms[name]) for name, arm, _, _ in devices], duration=1.8)
        time.sleep(0.3)
        print("Done!")
    finally:
        for _, arm, hand, _ in devices:
            arm.close()
            hand.set_torque(False)


if __name__ == "__main__":
    main()
