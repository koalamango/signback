"""ASL Bimanual: 'I' -> 'LOVE' (2-handed hug) -> 'YOU' -> Double 'ILY' finale!

4-finger AmazingHand adaptation for ILY:
- Index + Ring (pinky stand-in) + Thumb extended; Middle finger closed.
"""

import argparse
import math
import sys
import time
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from controllers import SO101Arm, AmazingHand, load_robot, min_jerk

CONFIG_PATH = ROOT / "config" / "robot.toml"


def interpolate_arms(
    arms_start_end: list[tuple[SO101Arm, dict[int, int], dict[int, int]]],
    duration: float,
    hz: int = 50,
):
    steps = max(1, int(duration * hz))
    dt = 1.0 / hz
    for step in range(1, steps + 1):
        t0 = time.monotonic()
        s = min_jerk(step / steps)
        for arm, start, target in arms_start_end:
            cmd = {jid: start[jid] + s * (target[jid] - start[jid]) for jid in target}
            arm.sync_write_positions(cmd)
        time.sleep(max(0.0, dt - (time.monotonic() - t0)))


def set_ily_pose(hand: AmazingHand):
    """ASL 'ILY' adapted to 4 fingers: Index, Ring (pinky), Thumb up; Middle closed."""
    if hand.side == "right":
        hand.set_pose([(-35, 35), (90, -90), (-35, 35), (-80, -10)], speed=7)
    else:
        hand.set_pose([(-35, 35), (90, -90), (-35, 35), (-10, -80)], speed=7)


def main():
    parser = argparse.ArgumentParser(description="Bimanual ASL: I LOVE YOU + Double ILY")
    parser.add_argument("--you-wrist", type=int, default=480, help="Forward wrist pitch for YOU (~480 = 42 deg < 65 deg)")
    parser.add_argument("--r-lift-dir", type=int, choices=[1, -1], default=1)
    parser.add_argument("--l-lift-dir", type=int, choices=[1, -1], default=1)
    parser.add_argument("--pan-dir", type=int, choices=[1, -1], default=1)
    parser.add_argument("--roll-dir", type=int, choices=[1, -1], default=1)
    parser.add_argument("--wrist-dir", type=int, choices=[1, -1], default=1)
    args = parser.parse_args()

    r_arm, r_hand, l_arm, l_hand = load_robot()

    rest_r_arm, rest_l_arm = {}, {}
    rest_r_hand, rest_l_hand = {}, {}

    def pose(side: str, lift: int, elbow: int, pan_in: int, wrist_fwd: int, roll_in: int):
        base = dict(rest_r_arm if side == "right" else rest_l_arm)
        ldir = args.r_lift_dir if side == "right" else args.l_lift_dir
        in_sign = -1 if side == "right" else 1
        base[1] += pan_in * in_sign * args.pan_dir
        base[2] += lift * ldir
        base[3] -= elbow * ldir
        base[4] += wrist_fwd * args.wrist_dir
        base[5] += roll_in * in_sign * args.roll_dir
        return base

    try:
        rest_r_arm = r_arm.read_positions()
        rest_l_arm = l_arm.read_positions()
        rest_r_hand = r_hand.read_positions_rad()
        rest_l_hand = l_hand.read_positions_rad()
        r_arm.set_torque(True)
        l_arm.set_torque(True)
        r_hand.set_torque(True)
        l_hand.set_torque(True)
        r_arm.configure_streaming()
        l_arm.configure_streaming()

        hz = 50
        dt = 1.0 / hz

        # --- ACT 1: "I" (Right hand points inward to chest) ---
        print("1) Signing 'I'...")
        r_hand.point(speed=7)
        l_hand.set_pose([(-10, 10)] * 4, speed=6)
        r_i = pose("right", lift=520, elbow=420, pan_in=480, wrist_fwd=320, roll_in=2048)
        l_poise = pose("left", lift=180, elbow=180, pan_in=120, wrist_fwd=180, roll_in=0)
        interpolate_arms([(r_arm, rest_r_arm, r_i), (l_arm, rest_l_arm, l_poise)], duration=1.1, hz=hz)
        time.sleep(0.6)

        # --- ACT 2: "LOVE" (2-handed hug with closed S-fists, staggered heights so they don't bump) ---
        print("2) Signing 'LOVE' (2-handed hug)...")
        r_hand.close_hand(speed=5)
        l_hand.close_hand(speed=5)
        r_love = pose("right", lift=560, elbow=460, pan_in=420, wrist_fwd=340, roll_in=2048)
        l_love = pose("left", lift=300, elbow=300, pan_in=780, wrist_fwd=340, roll_in=2048)
        interpolate_arms([(r_arm, r_i, r_love), (l_arm, l_poise, l_love)], duration=0.85, hz=hz)

        # Gentle hug squeeze pulse
        r_hug = pose("right", lift=540, elbow=490, pan_in=460, wrist_fwd=360, roll_in=2048)
        l_hug = pose("left", lift=280, elbow=330, pan_in=820, wrist_fwd=360, roll_in=2048)
        interpolate_arms([(r_arm, r_love, r_hug), (l_arm, l_love, l_hug)], duration=0.45, hz=hz)
        time.sleep(0.65)

        # --- ACT 3: "YOU" (point forward) ---
        print("3) Signing 'YOU'...")
        r_hand.point(speed=7)
        l_hand.point(speed=7)
        r_you = pose("right", lift=540, elbow=340, pan_in=60, wrist_fwd=args.you_wrist, roll_in=1024)
        l_you = pose("left", lift=540, elbow=340, pan_in=60, wrist_fwd=args.you_wrist, roll_in=1024)
        interpolate_arms([(r_arm, r_hug, r_you), (l_arm, l_hug, l_you)], duration=0.75, hz=hz)
        time.sleep(0.75)

        # --- ACT 4: DOUBLE 'ILY' FINALE (both hands raised with gentle sway) ---
        print("4) Double 'ILY' finale!")
        set_ily_pose(r_hand)
        set_ily_pose(l_hand)
        r_ily = pose("right", lift=640, elbow=430, pan_in=-120, wrist_fwd=220, roll_in=0)
        l_ily = pose("left", lift=640, elbow=430, pan_in=-120, wrist_fwd=220, roll_in=0)
        interpolate_arms([(r_arm, r_you, r_ily), (l_arm, l_you, l_ily)], duration=0.8, hz=hz)

        sway_steps = int(2.0 * hz)
        r_cmd, l_cmd = r_ily, l_ily
        for step in range(1, sway_steps + 1):
            t0 = time.monotonic()
            sway = math.sin(2.0 * math.pi * 0.8 * (step / hz))
            r_cmd = pose("right", lift=640, elbow=430, pan_in=int(-120 + 90 * sway), wrist_fwd=220, roll_in=0)
            l_cmd = pose("left", lift=640, elbow=430, pan_in=int(-120 - 90 * sway), wrist_fwd=220, roll_in=0)
            r_arm.sync_write_positions(r_cmd)
            l_arm.sync_write_positions(l_cmd)
            time.sleep(max(0.0, dt - (time.monotonic() - t0)))

        # --- STEP 5: RETURN TO REST ONCE ---
        print("5) Returning smoothly to resting pose...")
        r_hand.move_raw_rad(rest_r_hand, speed=7)
        l_hand.move_raw_rad(rest_l_hand, speed=7)
        interpolate_arms([(r_arm, r_cmd, rest_r_arm), (l_arm, l_cmd, rest_l_arm)], duration=1.5, hz=hz)
        time.sleep(0.3)
        print("Done!")
    finally:
        r_arm.close()
        l_arm.close()
        r_hand.set_torque(False)
        l_hand.set_torque(False)


if __name__ == "__main__":
    main()
