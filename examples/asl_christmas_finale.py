"""ASL Bimanual Finale: 'HAPPY CHRISTMAS, SEE YOU NEXT YEAR, WITH LOVE!'

One continuous, smooth choreography (returns to rest once at the end):
1. HAPPY (2-handed staggered chest scoops)
2. CHRISTMAS (Right 'C' wreath arch, Left poised low)
3. SEE YOU ALL (2-handed 'V' forward -> wide 'point()' sweep)
4. NEXT-YEAR (2-handed stacked 'S' fists, forward orbit into '1')
5. LOVE (2-handed hug squeeze) -> Double 'ILY' (🤟) finale with gentle sway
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
    """ASL 'ILY' adapted to 4 fingers: Index, Ring (pinky stand-in), Thumb up; Middle closed."""
    if hand.side == "right":
        hand.set_pose([(-35, 35), (90, -90), (-35, 35), (-80, -10)], speed=7)
    else:
        hand.set_pose([(-35, 35), (90, -90), (-35, 35), (10, 80)], speed=7)


def main():
    parser = argparse.ArgumentParser(description="ASL Finale: Happy Christmas, See You Next Year, With Love!")
    parser.add_argument("--point-wrist", type=int, default=480, help="Forward wrist pitch for YOU ALL (~480 = 42 deg < 65 deg)")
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

        # --- ACT 1: HAPPY (2-handed staggered chest scoops) ---
        print("1) HAPPY...")
        r_hand.open_hand(speed=7)
        l_hand.open_hand(speed=7)
        r_cmd = pose("right", lift=650, elbow=480, pan_in=420, wrist_fwd=340, roll_in=2048)
        l_cmd = pose("left", lift=280, elbow=280, pan_in=900, wrist_fwd=340, roll_in=2048)
        interpolate_arms([(r_arm, rest_r_arm, r_cmd), (l_arm, rest_l_arm, l_cmd)], duration=1.25, hz=hz)

        happy_freq = 0.85
        t_start = time.monotonic()
        while time.monotonic() - t_start < 2.0 / happy_freq:
            t0 = time.monotonic()
            theta = 2.0 * math.pi * happy_freq * (t0 - t_start)
            scoop = 0.5 * (1.0 - math.cos(theta))
            r_cmd = pose("right", lift=int(650 + 140 * scoop), elbow=480, pan_in=int(420 - 100 * math.sin(theta)), wrist_fwd=340, roll_in=2048)
            l_cmd = pose("left", lift=int(280 + 140 * scoop), elbow=280, pan_in=int(900 - 100 * math.sin(theta)), wrist_fwd=340, roll_in=2048)
            r_arm.sync_write_positions(r_cmd)
            l_arm.sync_write_positions(l_cmd)
            time.sleep(max(0.0, dt - (time.monotonic() - t0)))

        # --- ACT 2: CHRISTMAS (Right 'C' wreath arch) ---
        print("2) CHRISTMAS...")
        r_hand.set_pose([(38, -38), (38, -38), (38, -38), (28, -28)], speed=6)
        r_w_start = pose("right", lift=640, elbow=450, pan_in=480, wrist_fwd=320, roll_in=1024)
        l_support = pose("left", lift=260, elbow=260, pan_in=260, wrist_fwd=240, roll_in=1024)
        interpolate_arms([(r_arm, r_cmd, r_w_start), (l_arm, l_cmd, l_support)], duration=0.65, hz=hz)

        arc_steps = int(1.5 * hz)
        for step in range(1, arc_steps + 1):
            t0 = time.monotonic()
            s = min_jerk(step / arc_steps)
            arch = math.sin(math.pi * s)
            r_cmd = pose(
                "right",
                lift=int(640 - 120 * s + 140 * arch),
                elbow=int(450 - 70 * arch),
                pan_in=int(480 + (-240 - 480) * s),
                wrist_fwd=int(320 - 40 * s),
                roll_in=int(1024 + (350 - 1024) * s),
            )
            r_arm.sync_write_positions(r_cmd)
            time.sleep(max(0.0, dt - (time.monotonic() - t0)))
        l_cmd = l_support
        time.sleep(0.2)

        # --- ACT 3: SEE YOU ALL (2-handed) ---
        print("3) SEE YOU ALL...")
        r_hand.victory(speed=7)
        l_hand.victory(speed=7)
        r_see_in = pose("right", lift=680, elbow=490, pan_in=150, wrist_fwd=240, roll_in=2048)
        l_see_in = pose("left", lift=680, elbow=490, pan_in=150, wrist_fwd=240, roll_in=2048)
        interpolate_arms([(r_arm, r_cmd, r_see_in), (l_arm, l_cmd, l_see_in)], duration=0.75, hz=hz)

        r_see_out = pose("right", lift=620, elbow=360, pan_in=120, wrist_fwd=280, roll_in=2048)
        l_see_out = pose("left", lift=620, elbow=360, pan_in=120, wrist_fwd=280, roll_in=2048)
        interpolate_arms([(r_arm, r_see_in, r_see_out), (l_arm, l_see_in, l_see_out)], duration=0.5, hz=hz)

        r_hand.point(speed=7)
        l_hand.point(speed=7)
        r_you_in = pose("right", lift=580, elbow=350, pan_in=200, wrist_fwd=args.point_wrist, roll_in=1024)
        l_you_in = pose("left", lift=580, elbow=350, pan_in=200, wrist_fwd=args.point_wrist, roll_in=1024)
        interpolate_arms([(r_arm, r_see_out, r_you_in), (l_arm, l_see_out, l_you_in)], duration=0.45, hz=hz)

        r_you_wide = pose("right", lift=580, elbow=350, pan_in=-200, wrist_fwd=args.point_wrist, roll_in=1024)
        l_you_wide = pose("left", lift=580, elbow=350, pan_in=-200, wrist_fwd=args.point_wrist, roll_in=1024)
        interpolate_arms([(r_arm, r_you_in, r_you_wide), (l_arm, l_you_in, l_you_wide)], duration=0.85, hz=hz)
        r_cmd, l_cmd = r_you_wide, l_you_wide
        time.sleep(0.2)

        # --- ACT 4: NEXT-YEAR (2-handed stacked S-fists forward orbit) ---
        print("4) NEXT-YEAR...")
        r_hand.close_hand(speed=5)
        l_hand.close_hand(speed=5)
        r_year = pose("right", lift=620, elbow=460, pan_in=360, wrist_fwd=320, roll_in=1024)
        l_year = pose("left", lift=260, elbow=260, pan_in=580, wrist_fwd=320, roll_in=1024)
        interpolate_arms([(r_arm, r_cmd, r_year), (l_arm, l_cmd, l_year)], duration=0.75, hz=hz)

        orbit_steps = int(1.35 * hz)
        pointed = False
        for step in range(1, orbit_steps + 1):
            t0 = time.monotonic()
            u = step / orbit_steps
            theta = 2.0 * math.pi * u
            if u >= 0.68 and not pointed:
                pointed = True
                r_hand.point(speed=7)
            r_cmd = pose(
                "right",
                lift=int(620 - 125 * math.sin(theta) + 50 * u),
                elbow=int(460 - 105 * math.sin(theta * 0.5)),
                pan_in=int(360 - 120 * math.sin(theta * 0.5)),
                wrist_fwd=int(320 + 55 * math.sin(theta * 0.5)),
                roll_in=1024,
            )
            r_arm.sync_write_positions(r_cmd)
            time.sleep(max(0.0, dt - (time.monotonic() - t0)))
        l_cmd = l_year
        time.sleep(0.2)

        # --- ACT 5: WITH LOVE (2-handed hug -> Double ILY finale!) ---
        print("5) WITH LOVE -> Double ILY finale!")
        r_hand.close_hand(speed=5)
        l_hand.close_hand(speed=5)
        r_love = pose("right", lift=560, elbow=460, pan_in=420, wrist_fwd=340, roll_in=2048)
        l_love = pose("left", lift=300, elbow=300, pan_in=780, wrist_fwd=340, roll_in=2048)
        interpolate_arms([(r_arm, r_cmd, r_love), (l_arm, l_cmd, l_love)], duration=0.75, hz=hz)

        r_hug = pose("right", lift=540, elbow=490, pan_in=460, wrist_fwd=360, roll_in=2048)
        l_hug = pose("left", lift=280, elbow=330, pan_in=820, wrist_fwd=360, roll_in=2048)
        interpolate_arms([(r_arm, r_love, r_hug), (l_arm, l_love, l_hug)], duration=0.45, hz=hz)
        time.sleep(0.55)

        set_ily_pose(r_hand)
        set_ily_pose(l_hand)
        r_ily = pose("right", lift=640, elbow=430, pan_in=-120, wrist_fwd=220, roll_in=0)
        l_ily = pose("left", lift=640, elbow=430, pan_in=-120, wrist_fwd=220, roll_in=0)
        interpolate_arms([(r_arm, r_hug, r_ily), (l_arm, l_hug, l_ily)], duration=0.8, hz=hz)

        sway_steps = int(2.2 * hz)
        r_cmd, l_cmd = r_ily, l_ily
        for step in range(1, sway_steps + 1):
            t0 = time.monotonic()
            sway = math.sin(2.0 * math.pi * 0.8 * (step / hz))
            r_cmd = pose("right", lift=640, elbow=430, pan_in=int(-120 + 90 * sway), wrist_fwd=220, roll_in=0)
            l_cmd = pose("left", lift=640, elbow=430, pan_in=int(-120 - 90 * sway), wrist_fwd=220, roll_in=0)
            r_arm.sync_write_positions(r_cmd)
            l_arm.sync_write_positions(l_cmd)
            time.sleep(max(0.0, dt - (time.monotonic() - t0)))

        # --- RETURN TO REST ONCE ---
        print("6) Returning smoothly to resting pose...")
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
