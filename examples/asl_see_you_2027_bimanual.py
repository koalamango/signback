"""ASL Bimanual: 'SEE YOU ALL LATER — NEXT-YEAR 20-27!' (both arms & hands active throughout).

Choreography mapped to 2x SO-ARM 101 + 2x AmazingHand:
1. SEE YOU ALL (2-handed):
   - Both hands form 'V' shapes near upper chest (palms inward) and project forward ('SEE'),
     then both point at center and sweep outward across the audience ('YOU ALL').
2. LATER (2-handed):
   - Left hand holds a flat vertical B-palm (clock face) low-center while Right hand forms
     an 'L' beside/above it and pivots forward at the wrist like a clock hand ('LATER').
3. NEXT-YEAR (2-handed):
   - Both hands form stacked 'S' fists; Right fist orbits forward over Left into '1'.
4. SIDE-BY-SIDE '2 0' -> '2 7' (viewer reads left-to-right across both hands):
   - Beat 1 ('20'): Right hand (viewer's left) shows '2'; Left hand (viewer's right) shows '0'.
   - Beat 2 ('27'): Synchronized presentation lift — Right shows '2'; Left shows '7'
     (Index & Middle up, Ring & Thumb curled together).
5. 2-HAND GOODBYE WAVE -> smooth return to rest once.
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
    """Smoothly interpolate arms from explicit start dicts to target dicts (zero read pause)."""
    steps = max(1, int(duration * hz))
    dt = 1.0 / hz
    for step in range(1, steps + 1):
        t0 = time.monotonic()
        s = min_jerk(step / steps)
        for arm, start, target in arms_start_end:
            cmd = {jid: start[jid] + s * (target[jid] - start[jid]) for jid in target}
            arm.sync_write_positions(cmd)
        time.sleep(max(0.0, dt - (time.monotonic() - t0)))


def set_digit_pose(hand: AmazingHand, digit: str):
    """Set mirrored ASL digit handshape ('2', '0', '7') for Right or Left AmazingHand."""
    if digit == "2":
        hand.victory(speed=7)
    elif digit == "0":
        # Mirrored 'O' ring: (a1, a2) -> (-a2, -a1) on thumb for Left symmetry
        if hand.side == "right":
            hand.set_pose([(55, -55), (55, -55), (55, -55), (55, -10)], speed=6)
        else:
            hand.set_pose([(55, -55), (55, -55), (55, -55), (10, -55)], speed=6)
    elif digit == "7":
        # ASL '7': Index & Middle straight up, Ring & Thumb curled inward to meet
        if hand.side == "right":
            hand.set_pose([(-15, 65), (-65, 15), (65, -65), (75, -20)], speed=7)
        else:
            hand.set_pose([(-65, 15), (-15, 65), (65, -65), (20, -75)], speed=7)


def main():
    parser = argparse.ArgumentParser(description="Bimanual ASL: See You All Later in 2027!")
    parser.add_argument("--point-wrist", type=int, default=500, help="Forward wrist pitch for pointing/LATER (~500 = 44 deg < 65 deg)")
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

        # --- ACT 1: 2-HANDED "SEE YOU ALL" ---
        print("1) SEE YOU ALL: 2-handed 'SEE' projecting forward -> 'YOU ALL' audience sweep...")
        r_hand.victory(speed=7)
        l_hand.victory(speed=7)
        r_see_in = pose("right", lift=680, elbow=490, pan_in=150, wrist_fwd=240, roll_in=2048)
        l_see_in = pose("left", lift=680, elbow=490, pan_in=150, wrist_fwd=240, roll_in=2048)
        interpolate_arms(
            [(r_arm, rest_r_arm, r_see_in), (l_arm, rest_l_arm, l_see_in)],
            duration=1.2,
            hz=hz,
        )
        time.sleep(0.2)

        # Project 'SEE' outward toward audience
        r_see_out = pose("right", lift=620, elbow=360, pan_in=120, wrist_fwd=280, roll_in=2048)
        l_see_out = pose("left", lift=620, elbow=360, pan_in=120, wrist_fwd=280, roll_in=2048)
        interpolate_arms(
            [(r_arm, r_see_in, r_see_out), (l_arm, l_see_in, l_see_out)],
            duration=0.55,
            hz=hz,
        )

        # 'YOU ALL': both hands point at center, then sweep wide across the audience
        r_hand.point(speed=7)
        l_hand.point(speed=7)
        r_you_in = pose("right", lift=580, elbow=350, pan_in=200, wrist_fwd=args.point_wrist, roll_in=1024)
        l_you_in = pose("left", lift=580, elbow=350, pan_in=200, wrist_fwd=args.point_wrist, roll_in=1024)
        interpolate_arms(
            [(r_arm, r_see_out, r_you_in), (l_arm, l_see_out, l_you_in)],
            duration=0.45,
            hz=hz,
        )
        r_you_wide = pose("right", lift=580, elbow=350, pan_in=-220, wrist_fwd=args.point_wrist, roll_in=1024)
        l_you_wide = pose("left", lift=580, elbow=350, pan_in=-220, wrist_fwd=args.point_wrist, roll_in=1024)
        interpolate_arms(
            [(r_arm, r_you_in, r_you_wide), (l_arm, l_you_in, l_you_wide)],
            duration=0.95,
            hz=hz,
        )
        r_cmd, l_cmd = r_you_wide, l_you_wide
        time.sleep(0.2)

        # --- ACT 2: 2-HANDED "LATER" (Left flat palm clock-face + Right 'L' pivot) ---
        print("2) LATER: Left flat palm clock-face + Right 'L' tilting forward...")
        l_hand.set_pose([(-35, 35), (-35, 35), (-35, 35), (25, -25)], speed=7)
        r_hand.set_pose([(-35, 35), (90, -90), (90, -90), (-85, -10)], speed=7)  # Right 'L'

        l_clock = pose("left", lift=300, elbow=280, pan_in=540, wrist_fwd=240, roll_in=1024)
        r_later_up = pose("right", lift=580, elbow=440, pan_in=260, wrist_fwd=180, roll_in=1024)
        interpolate_arms(
            [(r_arm, r_cmd, r_later_up), (l_arm, l_cmd, l_clock)],
            duration=0.85,
            hz=hz,
        )
        # Pivot 'L' wrist forward like a clock hand advancing ('LATER')
        r_later_fwd = pose("right", lift=540, elbow=380, pan_in=260, wrist_fwd=args.point_wrist, roll_in=1024)
        interpolate_arms([(r_arm, r_later_up, r_later_fwd)], duration=0.55, hz=hz)
        r_cmd, l_cmd = r_later_fwd, l_clock
        time.sleep(0.25)

        # --- ACT 3: 2-HANDED "NEXT-YEAR" (Stacked S-fists forward orbit) ---
        print("3) NEXT-YEAR: stacked S-fists orbiting forward...")
        r_hand.close_hand(speed=5)
        l_hand.close_hand(speed=5)
        r_year_start = pose("right", lift=620, elbow=460, pan_in=360, wrist_fwd=320, roll_in=1024)
        l_year_base = pose("left", lift=260, elbow=260, pan_in=580, wrist_fwd=320, roll_in=1024)
        interpolate_arms(
            [(r_arm, r_cmd, r_year_start), (l_arm, l_cmd, l_year_base)],
            duration=0.7,
            hz=hz,
        )

        orbit_steps = int(1.35 * hz)
        pointed_future = False
        for step in range(1, orbit_steps + 1):
            t0 = time.monotonic()
            u = step / orbit_steps
            theta = 2.0 * math.pi * u
            r_lift = int(620 - 125 * math.sin(theta) + 50 * u)
            r_elbow = int(460 - 105 * math.sin(theta * 0.5))
            r_pan = int(360 - 120 * math.sin(theta * 0.5))
            r_wrist = int(320 + 55 * math.sin(theta * 0.5))
            if u >= 0.68 and not pointed_future:
                pointed_future = True
                r_hand.point(speed=7)
            r_cmd = pose("right", lift=r_lift, elbow=r_elbow, pan_in=r_pan, wrist_fwd=r_wrist, roll_in=1024)
            r_arm.sync_write_positions(r_cmd)
            time.sleep(max(0.0, dt - (time.monotonic() - t0)))
        l_cmd = l_year_base
        time.sleep(0.2)

        # --- ACT 4: SIDE-BY-SIDE "2  0" -> "2  7" ACROSS BOTH HANDS ---
        print("4) Displaying '2  0' across both hands (Right='2', Left='0')...")
        set_digit_pose(r_hand, "2")
        set_digit_pose(l_hand, "0")
        r_20 = pose("right", lift=580, elbow=420, pan_in=40, wrist_fwd=230, roll_in=0)
        l_20 = pose("left", lift=580, elbow=420, pan_in=40, wrist_fwd=250, roll_in=620)  # angled 'O'
        interpolate_arms(
            [(r_arm, r_cmd, r_20), (l_arm, l_cmd, l_20)],
            duration=0.85,
            hz=hz,
        )
        time.sleep(1.0)

        print("5) Displaying '2  7' across both hands (Right='2', Left='7')...")
        set_digit_pose(r_hand, "2")
        set_digit_pose(l_hand, "7")
        r_27 = pose("right", lift=650, elbow=440, pan_in=-60, wrist_fwd=230, roll_in=0)
        l_27 = pose("left", lift=650, elbow=440, pan_in=-60, wrist_fwd=230, roll_in=0)
        interpolate_arms(
            [(r_arm, r_20, r_27), (l_arm, l_20, l_27)],
            duration=0.55,
            hz=hz,
        )
        r_cmd, l_cmd = r_27, l_27
        time.sleep(1.1)

        # --- ACT 5: 2-HAND GOODBYE WAVE & SMOOTH RETURN ---
        print("6) 2-handed farewell wave...")
        r_hand.open_hand(speed=7)
        l_hand.open_hand(speed=7)
        wave_steps = int(1.6 * hz)
        for step in range(1, wave_steps + 1):
            t0 = time.monotonic()
            sway = math.sin(2.0 * math.pi * 1.25 * (step / hz))
            pan_sway = int(-60 + 130 * sway)
            r_cmd = pose("right", lift=650, elbow=440, pan_in=pan_sway, wrist_fwd=230, roll_in=0)
            l_cmd = pose("left", lift=650, elbow=440, pan_in=-pan_sway - 120, wrist_fwd=230, roll_in=0)
            r_arm.sync_write_positions(r_cmd)
            l_arm.sync_write_positions(l_cmd)
            time.sleep(max(0.0, dt - (time.monotonic() - t0)))

        print("7) Returning smoothly to resting pose...")
        r_hand.move_raw_rad(rest_r_hand, speed=7)
        l_hand.move_raw_rad(rest_l_hand, speed=7)
        interpolate_arms(
            [(r_arm, r_cmd, rest_r_arm), (l_arm, l_cmd, rest_l_arm)],
            duration=1.5,
            hz=hz,
        )
        time.sleep(0.3)
        print("Done!")
    finally:
        r_arm.close()
        l_arm.close()
        r_hand.set_torque(False)
        l_hand.set_torque(False)


if __name__ == "__main__":
    main()
