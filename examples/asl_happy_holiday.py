"""ASL: 'HAPPY HOLIDAYS' (v2 — natural continuous flow).

Choreography mapped to 2x SO-ARM 101 + 2x AmazingHand:
1. HAPPY (center chest, dominant Right hand):
   - Flat B-hand (palm facing inward toward chest) at center of chest.
   - Two quick, light circular upward strokes toward the collarbone (1.5 cycles so it
     finishes at the top of the 2nd upward brush, while Left arm rises to join).
2. TRANSITION -> HOLIDAYS (outward to shoulders/collarbones):
   - Directly from the crest of the 2nd brush (no pause), both hands bloom wide open
     into splayed 'jazz hands' while wrists roll so palms face each other and arms
     sweep up & outward below the collarbones.
3. COLLARBONE THUMB TAPS:
   - Both splayed hands gently bounce/tap thumbs inward toward the upper chest twice,
     then smoothly return to rest once.
"""

import argparse
import math
import sys
import time
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from controllers import SO101Arm, load_robot, min_jerk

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


def main():
    parser = argparse.ArgumentParser(description="ASL: Happy Holidays (v2 natural continuous flow)")
    parser.add_argument("--happy-pan", type=int, default=540, help="Right arm center-chest inward pan (default: 540)")
    parser.add_argument("--collar-pan", type=int, default=140, help="Upper-chest / collarbone pan for both arms (default: 140)")
    parser.add_argument("--happy-roll", type=int, default=2048, help="Right wrist roll for palm-inward HAPPY (~2048 = 180 deg)")
    parser.add_argument("--holiday-roll", type=int, default=1024, help="Wrist roll for palms-facing-each-other HOLIDAYS (~1024 = 90 deg)")
    parser.add_argument("--holiday-wrist", type=int, default=480, help="Forward wrist pitch for flat HOLIDAY palms (~480 = 42 deg, safe <65 deg)")
    parser.add_argument("--holiday-roll-dir", type=int, choices=[1, -1], default=1, help="Flip to -1 if palms face outward instead of each other")
    parser.add_argument("--taps", type=int, default=2, help="Number of collarbone thumb taps (default: 2)")
    parser.add_argument("--r-lift-dir", type=int, choices=[1, -1], default=1)
    parser.add_argument("--l-lift-dir", type=int, choices=[1, -1], default=1)
    parser.add_argument("--pan-dir", type=int, choices=[1, -1], default=1)
    parser.add_argument("--roll-dir", type=int, choices=[1, -1], default=1)
    parser.add_argument("--wrist-dir", type=int, choices=[1, -1], default=1)
    args = parser.parse_args()

    r_arm, r_hand, l_arm, l_hand = load_robot()

    rest_r_arm, rest_l_arm = {}, {}
    rest_r_hand, rest_l_hand = {}, {}

    def pose(side: str, lift: int, elbow: int, pan_in: int, wrist_fwd: int, roll_in: int, roll_extra_sign: int = 1):
        base = dict(rest_r_arm if side == "right" else rest_l_arm)
        ldir = args.r_lift_dir if side == "right" else args.l_lift_dir
        in_sign = -1 if side == "right" else 1
        base[1] += pan_in * in_sign * args.pan_dir
        base[2] += lift * ldir
        base[3] -= elbow * ldir
        base[4] += wrist_fwd * args.wrist_dir
        base[5] += roll_in * in_sign * args.roll_dir * roll_extra_sign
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

        # --- STEP 1: "HAPPY" at center of chest (dominant Right flat hand) ---
        print("1) HAPPY: dominant flat hand at center chest, 2 light circular upward brushes...")
        # Flat B-hand on Right (fingers straight together, thumb alongside); Left relaxed & poised low
        r_hand.set_pose([(-35, 35), (-35, 35), (-35, 35), (25, -25)], speed=7)
        l_hand.set_pose([(-10, 10), (-10, 10), (-10, 10), (20, -20)], speed=6)

        r_happy_start = pose("right", lift=460, elbow=420, pan_in=args.happy_pan, wrist_fwd=340, roll_in=args.happy_roll)
        l_poise_start = pose("left", lift=180, elbow=180, pan_in=120, wrist_fwd=200, roll_in=512, roll_extra_sign=args.holiday_roll_dir)
        interpolate_arms(
            [(r_arm, rest_r_arm, r_happy_start), (l_arm, rest_l_arm, l_poise_start)],
            duration=1.2,
            hz=hz,
        )

        # 1.5 cycles (u: 0 -> 1.5) so stroke 1 circles back & stroke 2 finishes AT THE TOP near collarbone
        brush_duration = 1.65
        steps = int(brush_duration * hz)
        r_cmd = r_happy_start
        l_cmd = l_poise_start

        for step in range(1, steps + 1):
            t0 = time.monotonic()
            u = 1.5 * (step / steps)  # 0.0 -> 1.5 cycles
            theta = 2.0 * math.pi * u

            # Upward circular stroke: 0 -> 1 -> 0 -> 1 (ends at crest = 1.0)
            up = 0.5 * (1.0 - math.cos(theta))
            circle = math.sin(theta)  # + on upstroke (close to chest), - on return (light outward arc)

            r_lift = int(460 + 200 * up)
            r_elbow = int(420 + 50 * up)
            r_pan = int(args.happy_pan + 55 * circle)
            r_wrist = int(340 + 40 * circle)
            r_cmd = pose("right", lift=r_lift, elbow=r_elbow, pan_in=r_pan, wrist_fwd=r_wrist, roll_in=args.happy_roll)

            # During the 2nd upward brush (u in 1.0..1.5), Left arm smoothly rises to join the transition
            if u > 1.0:
                s_l = min_jerk((u - 1.0) / 0.5)
                l_lift = int(180 + (480 - 180) * s_l)
                l_elbow = int(180 + (360 - 180) * s_l)
                l_wrist = int(200 + (args.holiday_wrist - 200) * s_l)
                l_roll = int(512 + (args.holiday_roll - 512) * s_l)
                l_cmd = pose("left", lift=l_lift, elbow=l_elbow, pan_in=140, wrist_fwd=l_wrist, roll_in=l_roll, roll_extra_sign=args.holiday_roll_dir)

            r_arm.sync_write_positions(r_cmd)
            l_arm.sync_write_positions(l_cmd)
            time.sleep(max(0.0, dt - (time.monotonic() - t0)))

        # --- STEP 2: CONTINUOUS TRANSITION OUTWARD TO COLLARBONES ("HOLIDAYS") ---
        print("2) Transition -> HOLIDAYS: flat splayed 5-hands, palms facing each other...")
        # Flat 5-hand: keeps full -70 deg flat extension on every finger with gentle splay (no cupping/clawing)
        r_hand.set_pose([(-20, 50), (-35, 35), (-50, 20), (-55, 15)], speed=7)
        l_hand.set_pose([(-50, 20), (-35, 35), (-20, 50), (-15, 55)], speed=7)

        r_collar = pose("right", lift=660, elbow=450, pan_in=args.collar_pan, wrist_fwd=args.holiday_wrist, roll_in=args.holiday_roll, roll_extra_sign=args.holiday_roll_dir)
        l_collar = pose("left", lift=660, elbow=450, pan_in=args.collar_pan, wrist_fwd=args.holiday_wrist, roll_in=args.holiday_roll, roll_extra_sign=args.holiday_roll_dir)
        interpolate_arms(
            [(r_arm, r_cmd, r_collar), (l_arm, l_cmd, l_collar)],
            duration=0.85,
            hz=hz,
        )

        # --- STEP 3: TAP THUMBS NEAR COLLARBONES TWICE ---
        print(f"3) Tapping thumbs gently below collarbones ({args.taps}x)...")
        tap_freq = 1.5  # light, crisp double-tap
        tap_duration = args.taps / tap_freq
        tap_steps = max(1, int(tap_duration * hz))

        for step in range(1, tap_steps + 1):
            t0 = time.monotonic()
            theta = 2.0 * math.pi * args.taps * (step / tap_steps)
            tap = 0.5 * (1.0 - math.cos(theta))  # 0 -> 1 -> 0 per tap

            # Pull thumbs gently inward/backward toward upper chest
            lift = int(660 - 50 * tap)
            elbow = int(450 + 85 * tap)
            pan = int(args.collar_pan + 60 * tap)
            wrist = int(args.holiday_wrist - 45 * tap)

            r_cmd = pose("right", lift=lift, elbow=elbow, pan_in=pan, wrist_fwd=wrist, roll_in=args.holiday_roll, roll_extra_sign=args.holiday_roll_dir)
            l_cmd = pose("left", lift=lift, elbow=elbow, pan_in=pan, wrist_fwd=wrist, roll_in=args.holiday_roll, roll_extra_sign=args.holiday_roll_dir)
            r_arm.sync_write_positions(r_cmd)
            l_arm.sync_write_positions(l_cmd)
            time.sleep(max(0.0, dt - (time.monotonic() - t0)))

        time.sleep(0.35)

        # --- STEP 4: RETURN TO REST ONCE ---
        print("4) Returning smoothly to resting pose...")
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
