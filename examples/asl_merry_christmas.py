"""ASL: 'MERRY CHRISTMAS' (v2 — natural continuous flow).

Choreography mapped to 2x SO-ARM 101 + 2x AmazingHand:
1. MERRY / HAPPY (center chest, dominant Right hand):
   - Flat B-hand (palm facing inward toward chest) at center of chest.
   - Two light circular upward brushes toward the collarbone (1.5 cycles, finishing
     at the top of the 2nd upward stroke).
2. CONTINUOUS TRANSITION -> 'C' HANDSHAPE:
   - Right at the crest of the 2nd brush (no pause), Right hand curls into an ASL
     'C' handshape while the wrist rotates ~90 deg sideways so the 'C' profile is
     clearly visible from the front.
3. CHRISTMAS WREATH ARC:
   - Dominant 'C' hand traces a smooth 3D wreath arch across from upper-inner chest,
     up over the top of the wreath, and down-outward to the right, gently opening
     palm orientation toward forward/upward at the finish, then returns to rest once.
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
    parser = argparse.ArgumentParser(description="ASL: Merry Christmas (v2 natural continuous flow)")
    parser.add_argument("--happy-pan", type=int, default=540, help="Right arm center-chest inward pan (default: 540)")
    parser.add_argument("--arc-end-pan", type=int, default=-240, help="Right arm outward end pan for wreath arc (default: -240)")
    parser.add_argument("--happy-roll", type=int, default=2048, help="Right wrist roll for palm-inward HAPPY (~2048 = 180 deg)")
    parser.add_argument("--c-roll", type=int, default=1024, help="Right wrist roll for sideways 'C' profile (~1024 = 90 deg)")
    parser.add_argument("--c-roll-dir", type=int, choices=[1, -1], default=1, help="Flip to -1 if 'C' faces away from viewer")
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

        # --- STEP 1: "MERRY / HAPPY" at center chest (dominant Right flat B-hand) ---
        print("1) MERRY (HAPPY): dominant flat hand at center chest, 2 circular upward brushes...")
        r_hand.set_pose([(-35, 35), (-35, 35), (-35, 35), (25, -25)], speed=7)
        l_hand.set_pose([(-10, 10), (-10, 10), (-10, 10), (20, -20)], speed=6)

        r_happy_start = pose("right", lift=460, elbow=420, pan_in=args.happy_pan, wrist_fwd=340, roll_in=args.happy_roll)
        l_poise = pose("left", lift=160, elbow=160, pan_in=100, wrist_fwd=180, roll_in=0)
        interpolate_arms(
            [(r_arm, rest_r_arm, r_happy_start), (l_arm, rest_l_arm, l_poise)],
            duration=1.2,
            hz=hz,
        )

        # 1.5 cycles (u: 0 -> 1.5) so stroke 2 finishes at the top near the collarbone
        brush_duration = 1.65
        steps = int(brush_duration * hz)
        r_cmd = r_happy_start
        l_cmd = l_poise

        for step in range(1, steps + 1):
            t0 = time.monotonic()
            u = 1.5 * (step / steps)
            theta = 2.0 * math.pi * u

            up = 0.5 * (1.0 - math.cos(theta))
            circle = math.sin(theta)

            r_lift = int(460 + 200 * up)
            r_elbow = int(420 + 50 * up)
            r_pan = int(args.happy_pan + 55 * circle)
            r_wrist = int(340 + 40 * circle)
            r_cmd = pose("right", lift=r_lift, elbow=r_elbow, pan_in=r_pan, wrist_fwd=r_wrist, roll_in=args.happy_roll)

            r_arm.sync_write_positions(r_cmd)
            time.sleep(max(0.0, dt - (time.monotonic() - t0)))

        # --- STEP 2: CONTINUOUS TRANSITION INTO 'C' HANDSHAPE AT WREATH START ---
        print("2) Forming 'C' handshape at top-left of wreath...")
        # ASL 'C': 3 fingers curved together halfway, thumb curved forward opposing them
        r_hand.set_pose([(38, -38), (38, -38), (38, -38), (28, -28)], speed=6)

        r_wreath_start = pose(
            "right",
            lift=640,
            elbow=450,
            pan_in=480,
            wrist_fwd=320,
            roll_in=args.c_roll,
            roll_extra_sign=args.c_roll_dir,
        )
        # Non-dominant Left forearm gently supports low under signing space (classic ASL poise)
        l_support = pose("left", lift=260, elbow=260, pan_in=260, wrist_fwd=240, roll_in=1024)
        interpolate_arms(
            [(r_arm, r_cmd, r_wreath_start), (l_arm, l_cmd, l_support)],
            duration=0.55,
            hz=hz,
        )

        # --- STEP 3: CHRISTMAS WREATH ARC ---
        print("3) CHRISTMAS: tracing smooth 'C' wreath arch...")
        arc_duration = 1.55
        arc_steps = max(1, int(arc_duration * hz))
        r_cmd = r_wreath_start
        l_cmd = l_support

        for step in range(1, arc_steps + 1):
            t0 = time.monotonic()
            s = min_jerk(step / arc_steps)

            # Sweep from inner upper-chest (+480) up over top of wreath (+130 lift arch) and out to right (-240)
            arch = math.sin(math.pi * s)
            pan = int(480 + (args.arc_end_pan - 480) * s)
            lift = int(640 - 120 * s + 140 * arch)
            elbow = int(450 - 70 * arch)
            wrist = int(320 - 40 * s)
            # Gently open wrist roll from sideways 'C' (1024) toward forward/upward finish (350)
            roll = int(args.c_roll + (350 - args.c_roll) * s)

            r_cmd = pose("right", lift=lift, elbow=elbow, pan_in=pan, wrist_fwd=wrist, roll_in=roll, roll_extra_sign=args.c_roll_dir)
            r_arm.sync_write_positions(r_cmd)
            time.sleep(max(0.0, dt - (time.monotonic() - t0)))

        time.sleep(0.45)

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
