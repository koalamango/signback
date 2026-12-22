"""ASL Bimanual: 'HAPPY BIRTHDAY TO YOU!' (+ ASL Deaf Applause finale).

Full 2-handed choreography mapped to 2x SO-ARM 101 + 2x AmazingHand:
1. HAPPY (2-handed):
   - Flat open hands (palms inward toward chest) at staggered heights so hands never bump.
   - Two smooth upward scooping circles.
2. BIRTH (2-handed):
   - Left hand holds flat/horizontal at mid-torso while Right hand sweeps smoothly
     down, forward, and upward past it.
3. DAY (2-handed):
   - Left forearm holds horizontal as the 'horizon' across the chest; Right hand forms
     '1' (index up) and arcs smoothly across above it like the sun crossing the sky.
4. TO YOU (2-handed):
   - Both hands point inward briefly ('TO'), then pitch forward cleanly toward the
     birthday person ('YOU', safely within the 65 deg wrist limit).
5. ASL / DEAF APPLAUSE (2-handed finale):
   - Both wide-open hands lift high and flutter wrist_roll smoothly in celebration,
     then return smoothly to rest once.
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
    parser = argparse.ArgumentParser(description="Bimanual ASL: Happy Birthday to You!")
    parser.add_argument("--happy-loops", type=int, default=2, help="HAPPY scoop cycles (default: 2)")
    parser.add_argument("--applause-sec", type=float, default=2.6, help="Deaf applause finale duration (default: 2.6)")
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

        # --- ACT 1: "HAPPY" (2-handed, calibrated staggered chest scoops) ---
        print("1) HAPPY: staggered flat open hands brushing upward...")
        r_hand.open_hand(speed=7)
        l_hand.open_hand(speed=7)
        r_cmd = pose("right", lift=650, elbow=480, pan_in=420, wrist_fwd=340, roll_in=2048)
        l_cmd = pose("left", lift=280, elbow=280, pan_in=900, wrist_fwd=340, roll_in=2048)
        interpolate_arms([(r_arm, rest_r_arm, r_cmd), (l_arm, rest_l_arm, l_cmd)], duration=1.3, hz=hz)

        happy_freq = 0.85
        t_start = time.monotonic()
        while time.monotonic() - t_start < args.happy_loops / happy_freq:
            t0 = time.monotonic()
            theta = 2.0 * math.pi * happy_freq * (t0 - t_start)
            scoop = 0.5 * (1.0 - math.cos(theta))
            r_lift = int(650 + 140 * scoop)
            l_lift = int(280 + 140 * scoop)
            r_pan = int(420 - 100 * math.sin(theta))
            l_pan = int(900 - 100 * math.sin(theta))
            r_cmd = pose("right", lift=r_lift, elbow=480, pan_in=r_pan, wrist_fwd=340, roll_in=2048)
            l_cmd = pose("left", lift=l_lift, elbow=280, pan_in=l_pan, wrist_fwd=340, roll_in=2048)
            r_arm.sync_write_positions(r_cmd)
            l_arm.sync_write_positions(l_cmd)
            time.sleep(max(0.0, dt - (time.monotonic() - t0)))

        # --- ACT 2: "BIRTH" (2-handed: Left flat base, Right sweeps forward & out) ---
        print("2) BIRTH: Left base + Right sweeping forward...")
        l_birth = pose("left", lift=300, elbow=280, pan_in=520, wrist_fwd=420, roll_in=1024)
        r_birth_start = pose("right", lift=520, elbow=440, pan_in=360, wrist_fwd=360, roll_in=1024)
        interpolate_arms([(r_arm, r_cmd, r_birth_start), (l_arm, l_cmd, l_birth)], duration=0.8, hz=hz)

        r_birth_out = pose("right", lift=460, elbow=300, pan_in=140, wrist_fwd=420, roll_in=800)
        interpolate_arms([(r_arm, r_birth_start, r_birth_out)], duration=0.85, hz=hz)
        r_cmd, l_cmd = r_birth_out, l_birth
        time.sleep(0.2)

        # --- ACT 3: "DAY" (2-handed: Left horizon, Right '1' sun arc across) ---
        print("3) DAY: Left horizon + Right '1' arcing like the sun...")
        r_hand.point(speed=7)
        l_hand.open_hand(speed=7)
        l_horizon = pose("left", lift=340, elbow=300, pan_in=560, wrist_fwd=380, roll_in=1024)
        r_sun_start = pose("right", lift=640, elbow=420, pan_in=-180, wrist_fwd=220, roll_in=0)
        interpolate_arms([(r_arm, r_cmd, r_sun_start), (l_arm, l_cmd, l_horizon)], duration=0.75, hz=hz)

        arc_steps = int(1.3 * hz)
        for step in range(1, arc_steps + 1):
            t0 = time.monotonic()
            s = min_jerk(step / arc_steps)
            pan = int(-180 + 520 * s)
            lift = int(600 + 150 * math.sin(math.pi * s) - 80 * s)
            elbow = int(420 - 60 * math.sin(math.pi * s))
            r_cmd = pose("right", lift=lift, elbow=elbow, pan_in=pan, wrist_fwd=220, roll_in=0)
            r_arm.sync_write_positions(r_cmd)
            time.sleep(max(0.0, dt - (time.monotonic() - t0)))
        l_cmd = l_horizon
        time.sleep(0.2)

        # --- ACT 4: "TO YOU" (2-handed pointing inward -> forward) ---
        print("4) TO YOU: pointing inward -> forward toward the birthday person...")
        r_hand.point(speed=7)
        l_hand.point(speed=7)
        r_to = pose("right", lift=520, elbow=380, pan_in=260, wrist_fwd=260, roll_in=1024)
        l_to = pose("left", lift=520, elbow=380, pan_in=260, wrist_fwd=260, roll_in=1024)
        interpolate_arms([(r_arm, r_cmd, r_to), (l_arm, l_cmd, l_to)], duration=0.6, hz=hz)

        r_you = pose("right", lift=540, elbow=340, pan_in=60, wrist_fwd=args.you_wrist, roll_in=1024)
        l_you = pose("left", lift=540, elbow=340, pan_in=60, wrist_fwd=args.you_wrist, roll_in=1024)
        interpolate_arms([(r_arm, r_to, r_you), (l_arm, l_to, l_you)], duration=0.55, hz=hz)
        r_cmd, l_cmd = r_you, l_you
        time.sleep(0.65)

        # --- ACT 5: ASL / DEAF APPLAUSE FINALE ---
        print("5) ASL / Deaf Applause finale!")
        r_hand.spread_hand(speed=7)
        l_hand.spread_hand(speed=7)
        r_app = pose("right", lift=650, elbow=440, pan_in=-160, wrist_fwd=220, roll_in=0)
        l_app = pose("left", lift=650, elbow=440, pan_in=-160, wrist_fwd=220, roll_in=0)
        interpolate_arms([(r_arm, r_cmd, r_app), (l_arm, l_cmd, l_app)], duration=0.75, hz=hz)

        app_steps = int(args.applause_sec * hz)
        for step in range(1, app_steps + 1):
            t0 = time.monotonic()
            elapsed = step / hz
            flutter = int(340 * math.sin(2.0 * math.pi * 2.2 * elapsed))
            r_cmd = pose("right", lift=650, elbow=440, pan_in=-160, wrist_fwd=220, roll_in=flutter)
            l_cmd = pose("left", lift=650, elbow=440, pan_in=-160, wrist_fwd=220, roll_in=flutter)
            r_arm.sync_write_positions(r_cmd)
            l_arm.sync_write_positions(l_cmd)
            time.sleep(max(0.0, dt - (time.monotonic() - t0)))

        # --- STEP 6: RETURN TO REST ONCE ---
        print("6) Returning smoothly to resting pose...")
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
