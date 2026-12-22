"""Bimanual Rock-Paper-Scissors duel: Right vs Left facing each other with winner celebration!"""

import argparse
import random
import sys
import time
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from controllers import SO101Arm, AmazingHand, load_robot, min_jerk

CONFIG_PATH = ROOT / "config" / "robot.toml"
CHOICES = ("rock", "paper", "scissors")
BEATS = {"rock": "scissors", "scissors": "paper", "paper": "rock"}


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


def throw_shape(hand: AmazingHand, choice: str):
    if choice == "rock":
        hand.close_hand(speed=5)
    elif choice == "paper":
        hand.open_hand(speed=7)
    else:
        hand.victory(speed=7)


def main():
    parser = argparse.ArgumentParser(description="Right vs Left Rock-Paper-Scissors duel!")
    parser.add_argument("--rounds", type=int, default=3, help="Number of rounds (default: 3)")
    parser.add_argument("--r-lift-dir", type=int, choices=[1, -1], default=1)
    parser.add_argument("--l-lift-dir", type=int, choices=[1, -1], default=1)
    parser.add_argument("--face-dir", type=int, choices=[1, -1], default=1, help="Flip to -1 if arms turn outward")
    parser.add_argument("--wrist-dir", type=int, choices=[1, -1], default=1)
    args = parser.parse_args()

    r_arm, r_hand, l_arm, l_hand = load_robot()

    wrist_fwd = 200 * args.wrist_dir
    rest_r_arm, rest_l_arm = {}, {}
    rest_r_hand, rest_l_hand = {}, {}

    def arm_pose(side: str, lift: int = 520, pan_in: int = 280, wrist_delta: int = 0, roll: int = 0):
        base = dict(rest_r_arm if side == "right" else rest_l_arm)
        ldir = args.r_lift_dir if side == "right" else args.l_lift_dir
        sign = -1 if side == "right" else 1
        base[1] += pan_in * sign * args.face_dir
        base[2] += lift * ldir
        base[3] -= lift * ldir
        base[4] += wrist_fwd + wrist_delta * args.wrist_dir
        base[5] += roll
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

        # Face each other
        print("Facing off...")
        r_hand.close_hand(speed=5)
        l_hand.close_hand(speed=5)
        move_arms_smooth([(r_arm, arm_pose("right")), (l_arm, arm_pose("left"))], duration=1.5)

        scores = {"right": 0, "left": 0}
        for rnd in range(1, args.rounds + 1):
            print(f"\n--- Round {rnd} ---")
            r_hand.close_hand(speed=5)
            l_hand.close_hand(speed=5)

            for beat in range(3):
                move_arms_smooth([(r_arm, arm_pose("right", 620)), (l_arm, arm_pose("left", 620))], duration=0.3)
                if beat == 2:
                    r_choice = random.choice(CHOICES)
                    l_choice = random.choice(CHOICES)
                    throw_shape(r_hand, r_choice)
                    throw_shape(l_hand, l_choice)
                move_arms_smooth([(r_arm, arm_pose("right", 450)), (l_arm, arm_pose("left", 450))], duration=0.3)

            if r_choice == l_choice:
                print(f"Right: {r_choice.upper()}  vs  Left: {l_choice.upper()}  -> TIE!")
                move_arms_smooth(
                    [(r_arm, arm_pose("right", 520)), (l_arm, arm_pose("left", 520))],
                    duration=0.6,
                )
            elif BEATS[r_choice] == l_choice:
                scores["right"] += 1
                print(f"Right: {r_choice.upper()}  vs  Left: {l_choice.upper()}  -> RIGHT WINS!")
                move_arms_smooth(
                    [(r_arm, arm_pose("right", 650)), (l_arm, arm_pose("left", 420, wrist_delta=-180))],
                    duration=0.6,
                )
            else:
                scores["left"] += 1
                print(f"Right: {r_choice.upper()}  vs  Left: {l_choice.upper()}  -> LEFT WINS!")
                move_arms_smooth(
                    [(r_arm, arm_pose("right", 420, wrist_delta=-180)), (l_arm, arm_pose("left", 650))],
                    duration=0.6,
                )
            time.sleep(0.7)

        print(f"\nFinal Score -> Right: {scores['right']} | Left: {scores['left']}")
        print("Returning smoothly to resting pose...")
        r_hand.move_raw_rad(rest_r_hand, speed=7)
        l_hand.move_raw_rad(rest_l_hand, speed=7)
        move_arms_smooth([(r_arm, rest_r_arm), (l_arm, rest_l_arm)], duration=1.6)
        time.sleep(0.3)
    finally:
        r_arm.close()
        l_arm.close()
        r_hand.set_torque(False)
        l_hand.set_torque(False)


if __name__ == "__main__":
    main()
