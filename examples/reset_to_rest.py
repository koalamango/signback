"""Reset arms and hands smoothly back to their saved resting pose (recovery script)."""

import argparse
import json
import sys
import time
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from controllers import SO101Arm, AmazingHand, load_config, min_jerk

CONFIG_PATH = ROOT / "config" / "robot.toml"
REST_POSE_PATH = ROOT / "config" / "rest_pose.json"


def move_arms_smooth(arms_and_targets: list[tuple[SO101Arm, dict[int, int]]], duration: float = 2.0, hz: int = 50):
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
    parser = argparse.ArgumentParser(description="Save or reset arms & hands to default resting pose")
    parser.add_argument("--save", action="store_true", help="Save current resting pose to config/rest_pose.json")
    parser.add_argument("--side", choices=["both", "right", "left"], default="both")
    parser.add_argument("--duration", type=float, default=2.0, help="Smooth return duration in seconds")
    args = parser.parse_args()

    cfg = load_config()
    sides = ["right", "left"] if args.side == "both" else [args.side]

    arms: dict[str, SO101Arm] = {}
    hands: dict[str, AmazingHand] = {}

    for side in sides:
        arm_cfg = cfg[f"{side}_arm"]
        hand_cfg = cfg[f"{side}_hand"]
        if arm_cfg["port"]:
            try:
                arms[side] = SO101Arm(arm_cfg["port"], arm_cfg["baudrate"], arm_cfg["joint_ids"])
            except Exception as e:
                print(f"Warning: skipping {side}_arm ({e})")
        if hand_cfg["port"]:
            try:
                hands[side] = AmazingHand(
                    hand_cfg["port"],
                    hand_cfg["servo_ids"],
                    hand_cfg["middle_pos_deg"],
                    side=side,
                    baudrate=hand_cfg["baudrate"],
                )
            except Exception as e:
                print(f"Warning: skipping {side}_hand ({e})")

    try:
        if args.save:
            data = {"arms": {}, "hands": {}}
            for side, arm in arms.items():
                data["arms"][side] = {str(k): v for k, v in arm.read_positions().items()}
            for side, hand in hands.items():
                data["hands"][side] = {str(k): v for k, v in hand.read_positions_rad().items()}
            REST_POSE_PATH.write_text(json.dumps(data, indent=2))
            print(f"Saved resting pose to {REST_POSE_PATH}")
            return

        if not REST_POSE_PATH.exists():
            raise SystemExit(
                f"No saved pose at {REST_POSE_PATH}.\n"
                "Place arms/hands in their resting pose on the table and run:\n"
                "  python examples/reset_to_rest.py --save"
            )

        saved = json.loads(REST_POSE_PATH.read_text())

        # Enable torque and return hands first, then smoothly lower arms
        for side, hand in hands.items():
            if side in saved.get("hands", {}):
                hand.set_torque(True)
                targets = {int(k): v for k, v in saved["hands"][side].items()}
                hand.move_raw_rad(targets, speed=7)

        arm_targets = []
        for side, arm in arms.items():
            if side in saved.get("arms", {}):
                arm.set_torque(True)
                targets = {int(k): v for k, v in saved["arms"][side].items()}
                arm_targets.append((arm, targets))

        if arm_targets:
            print("Smoothly returning arms to saved resting pose...")
            move_arms_smooth(arm_targets, duration=args.duration)
            time.sleep(0.3)

        print("Reset complete! Disabling torque.")
    finally:
        for arm in arms.values():
            arm.close()
        for hand in hands.values():
            try:
                hand.set_torque(False)
            except Exception:
                pass


if __name__ == "__main__":
    main()
