import argparse
import time
import tomllib
from pathlib import Path
import numpy as np
from rustypot import Scs0009PyController
from scservo_sdk import PortHandler, PacketHandler, COMM_SUCCESS

# Right Hand calibrated MiddlePos (from helper/AmazingHand_Demo.py)
MIDDLE_POS = [3, 0, -5, -8, -2, 5, -12, 0]
MAX_SPEED = 7
CLOSE_SPEED = 3

ARM_JOINTS = [1, 2, 3, 4, 5]


def read_arm_pos(pkt, port, motor_id):
    pos, res, err = pkt.read2ByteTxRx(port, motor_id, 56)
    if res != COMM_SUCCESS or err != 0:
        raise RuntimeError(f"Failed to read SO-ARM motor ID {motor_id}")
    return pos


def move_arm_joint(pkt, port, motor_id, goal_ticks, speed=250):
    pkt.write2ByteTxRx(port, motor_id, 46, speed)
    pkt.write2ByteTxRx(port, motor_id, 42, max(0, min(4095, int(goal_ticks))))


def move_finger(hand, id1, id2, idx1, idx2, angle1, angle2, speed):
    hand.write_goal_speed(id1, speed)
    time.sleep(0.0002)
    hand.write_goal_speed(id2, speed)
    time.sleep(0.0002)
    hand.write_goal_position(id1, np.deg2rad(MIDDLE_POS[idx1] + angle1))
    hand.write_goal_position(id2, np.deg2rad(MIDDLE_POS[idx2] + angle2))
    time.sleep(0.005)


def set_hand_pose(hand, angle1, angle2, speed, thumb_speed=None):
    move_finger(hand, 1, 2, 0, 1, angle1, angle2, speed)  # Index
    move_finger(hand, 3, 4, 2, 3, angle1, angle2, speed)  # Middle
    move_finger(hand, 5, 6, 4, 5, angle1, angle2, speed)  # Ring
    move_finger(hand, 7, 8, 6, 7, angle1, angle2, thumb_speed or speed)  # Thumb


def main():
    cfg = tomllib.loads((Path(__file__).resolve().parents[1] / "config" / "robot.toml").read_text())
    parser = argparse.ArgumentParser(description="Right SO-ARM 101 + AmazingHand coordinated sequence")
    parser.add_argument("--arm-port", default=cfg["right_arm"]["port"], help="SO-ARM 101 serial port")
    parser.add_argument("--hand-port", default=cfg["right_hand"]["port"], help="AmazingHand serial port")
    parser.add_argument("--lift-ticks", type=int, default=450, help="Rise amount in ticks (~450 = 40 deg)")
    parser.add_argument("--lift-dir", type=int, choices=[1, -1], default=1, help="Flip to -1 if arm moves down instead of up")
    parser.add_argument("--arm-speed", type=int, default=250, help="SO-ARM move speed (default: 250)")
    parser.add_argument("--keep-closed", action="store_true", help="Keep AmazingHand closed instead of returning to start pose")
    args = parser.parse_args()

    arm_port = PortHandler(args.arm_port)
    arm_pkt = PacketHandler(0)
    if not arm_port.openPort() or not arm_port.setBaudRate(1000000):
        raise SystemExit(f"Could not open SO-ARM port {args.arm_port}")

    hand = Scs0009PyController(serial_port=args.hand_port, baudrate=1000000, timeout=0.5)

    try:
        # 1. Read resting positions (arm + hand) & enable torque
        rest_pos = {jid: read_arm_pos(arm_pkt, arm_port, jid) for jid in ARM_JOINTS}
        rest_hand = {hid: float(np.asarray(hand.read_present_position(hid)).item()) for hid in range(1, 9)}
        print("Resting arm positions:", rest_pos)
        for jid in ARM_JOINTS:
            arm_pkt.write1ByteTxRx(arm_port, jid, 40, 1)
        hand.write_torque_enable(1, 1)

        # 2. Rise SO-ARM (shoulder_lift ID 2 + counter-rotate elbow_flex ID 3)
        delta = args.lift_ticks * args.lift_dir
        print("Rising SO-ARM 101...")
        move_arm_joint(arm_pkt, arm_port, 2, rest_pos[2] + delta, args.arm_speed)
        move_arm_joint(arm_pkt, arm_port, 3, rest_pos[3] - delta, args.arm_speed)
        time.sleep(2.0)

        # 3. Open AmazingHand
        print("Opening AmazingHand...")
        set_hand_pose(hand, -35, 35, MAX_SPEED)
        time.sleep(1.0)

        # 4. Close AmazingHand (match Demo timing & faster thumb so it tucks cleanly)
        print("Closing AmazingHand...")
        set_hand_pose(hand, 90, -90, CLOSE_SPEED, thumb_speed=CLOSE_SPEED + 1)
        time.sleep(3.0)

        # 5. Lower arm back to rest, and return hand to its exact starting position (unless --keep-closed)
        print("Returning SO-ARM 101 & AmazingHand to original resting position...")
        if not args.keep_closed:
            for hid in range(1, 9):
                hand.write_goal_speed(hid, MAX_SPEED)
                time.sleep(0.0002)
                hand.write_goal_position(hid, rest_hand[hid])
                time.sleep(0.005)
            time.sleep(1.0)

        for jid in ARM_JOINTS:
            move_arm_joint(arm_pkt, arm_port, jid, rest_pos[jid], args.arm_speed)
        time.sleep(2.0)
        print("Done!")
    finally:
        for jid in ARM_JOINTS:
            arm_pkt.write1ByteTxRx(arm_port, jid, 40, 0)
        hand.write_torque_enable(1, 2)  # Disable hand torque
        arm_port.closePort()


if __name__ == "__main__":
    main()
