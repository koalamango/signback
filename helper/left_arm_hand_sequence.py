import argparse
import time
import tomllib
from pathlib import Path
import numpy as np
from rustypot import Scs0009PyController
from scservo_sdk import PortHandler, PacketHandler, COMM_SUCCESS

# Left Hand calibrated MiddlePos (IDs 11..18)
MIDDLE_POS_L = [3, -3, -1, -10, 5, 2, -7, 3]
MAX_SPEED = 7
CLOSE_SPEED = 3
ARM_JOINTS = [1, 2, 3, 4, 5]
LEFT_HAND_IDS = list(range(11, 19))


def read_arm_pos(pkt, port, motor_id):
    pos, res, err = pkt.read2ByteTxRx(port, motor_id, 56)
    if res != COMM_SUCCESS or err != 0:
        raise RuntimeError(f"Failed to read Left SO-ARM motor ID {motor_id}")
    return pos


def move_arm_joint(pkt, port, motor_id, goal_ticks, speed=180, accel=20):
    pkt.write1ByteTxRx(port, motor_id, 41, accel)  # Smooth ramp for 12V servos
    pkt.write2ByteTxRx(port, motor_id, 46, speed)
    pkt.write2ByteTxRx(port, motor_id, 42, max(0, min(4095, int(goal_ticks))))


def wait_arm_settled(pkt, port, targets, timeout=4.0, tol=25):
    deadline = time.time() + timeout
    while time.time() < deadline:
        if all(abs(read_arm_pos(pkt, port, j) - t) <= tol for j, t in targets.items()):
            return
        time.sleep(0.05)


def move_finger(hand, idx1, idx2, angle1, angle2, speed):
    id1, id2 = LEFT_HAND_IDS[idx1], LEFT_HAND_IDS[idx2]
    hand.write_goal_speed(id1, speed)
    time.sleep(0.0002)
    hand.write_goal_speed(id2, speed)
    time.sleep(0.0002)
    hand.write_goal_position(id1, np.deg2rad(MIDDLE_POS_L[idx1] + angle1))
    hand.write_goal_position(id2, np.deg2rad(MIDDLE_POS_L[idx2] + angle2))
    time.sleep(0.005)


def set_hand_pose(hand, angle1, angle2, speed, thumb_speed=None):
    move_finger(hand, 0, 1, angle1, angle2, speed)
    move_finger(hand, 2, 3, angle1, angle2, speed)
    move_finger(hand, 4, 5, angle1, angle2, speed)
    move_finger(hand, 6, 7, angle1, angle2, thumb_speed or speed)


def main():
    cfg = tomllib.loads((Path(__file__).resolve().parents[1] / "config" / "robot.toml").read_text())
    parser = argparse.ArgumentParser(description="Left SO-ARM 101 (12V) + Left AmazingHand sequence")
    parser.add_argument("--arm-port", default=cfg["left_arm"]["port"], help="Left SO-ARM 101 (12V) port")
    parser.add_argument("--hand-port", default=cfg["left_hand"]["port"], help="Left AmazingHand port")
    parser.add_argument("--lift-ticks", type=int, default=450, help="Rise amount in ticks (~450 = 40 deg)")
    parser.add_argument("--lift-dir", type=int, choices=[1, -1], default=1, help="Flip to -1 if arm moves down")
    parser.add_argument("--arm-speed", type=int, default=180, help="SO-ARM speed (default: 180 for smooth 12V)")
    parser.add_argument("--accel", type=int, default=20, help="STS3215 acceleration ramp (default: 20)")
    args = parser.parse_args()

    arm_port = PortHandler(args.arm_port)
    arm_pkt = PacketHandler(0)
    if not arm_port.openPort() or not arm_port.setBaudRate(1000000):
        raise SystemExit(f"Could not open Left SO-ARM port {args.arm_port}")

    hand = Scs0009PyController(serial_port=args.hand_port, baudrate=1000000, timeout=0.5)

    try:
        rest_pos = {j: read_arm_pos(arm_pkt, arm_port, j) for j in ARM_JOINTS}
        rest_hand = {i: float(np.asarray(hand.read_present_position(i)).item()) for i in LEFT_HAND_IDS}
        print("Resting Left arm positions:", rest_pos)

        for j in ARM_JOINTS:
            arm_pkt.write1ByteTxRx(arm_port, j, 40, 1)
        hand.write_torque_enable(11, 1)

        # Rise Left arm + open Left hand
        delta = args.lift_ticks * args.lift_dir
        print("Rising Left SO-ARM 101 & opening Left AmazingHand...")
        move_arm_joint(arm_pkt, arm_port, 2, rest_pos[2] + delta, args.arm_speed, args.accel)
        move_arm_joint(arm_pkt, arm_port, 3, rest_pos[3] - delta, args.arm_speed, args.accel)
        set_hand_pose(hand, -35, 35, MAX_SPEED)
        time.sleep(2.0)

        # Close Left hand
        print("Closing Left AmazingHand...")
        set_hand_pose(hand, 90, -90, CLOSE_SPEED, thumb_speed=CLOSE_SPEED + 1)
        time.sleep(3.0)

        # Return both to original resting pose
        print("Returning Left arm & hand to original resting position...")
        for i in LEFT_HAND_IDS:
            hand.write_goal_speed(i, MAX_SPEED)
            time.sleep(0.0002)
            hand.write_goal_position(i, rest_hand[i])
            time.sleep(0.002)
        for j in ARM_JOINTS:
            move_arm_joint(arm_pkt, arm_port, j, rest_pos[j], args.arm_speed, args.accel)
        wait_arm_settled(arm_pkt, arm_port, rest_pos)
        time.sleep(0.3)
        print("Done!")
    finally:
        for j in ARM_JOINTS:
            arm_pkt.write1ByteTxRx(arm_port, j, 40, 0)
        hand.write_torque_enable(11, 2)
        arm_port.closePort()


if __name__ == "__main__":
    main()
