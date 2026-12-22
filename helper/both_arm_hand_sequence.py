import argparse
import time
import tomllib
from pathlib import Path
import numpy as np
from rustypot import Scs0009PyController
from scservo_sdk import PortHandler, PacketHandler, COMM_SUCCESS

# Calibrated MiddlePos (deg)
MIDDLE_POS_R = [3, 0, -5, -8, -2, 5, -12, 0]     # Right Hand IDs 1..8
MIDDLE_POS_L = [3, -3, -1, -10, 5, 2, -7, 3]    # Left Hand IDs 11..18

MAX_SPEED = 7
CLOSE_SPEED = 3
ARM_JOINTS = [1, 2, 3, 4, 5]


def open_arm(port_name):
    p = PortHandler(port_name)
    pkt = PacketHandler(0)
    if not p.openPort() or not p.setBaudRate(1000000):
        raise RuntimeError(f"Could not open SO-ARM port {port_name}")
    return p, pkt


def read_arm_pos(pkt, port, motor_id, label):
    pos, res, err = pkt.read2ByteTxRx(port, motor_id, 56)
    if res != COMM_SUCCESS or err != 0:
        raise RuntimeError(f"Failed to read {label} motor ID {motor_id}")
    return pos


def move_arm_joint(pkt, port, motor_id, goal_ticks, speed=250, accel=20):
    pkt.write1ByteTxRx(port, motor_id, 41, accel)  # Smooth ramp-up / ramp-down
    pkt.write2ByteTxRx(port, motor_id, 46, speed)
    pkt.write2ByteTxRx(port, motor_id, 42, max(0, min(4095, int(goal_ticks))))


def wait_arm_settled(pkt, port, targets, label, timeout=4.0, tol=25):
    deadline = time.time() + timeout
    while time.time() < deadline:
        if all(abs(read_arm_pos(pkt, port, j, label) - t) <= tol for j, t in targets.items()):
            return
        time.sleep(0.05)


def move_finger(hand, ids, middle_pos, idx1, idx2, angle1, angle2, speed):
    id1, id2 = ids[idx1], ids[idx2]
    hand.write_goal_speed(id1, speed)
    time.sleep(0.0002)
    hand.write_goal_speed(id2, speed)
    time.sleep(0.0002)
    hand.write_goal_position(id1, np.deg2rad(middle_pos[idx1] + angle1))
    hand.write_goal_position(id2, np.deg2rad(middle_pos[idx2] + angle2))
    time.sleep(0.002)


def set_hand_pose(hand, ids, middle_pos, angle1, angle2, speed, thumb_speed=None):
    move_finger(hand, ids, middle_pos, 0, 1, angle1, angle2, speed)
    move_finger(hand, ids, middle_pos, 2, 3, angle1, angle2, speed)
    move_finger(hand, ids, middle_pos, 4, 5, angle1, angle2, speed)
    move_finger(hand, ids, middle_pos, 6, 7, angle1, angle2, thumb_speed or speed)


def main():
    cfg = tomllib.loads((Path(__file__).resolve().parents[1] / "config" / "robot.toml").read_text())
    parser = argparse.ArgumentParser(description="Both SO-ARM 101 + AmazingHand coordinated sequence")
    parser.add_argument("--r-arm-port", default=cfg["right_arm"]["port"], help="Right SO-ARM 101 (5V)")
    parser.add_argument("--r-hand-port", default=cfg["right_hand"]["port"], help="Right AmazingHand")
    parser.add_argument("--l-arm-port", default=cfg["left_arm"]["port"], help="Left SO-ARM 101 (12V)")
    parser.add_argument("--l-hand-port", default=cfg["left_hand"]["port"], help="Left AmazingHand")
    parser.add_argument("--lift-ticks", type=int, default=450, help="Rise amount in ticks (~450 = 40 deg)")
    parser.add_argument("--r-lift-dir", type=int, choices=[1, -1], default=1, help="Flip to -1 if Right arm moves down")
    parser.add_argument("--l-lift-dir", type=int, choices=[1, -1], default=1, help="Flip to -1 if Left arm moves down")
    parser.add_argument("--r-speed", type=int, default=250, help="Right SO-ARM speed (default: 250)")
    parser.add_argument("--l-speed", type=int, default=180, help="Left SO-ARM (12V) speed (default: 180)")
    parser.add_argument("--accel", type=int, default=20, help="STS3215 acceleration ramp (default: 20)")
    args = parser.parse_args()

    r_arm_p, r_arm_pkt = open_arm(args.r_arm_port)
    l_arm_p, l_arm_pkt = open_arm(args.l_arm_port)
    r_hand = Scs0009PyController(serial_port=args.r_hand_port, baudrate=1000000, timeout=0.5)
    l_hand = Scs0009PyController(serial_port=args.l_hand_port, baudrate=1000000, timeout=0.5)

    r_ids = list(range(1, 9))
    l_ids = list(range(11, 19))

    try:
        # 1. Read resting positions for all 4 devices & enable torque
        rest_r_arm = {j: read_arm_pos(r_arm_pkt, r_arm_p, j, "Right Arm") for j in ARM_JOINTS}
        rest_l_arm = {j: read_arm_pos(l_arm_pkt, l_arm_p, j, "Left Arm") for j in ARM_JOINTS}
        rest_r_hand = {i: float(np.asarray(r_hand.read_present_position(i)).item()) for i in r_ids}
        rest_l_hand = {i: float(np.asarray(l_hand.read_present_position(i)).item()) for i in l_ids}

        for j in ARM_JOINTS:
            r_arm_pkt.write1ByteTxRx(r_arm_p, j, 40, 1)
            l_arm_pkt.write1ByteTxRx(l_arm_p, j, 40, 1)
        r_hand.write_torque_enable(1, 1)
        l_hand.write_torque_enable(11, 1)

        # 2. Rise both arms + open both hands in parallel
        print("Rising both arms & opening both hands...")
        r_delta = args.lift_ticks * args.r_lift_dir
        l_delta = args.lift_ticks * args.l_lift_dir
        move_arm_joint(r_arm_pkt, r_arm_p, 2, rest_r_arm[2] + r_delta, args.r_speed, args.accel)
        move_arm_joint(r_arm_pkt, r_arm_p, 3, rest_r_arm[3] - r_delta, args.r_speed, args.accel)
        move_arm_joint(l_arm_pkt, l_arm_p, 2, rest_l_arm[2] + l_delta, args.l_speed, args.accel)
        move_arm_joint(l_arm_pkt, l_arm_p, 3, rest_l_arm[3] - l_delta, args.l_speed, args.accel)
        set_hand_pose(r_hand, r_ids, MIDDLE_POS_R, -35, 35, MAX_SPEED)
        set_hand_pose(l_hand, l_ids, MIDDLE_POS_L, -35, 35, MAX_SPEED)
        time.sleep(2.0)

        # 3. Close both hands
        print("Closing both hands...")
        set_hand_pose(r_hand, r_ids, MIDDLE_POS_R, 90, -90, CLOSE_SPEED, thumb_speed=CLOSE_SPEED + 1)
        set_hand_pose(l_hand, l_ids, MIDDLE_POS_L, 90, -90, CLOSE_SPEED, thumb_speed=CLOSE_SPEED + 1)
        time.sleep(3.0)

        # 4. Return both hands & both arms to original resting positions
        print("Returning both arms & hands to original resting positions...")
        for i in r_ids:
            r_hand.write_goal_speed(i, MAX_SPEED)
            time.sleep(0.0002)
            r_hand.write_goal_position(i, rest_r_hand[i])
            time.sleep(0.002)
        for i in l_ids:
            l_hand.write_goal_speed(i, MAX_SPEED)
            time.sleep(0.0002)
            l_hand.write_goal_position(i, rest_l_hand[i])
            time.sleep(0.002)
        for j in ARM_JOINTS:
            move_arm_joint(r_arm_pkt, r_arm_p, j, rest_r_arm[j], args.r_speed, args.accel)
            move_arm_joint(l_arm_pkt, l_arm_p, j, rest_l_arm[j], args.l_speed, args.accel)
        wait_arm_settled(r_arm_pkt, r_arm_p, rest_r_arm, "Right Arm")
        wait_arm_settled(l_arm_pkt, l_arm_p, rest_l_arm, "Left Arm")
        time.sleep(0.3)
        print("Done!")
    finally:
        for j in ARM_JOINTS:
            r_arm_pkt.write1ByteTxRx(r_arm_p, j, 40, 0)
            l_arm_pkt.write1ByteTxRx(l_arm_p, j, 40, 0)
        r_hand.write_torque_enable(1, 2)
        l_hand.write_torque_enable(11, 2)
        r_arm_p.closePort()
        l_arm_p.closePort()


if __name__ == "__main__":
    main()
