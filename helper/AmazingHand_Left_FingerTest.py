import time
import tomllib
from pathlib import Path
import numpy as np

from rustypot import Scs0009PyController

cfg = tomllib.loads((Path(__file__).resolve().parents[1] / "config" / "robot.toml").read_text())
hand_cfg = cfg["left_hand"]

# Left Hand finger ID pairs (assets/Both_Hands-IDs.jpg):
# Index: 15, 16 | Middle: 13, 14 | Ring: 11, 12 | Thumb: 17, 18
ID_1 = 11  # Change to servo ID you want to test
ID_2 = 12  # Change to servo ID you want to test
MiddlePos_1 = 0  # Middle position (deg) for servo ID_1
MiddlePos_2 = 0  # Middle position (deg) for servo ID_2


c = Scs0009PyController(
    serial_port=hand_cfg["port"],
    baudrate=1000000,
    timeout=0.5,
)


def main():
    c.write_torque_enable(ID_1, 1)
    c.write_torque_enable(ID_2, 1)
    # 1 = On / 2 = Off / 3 = Free

    while True:
        CloseFinger()
        time.sleep(3)

        OpenFinger()
        time.sleep(1)


def CloseFinger():
    c.write_goal_speed(ID_1, 6)  # Set speed for ID_1 to 6 => Max Speed
    c.write_goal_speed(ID_2, 6)  # Set speed for ID_2 to 6 => Max Speed
    Pos_1 = np.deg2rad(MiddlePos_1 + 90)
    Pos_2 = np.deg2rad(MiddlePos_2 - 90)
    c.write_goal_position(ID_1, Pos_1)
    c.write_goal_position(ID_2, Pos_2)
    time.sleep(0.01)


def OpenFinger():
    c.write_goal_speed(ID_1, 6)  # Set speed for ID_1 to 6 => Max Speed
    c.write_goal_speed(ID_2, 6)  # Set speed for ID_2 to 6 => Max Speed
    Pos_1 = np.deg2rad(MiddlePos_1 - 30)
    Pos_2 = np.deg2rad(MiddlePos_2 + 30)
    c.write_goal_position(ID_1, Pos_1)
    c.write_goal_position(ID_2, Pos_2)
    time.sleep(0.01)


if __name__ == "__main__":
    main()
