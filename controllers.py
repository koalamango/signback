"""Hardware controllers for SO-ARM 101 (STS3215) and AmazingHand (SCS0009)."""

import time
import tomllib
from pathlib import Path
import numpy as np
from rustypot import Scs0009PyController
from scservo_sdk import PortHandler, PacketHandler, GroupSyncWrite, COMM_SUCCESS


def min_jerk(t: float) -> float:
    """Minimum-jerk easing curve for t in [0, 1]."""
    t = max(0.0, min(1.0, t))
    return 10.0 * t**3 - 15.0 * t**4 + 6.0 * t**5


class SO101Arm:
    """Controller for a 5-DOF SO-ARM 101 (STS3215 servos, IDs 1..5)."""

    def __init__(self, port: str, baudrate: int = 1000000, joint_ids=(1, 2, 3, 4, 5)):
        self.port_name = port
        self.joint_ids = list(joint_ids)
        self._port = PortHandler(port)
        self._pkt = PacketHandler(0)
        if not self._port.openPort() or not self._port.setBaudRate(baudrate):
            raise RuntimeError(f"Could not open SO-ARM port {port} at {baudrate} baud")
        # GroupSyncWrite on Goal_Position (reg 42, 2 bytes)
        self._sync_pos = GroupSyncWrite(self._port, self._pkt, 42, 2)

    def read_positions(self) -> dict[int, int]:
        positions = {}
        for jid in self.joint_ids:
            for attempt in range(3):
                pos, res, err = self._pkt.read2ByteTxRx(self._port, jid, 56)
                if res == COMM_SUCCESS and err == 0:
                    positions[jid] = pos
                    break
                time.sleep(0.01)
            else:
                raise RuntimeError(f"Failed to read SO-ARM ID {jid} on {self.port_name}")
        return positions

    def set_torque(self, enable: bool) -> None:
        val = 1 if enable else 0
        for jid in self.joint_ids:
            self._pkt.write1ByteTxRx(self._port, jid, 40, val)

    def configure_streaming(self) -> None:
        """Set Acceleration=0 and Goal_Speed=0 so servos track 50Hz+ curves cleanly."""
        for jid in self.joint_ids:
            self._pkt.write1ByteTxRx(self._port, jid, 41, 0)
            self._pkt.write2ByteTxRx(self._port, jid, 46, 0)

    def sync_write_positions(self, targets: dict[int, int]) -> None:
        """Send all joint target positions in a single USB packet."""
        self._sync_pos.clearParam()
        for jid, ticks in targets.items():
            val = max(0, min(4095, int(round(ticks))))
            self._sync_pos.addParam(jid, [val & 0xFF, (val >> 8) & 0xFF])
        self._sync_pos.txPacket()

    def move_joint(self, joint_id: int, goal_ticks: int, speed: int = 250, accel: int = 20) -> None:
        self._pkt.write1ByteTxRx(self._port, joint_id, 41, accel)
        self._pkt.write2ByteTxRx(self._port, joint_id, 46, speed)
        self._pkt.write2ByteTxRx(self._port, joint_id, 42, max(0, min(4095, int(goal_ticks))))

    def move_all(self, targets: dict[int, int], speed: int = 250, accel: int = 20) -> None:
        for jid, ticks in targets.items():
            self.move_joint(jid, ticks, speed=speed, accel=accel)

    def move_smooth(self, targets: dict[int, int], duration: float = 1.5, hz: int = 50) -> None:
        """Smooth minimum-jerk trajectory for a single arm."""
        start = self.read_positions()
        self.configure_streaming()
        steps = max(1, int(duration * hz))
        dt = 1.0 / hz
        for step in range(1, steps + 1):
            t0 = time.monotonic()
            s = min_jerk(step / steps)
            cmd = {jid: start[jid] + s * (targets[jid] - start[jid]) for jid in targets}
            self.sync_write_positions(cmd)
            time.sleep(max(0.0, dt - (time.monotonic() - t0)))

    def close(self) -> None:
        self.set_torque(False)
        self._port.closePort()


class AmazingHand:
    """Controller for an 8-DOF AmazingHand (SCS0009 servos)."""

    def __init__(
        self,
        port: str,
        servo_ids=(1, 2, 3, 4, 5, 6, 7, 8),
        middle_pos_deg=(0, 0, 0, 0, 0, 0, 0, 0),
        side: str = "right",
        baudrate: int = 1000000,
    ):
        self.servo_ids = list(servo_ids)
        self.middle_pos_deg = list(middle_pos_deg)
        self.side = side
        self._ctrl = Scs0009PyController(serial_port=port, baudrate=baudrate, timeout=0.5)

    def set_torque(self, enable: bool) -> None:
        self._ctrl.write_torque_enable(self.servo_ids[0], 1 if enable else 2)

    def read_positions_rad(self) -> dict[int, float]:
        return {
            sid: float(np.asarray(self._ctrl.read_present_position(sid)).item())
            for sid in self.servo_ids
        }

    def move_finger(self, finger_idx: int, angle1_deg: float, angle2_deg: float, speed: int = 7) -> None:
        """finger_idx: 0=Index, 1=Middle, 2=Ring, 3=Thumb."""
        i1, i2 = finger_idx * 2, finger_idx * 2 + 1
        id1, id2 = self.servo_ids[i1], self.servo_ids[i2]
        self._ctrl.write_goal_speed(id1, speed)
        time.sleep(0.0002)
        self._ctrl.write_goal_speed(id2, speed)
        time.sleep(0.0002)
        self._ctrl.write_goal_position(id1, np.deg2rad(self.middle_pos_deg[i1] + angle1_deg))
        self._ctrl.write_goal_position(id2, np.deg2rad(self.middle_pos_deg[i2] + angle2_deg))
        time.sleep(0.005)

    def set_pose(self, fingers: list[tuple[float, float]], speed: int = 7) -> None:
        """fingers: 4 (angle1, angle2) tuples for Index, Middle, Ring, Thumb."""
        for idx, (a1, a2) in enumerate(fingers):
            self.move_finger(idx, a1, a2, speed=speed)

    def open_hand(self, speed: int = 7) -> None:
        self.set_pose([(-35, 35)] * 4, speed=speed)

    def spread_hand(self, speed: int = 7) -> None:
        """Wide splayed fingers (great for jazz hands!)."""
        if self.side == "right":
            self.set_pose([(4, 90), (-32, 32), (-90, -4), (-90, -4)], speed=speed)
        else:
            self.set_pose([(-90, 0), (-32, 32), (-4, 90), (-4, 90)], speed=speed)

    def close_hand(self, speed: int = 3) -> None:
        self.move_finger(0, 90, -90, speed=speed)
        self.move_finger(1, 90, -90, speed=speed)
        self.move_finger(2, 90, -90, speed=speed)
        self.move_finger(3, 90, -90, speed=speed + 1)

    def point(self, speed: int = 7) -> None:
        self.set_pose([(-40, 40), (90, -90), (90, -90), (90, -90)], speed=speed)

    def victory(self, speed: int = 7) -> None:
        if self.side == "right":
            self.set_pose([(-15, 65), (-65, 15), (90, -90), (90, -90)], speed=speed)
        else:
            self.set_pose([(-65, 15), (-15, 65), (90, -90), (90, -90)], speed=speed)

    def perfect(self, speed: int = 7) -> None:
        if self.side == "right":
            self.set_pose([(50, -50), (0, 0), (-20, 20), (65, 12)], speed=speed)
        else:
            self.set_pose([(50, -50), (0, 0), (-20, 20), (-12, -65)], speed=speed)

    def count(self, n: int, speed: int = 7) -> None:
        """Show finger count 0..4 (0=fist, 1=index, 2=victory, 3=three, 4=spread)."""
        if n == 0:
            self.close_hand(speed=min(speed, 4))
        elif n == 1:
            self.point(speed=speed)
        elif n == 2:
            self.victory(speed=speed)
        elif n == 3:
            self.set_pose([(-35, 35), (-35, 35), (90, -90), (-35, 35)], speed=speed)
        else:
            self.spread_hand(speed=speed)

    def move_raw_rad(self, targets: dict[int, float], speed: int = 7) -> None:
        for sid, rad in targets.items():
            self._ctrl.write_goal_speed(sid, speed)
            time.sleep(0.0002)
            self._ctrl.write_goal_position(sid, rad)
            time.sleep(0.001)


DEFAULT_CONFIG_PATH = Path(__file__).resolve().parent / "config" / "robot.toml"


def load_config(path: str | Path = DEFAULT_CONFIG_PATH) -> dict:
    """Load hardware config from config/robot.toml."""
    return tomllib.loads(Path(path).read_text())


def load_side(side: str, cfg: dict | None = None) -> tuple[SO101Arm, AmazingHand]:
    """Instantiate (SO101Arm, AmazingHand) for 'right' or 'left'."""
    cfg = cfg if cfg is not None else load_config()
    arm_cfg = cfg[f"{side}_arm"]
    hand_cfg = cfg[f"{side}_hand"]
    arm = SO101Arm(arm_cfg["port"], arm_cfg["baudrate"], arm_cfg["joint_ids"])
    hand = AmazingHand(
        hand_cfg["port"],
        hand_cfg["servo_ids"],
        hand_cfg["middle_pos_deg"],
        side=side,
        baudrate=hand_cfg["baudrate"],
    )
    return arm, hand


def load_robot(cfg: dict | None = None) -> tuple[SO101Arm, AmazingHand, SO101Arm, AmazingHand]:
    """Instantiate (right_arm, right_hand, left_arm, left_hand)."""
    cfg = cfg if cfg is not None else load_config()
    r_arm, r_hand = load_side("right", cfg)
    l_arm, l_hand = load_side("left", cfg)
    return r_arm, r_hand, l_arm, l_hand
