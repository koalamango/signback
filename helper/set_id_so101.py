import argparse
import time
from scservo_sdk import PortHandler, PacketHandler, COMM_SUCCESS

JOINTS = [
    (1, "shoulder_pan (base)"),
    (2, "shoulder_lift"),
    (3, "elbow_flex"),
    (4, "wrist_flex"),
    (5, "wrist_roll (wrist)"),
]


BAUDRATES = [1000000, 500000, 250000, 128000, 115200, 76800, 57600, 38400]


def find_single_motor(port, pkt):
    """Find (baudrate, id) of the single connected STS3215 motor."""
    for baud in BAUDRATES:
        port.setBaudRate(baud)
        for candidate in range(1, 21):
            _, res, err = pkt.ping(port, candidate)
            if res == COMM_SUCCESS and err == 0:
                return baud, candidate
    return None, None


def scan_all(port, pkt):
    found = []
    for candidate in range(1, 21):
        _, res, err = pkt.ping(port, candidate)
        if res == COMM_SUCCESS and err == 0:
            found.append(candidate)
    return found


def main():
    parser = argparse.ArgumentParser(description="Interactive ID setup for 5-DOF SO-ARM 101 (no gripper)")
    parser.add_argument("--port", required=True, help="Serial port, e.g. /dev/tty.usbmodemXXXXXXXX")
    parser.add_argument("--scan", action="store_true", help="Only scan and print connected servo IDs")
    args = parser.parse_args()

    port = PortHandler(args.port)
    pkt = PacketHandler(0)  # STS3215 protocol

    if not port.openPort() or not port.setBaudRate(1000000):
        raise SystemExit(f"Could not open {args.port} at 1000000 baud")

    try:
        if args.scan:
            print("Found servo IDs:", scan_all(port, pkt))
            return

        print("SO-ARM 101 (5-DOF, no gripper) Servo ID Setup")
        print("Make sure ALL motors are unplugged before starting.\n")

        for target_id, joint_name in JOINTS:
            input(f"Plug in ONLY [{joint_name}] -> target ID {target_id}, then press Enter...")

            baud, old_id = find_single_motor(port, pkt)
            if old_id is None:
                print("  ERROR: No motor detected (check 5V-7.4V power & cable). Skipping.\n")
                continue

            # Disable torque (40=0), unlock EEPROM (55=0)
            pkt.write1ByteTxRx(port, old_id, 40, 0)
            pkt.write1ByteTxRx(port, old_id, 55, 0)

            # Set Baud_Rate = 1000000 (reg 6 = 0) and Return_Delay_Time = 0 (reg 7 = 0)
            pkt.write1ByteTxRx(port, old_id, 6, 0)
            pkt.write1ByteTxRx(port, old_id, 7, 0)

            # Write new ID (reg 5) if needed, then re-lock EEPROM (55=1)
            if old_id != target_id:
                pkt.write1ByteTxRx(port, old_id, 5, target_id)
                time.sleep(0.1)

            port.setBaudRate(1000000)
            pkt.write1ByteTxRx(port, target_id, 55, 1)
            time.sleep(0.1)

            _, res, err = pkt.ping(port, target_id)
            if res == COMM_SUCCESS and err == 0:
                print(f"  OK: {joint_name} ready at ID {target_id} (was ID {old_id}, {baud} baud -> 1000000 baud)\n")
            else:
                print(f"  FAILED: Motor did not respond at ID {target_id}\n")

        port.setBaudRate(1000000)

        input("Now daisy-chain ALL 5 motors onto the board and press Enter to verify...")
        found = scan_all(port, pkt)
        print("Found servo IDs:", found)
        if found == [1, 2, 3, 4, 5]:
            print("All 5 SO-ARM 101 motors are ready!")
        else:
            print("Expected [1, 2, 3, 4, 5] — check any missing/duplicate IDs.")
    finally:
        port.closePort()


if __name__ == "__main__":
    main()
