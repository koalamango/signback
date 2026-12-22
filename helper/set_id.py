import argparse
import time
from scservo_sdk import PortHandler, PacketHandler, COMM_SUCCESS

parser = argparse.ArgumentParser()
parser.add_argument("--port", required=True, help="e.g. /dev/tty.usbmodemXXXXXXXX")
parser.add_argument("--old-id", type=int, default=1, help="Current servo ID (default: 1)")
parser.add_argument("--new-id", type=int, required=True, help="Target servo ID")
args = parser.parse_args()

port = PortHandler(args.port)
packet = PacketHandler(0)  # SCS protocol 0 for SCS0009

if not port.openPort() or not port.setBaudRate(1000000):
    raise SystemExit(f"Could not open {args.port} at 1000000 baud")

# Unlock EEPROM (register 48 or 55 depending on firmware)
for lock_addr in (48, 55):
    res, err = packet.write1ByteTxRx(port, args.old_id, lock_addr, 0)
    if res == COMM_SUCCESS and err == 0:
        break

# Write new ID to register 5
packet.write1ByteTxRx(port, args.old_id, 5, args.new_id)
time.sleep(0.2)

# Verify by pinging the new ID
_, res, err = packet.ping(port, args.new_id)
if res == COMM_SUCCESS and err == 0:
    print(f"OK: Servo ID changed {args.old_id} -> {args.new_id}")
else:
    print(f"FAILED: Servo did not respond at ID {args.new_id}")

port.closePort()