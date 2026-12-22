# ASL Signback

Two robotic arms and two dexterous hands that perform American Sign Language (ASL) phrases, gestures, and bimanual choreographies. Built with two **SO-ARM 101** arms and two **AmazingHand** hands.

![ASL Signback demo](assets/asl_signback.gif)

## Roadmap

- **Phase 1:** Code-sequenced ASL phrases and bimanual choreographies
- **Phase 2:** Autonomous signback — speech/text input → LLM short reply → safety-checked signing

## Hardware

- **2× SO-ARM 101**: 5× STS3215 (1/345) servos per arm
- **2× AmazingHand**: 8× SCS0009 servos per hand

Power each servo driver board and connect its USB cable, then find your serial ports (e.g., `ls /dev/tty.usb*` or `ls /dev/ttyACM*`).

## Setup

Requires Python 3.11+.

```bash
cd signback
python -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
cp config/robot.toml.example config/robot.toml
```

Fill in your USB ports in `config/robot.toml`.

## Configure Servo IDs

Connect **one servo at a time** (new STS3215 and SCS0009 servos default to ID `1`).

- **SO-ARM 101 (each arm):** `1–5` (`helper/set_id_so101.py`)
- **AmazingHand (see `assets/Both_Hands-IDs.jpg`):**
  - Right hand: Index `1,2` · Middle `3,4` · Ring `5,6` · Thumb `7,8`
  - Left hand: Index `15,16` · Middle `13,14` · Ring `11,12` · Thumb `17,18`
  - *(Single hand standalone: `1–8`)*

```bash
python helper/set_id.py --port /dev/tty.usbmodemXXXXXXXX --new-id 11
python helper/set_id_so101.py --port /dev/tty.usbmodemXXXXXXXX --new-id 2
```

Pass `--old-id <id>` if the servo isn't currently at ID `1`.

## Calibration

1. Tune each finger's neutral angle with `helper/AmazingHand_Hand_FingerMiddlePos.py` (or `helper/AmazingHand_Left_FingerMiddlePos.py`) and save the 8 values into `middle_pos_deg` in `config/robot.toml`.
2. Save your resting pose in `config/rest_pose.json`:
   ```bash
   python examples/reset_to_rest.py --save   # save current pose
   python examples/reset_to_rest.py          # return to saved pose
   ```

## Run

```bash
python examples/asl_christmas_finale.py
```

More sequences live in `examples/`.
