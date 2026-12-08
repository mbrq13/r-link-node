# Safe SO-100 servo ID assignment

New Feetech STS3215 servos often arrive with ID `1`. Never connect two unconfigured servos to the same bus during ID assignment: both would answer to the same ID, and an EEPROM write could affect both.

The SO-100 follower uses these IDs:

| ID | Motor |
| ---: | --- |
| 1 | `shoulder_pan` |
| 2 | `shoulder_lift` |
| 3 | `elbow_flex` |
| 4 | `wrist_flex` |
| 5 | `wrist_roll` |
| 6 | `gripper` |

The local wrapper calls LeRobot's official interactive setup tool to set each servo ID and baud rate. It does not implement a separate bus protocol or guess the configuration.

## Before writing

1. Keep the arm unassembled or the motors isolated.
2. Connect the Feetech USB adapter and 12 V supply, then find the port:

   ```bash
   uv run --extra real lerobot-find-port
   ```

3. Connect **one** STS3215 to the adapter, without a servo chain.
4. Turn off the supply whenever changing a servo cable.

## Assignment

Review the plan first; this command does not write to hardware:

```bash
cd r-link-node
uv run --extra real python scripts/setup_so100_motor_ids.py --port /dev/ttyACM0
```

When the port and wiring are correct, run:

```bash
uv run --extra real python scripts/setup_so100_motor_ids.py \
  --port /dev/ttyACM0 \
  --execute \
  --i-understand-one-servo-only
```

LeRobot requests the motors in this order: `gripper` (6), `wrist_roll` (5), `wrist_flex` (4), `elbow_flex` (3), `shoulder_lift` (2), then `shoulder_pan` (1). Leave only the requested motor connected, restore power, and only then press Enter. Once finished, assemble the chain from `shoulder_pan` to the gripper and connect `shoulder_pan` to the adapter.

## Read only verification

With the assembled chain powered, this scanner pings the bus without writing EEPROM. It should report IDs `1, 2, 3, 4, 5, 6` at 1,000,000 baud:

```bash
uv run --extra real python scripts/scan_so100_motor_ids.py \
  --port /dev/ttyACM0 \
  --expect-so100
```

To check one isolated servo, connect only that servo and run the same command without `--expect-so100`. The bus reports which IDs respond; it cannot identify which physical part each ID represents. Assign and label that mapping before assembly.

Then calibrate zeros and ranges with LeRobot before enabling the physical R//LINK backend. See the official [SO-100 setup guide](https://huggingface.co/docs/lerobot/so100).
