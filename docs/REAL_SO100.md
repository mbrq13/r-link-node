# Bring up a physical SO-100 safely

The physical backend has been demonstrated on Cube #001. Each additional arm needs its own verified calibration, joint conventions, workspace, and physical stop before enabling motion.

## Preparation

1. Install the physical dependencies with `uv sync --extra real --extra dev`.
2. Assign isolated servo IDs and baud rates using the wrapper for the official LeRobot setup tool: [SO-100 servo IDs](SERVO_IDS_SO100.md).
3. Create the local configuration: `cp configs/so100_real.example.yaml configs/so100_real.yaml`.
4. After verifying all six IDs, calibrate the follower with LeRobot. For Cube #001, store the result in the arm specific profile rather than a global cache:

   ```bash
   uv run --extra real lerobot-calibrate \
     --robot.type=so100_follower \
     --robot.port=/dev/ttyACM0 \
     --robot.id=soarm-001 \
     --robot.calibration_dir=configs/robots/soarm-001/lerobot
   ```

   The assistant disables torque and requests two manual poses. Do not force an axis against its stops or move the arm while the result is being written. Review `configs/robots/soarm-001/lerobot/soarm-001.json` before committing it, and only use it for this arm.
5. Confirm port, ID, signs, and offsets. With torque off, compare each reading with the pose shown by MuJoCo.
6. Provide a physical emergency stop, clear the workspace, and begin without an object.

## Versioned hardware profile

`configs/robots/soarm-001/` identifies Cube #001. LeRobot calibration under `lerobot/` belongs to that logical arm. Safe teleoperation ranges live separately in `configs/cube/so100_calibration.yaml`, because they require checking physical stops and collisions on the assembled robot. One file cannot replace the other.

## Read only inspection

Before enabling the physical backend, compare readings with the physical arm:

```bash
uv run --extra real python scripts/inspect_so100_state.py
```

This tool opens the bus, pings motors, and reads `Present_Position` using the profile calibration. It does not call `SO100Follower.connect()`, change torque, write registers, or send targets. It shows joint angles interpreted through `joint_signs` and `joint_offsets_deg`, plus the inferred TCP.

Add `--viewer` for visual comparison without commanding motion. The MuJoCo window mirrors physical readings; close it to release the serial port:

```bash
uv run --extra real python scripts/inspect_so100_state.py --viewer
```

## Align mechanical zero with the model

LeRobot calibration stores encoder values, ranges, and homing; it cannot know the horn mounting orientation. Keep the SO-ARM still and capture a read only observation:

```bash
uv run --extra real python scripts/inspect_so100_state.py \
  --write-snapshot outputs/soarm-001-observation.json
```

Open the visual alignment tool:

```bash
uv run --extra viser python scripts/align_so100_model.py
```

At `http://127.0.0.1:8081`, move the **model** sliders until its pose matches the physical arm and click **Save mapping candidate**. This writes a YAML file under `outputs/`; it does not modify the robot or `configs/so100_real.yaml`. Review and verify the candidate with the read only tool before applying offsets to the local profile.

## Deliberate enablement

In a reviewed copy of `teleop_so100.yaml`, set:

```yaml
safety:
  real_backend_enabled: true
```

Then supply the second enable flag:

```bash
uv run r-link-teleop \
  --backend real \
  --real-config configs/so100_real.yaml \
  --config configs/teleop_so100_real.yaml \
  --enable-real \
  --headless
```

The physical backend starts unarmed. Press `N` only when measured state and computed TCP agree. `Esc` latches a logical hold but does not replace the physical emergency stop.

`teleop_so100_real.yaml` requests an effective initial joint target for STS3215 servos, whose deadband may ignore tiny commands. The driver still keeps a measured 5° per servo horizon, URDF limits, workspace checks, encoder verification, and initialization of the current goal before enabling torque. A temporary file generated under `outputs/` is only for single joint commissioning; do not use it for regular operation.

## First physical movement: single joint commissioning

Before full physical range measurements, the only permitted direction test uses a temporary ±0.25° envelope around the current reading. Capture a fresh snapshot immediately before generating it:

```bash
uv run --extra real python scripts/inspect_so100_state.py \
  --write-snapshot outputs/soarm-001-observation.json
uv run python scripts/prepare_so100_commissioning.py
```

The second command does not open the port or move the arm. It writes a temporary profile and configuration under `outputs/` and prints the one allowed start command. With physical power cutoff or E-stop accessible, press `+` or `-` once on one joint, then **STOP**. Do not run home, gripper, code, or Cartesian teleoperation in this mode. Regenerate the snapshot and profile before checking another joint.

## Acceptance criteria

- Measured and displayed joints agree in sign and zero.
- Gripper `0` and `1` match closed and open without excessive force.
- One precision step moves the TCP approximately 1 mm.
- Losing the terminal does not leave persistent velocity.
- No command exceeds joint limits, 0.35 rad/s, or 2 rad/s².
- A complete CSV of the test is recorded.
