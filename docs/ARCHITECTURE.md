# Implemented architecture

Updated: 2026-12-08

## Local controller flow

```text
HeldKeyboardListener / KeyboardQueue
  → CartesianController (target, workspace, gripper, hold / E-stop)
  → MujocoDlsIK (gripperframe Jacobian, damping, warm start)
  → JointCommand (position, velocity, and acceleration limits)
  → MujocoBackend or LerobotSO100Backend
  → measured RobotState → forward kinematics, error, CSV, and Viser
```

Shared types live in `contracts.py`. Input handling does not know about MuJoCo or LeRobot, and visualization does not decide motion. A different input source, such as XR or a policy, can reuse the same IK and safety layers.

The browser path is described separately in [Cube #001](CUBE_001.md): REST and WebSocket intents pass through session checks, a watchdog, and `SafetyGateway` before reaching a robot adapter.

## Layout

```text
r-link-node/
  pyproject.toml / uv.lock
  configs/
    teleop_so100.yaml             controller parameters
    so100_real.example.yaml       local LeRobot configuration template
  assets/
    scenes/teleop_scene.xml       floor, practice cube, and target mocap
    vendor/so101/                 MJCF, URDF, meshes, license, and hashes
  src/r_link/
    cli.py                        runtime loop and installed commands
    config.py                     YAML loading and validation
    contracts.py                  shared types
    input/keyboard.py             held key events and thread safe queue
    control/cartesian.py          target integration and safety states
    ik/dls_mujoco.py              forward kinematics, Jacobian, incremental IK
    safety/limits.py              JointCommand invariants
    backends/mujoco.py            physics and actuators
    backends/viser.py             optional browser mirror
    backends/lerobot_so100.py     physical follower with two guards
    recording/episode.py          per frame CSV recording
    cube/                         web node API, sessions, gateway, and adapters
  tests/                           configuration, control, IK, sim, CLI, and guards
```

## Numerical choices

- Hierarchical IK strictly prioritizes XYZ and projects orientation into the remaining null space of the five degree of freedom arm.
- The target stays in the base frame and a conservative configurable workspace. IK feasibility is checked before accepting an increment; an unreachable request does not move the last valid target.
- Damped least squares increases damping near singularities.
- Each solution is constrained by joint limits, conservative velocity limits, and acceleration limits.
- The gripper is independent of IK and represented internally in `[0, 1]`.
- E-stop and hold command the measured joint position. Rearming anchors the target at the current TCP and resets velocity history.

## Implemented stages

| Stage | Status | Evidence |
| --- | --- | --- |
| Assets and kinematics | Complete | Validator loads the arm joints, gripper, and TCP. |
| MuJoCo and keyboard | Complete | Viewer and scripted headless mode. |
| IK and limits | Implemented | Tests cover error, joint limits, and rate limits. |
| Viser and recording | Implemented | Browser mirror and CSV output. |
| LeRobot dataset export | Pending | The current CSV is diagnostic, not a canonical LeRobot dataset. |
| Physical SO-100 | Demonstrated on Cube #001 | [Remote operation video](https://r-link.site/demo.html); each new arm needs its own calibration. |

For another physical arm, verify joint signs, offsets, and ranges and the gripper range by read only inspection before allowing motion.
