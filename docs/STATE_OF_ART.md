# Technical references for R//LINK

This note records the design references used for the local Cartesian controller. It describes design choices, not claims that every cited system is integrated into R//LINK.

## Control principle

A teleoperation controller should turn operator intent into an end effector target, enforce limits and continuity, then solve IK and send joint targets. The SO-100 has five arm degrees of freedom plus a gripper. TCP position is the primary target; orientation must receive lower priority. Requiring an arbitrary six degree of freedom pose on every frame would create unreachable requests or discontinuities.

## References

| Reference | Relevant idea | R//LINK application |
| --- | --- | --- |
| [UMI](https://arxiv.org/abs/2402.10329) | Separate relative end effector trajectories from joint realization and account for latency. | Keyboard input produces TCP deltas. Future XR, HandUMI, or policy inputs can reuse the same contract. Episodes include timestamps. |
| [OpenTeach](https://arxiv.org/abs/2403.07870) | Low latency immersive teleoperation, visual feedback, and a portable interface across robots. | Keyboard input is the simple first interface; Viser and cameras provide feedback before XR. |
| [LeRobot SO-100/101](https://huggingface.co/docs/lerobot/en/so100) | Established calibration, Feetech bus, and follower operation. | Preserve LeRobot naming and calibration while applying Cartesian bounds, finite steps, and warm starts. |
| [RoboCasa](https://robocasa.ai/docs/build/html/introduction/basic_usage.html) | Keyboard teleoperation in MuJoCo provides a stable way to test tasks. | Validate controls before adding remote access and physical hardware. |
| [MuJoCo Python](https://mujoco.readthedocs.io/en/stable/python.html) | The passive viewer lets the process own physics and handle keyboard callbacks. | MuJoCo supplies state, physics, contacts, and actuator simulation. |
| [Viser](https://viser.studio/main/) | A browser based 3D scene and GUI for inspection. | Inspect URDF, target, end effector, and error; Viser does not replace MuJoCo. |

## Product direction

[PrismaX](https://www.prismax.ai/) presents a human operation layer for robotics data. Its linked whitepaper did not expose verifiable text to the original crawler, so no unverified technical details are attributed to it here. The relevant product direction is observable human operation, traceable runs, and useful data. A minimal local R//LINK sequence is:

```text
operator → supervised teleop → simulation or robot → timestamped episode
         → safety and error metrics → future LeRobot exporter
```

The current project works with one operated arm. A multi operator platform, marketplace, and remote orchestration remain future work.

## HandUMI implementation ideas

`handumi-sw` demonstrates useful separations without serving as a coupled dependency:

- `src/handumi/teleop/core.py`: `TeleopController` keeps anchoring, previous joint state, and Cartesian targets separate from input and backend code.
- `src/handumi/teleop/dls.py`: incremental damped least squares handles singularities, joint limits, lower orientation weight, and per joint speed limits.
- `src/handumi/teleop/motion.py` and `trajectory.py`: a fixed rate IK producer, interpolated output, and safe hold when samples arrive late.
- `src/handumi/teleop/physical.py` and `real/`: a hardware adapter pattern. SO-100 uses Feetech and LeRobot rather than CAN, PiPER, or OpenArm.

`handumi-IK` also supports recording absolute TCP poses, deriving relative policy actions, then reconstructing absolute targets for execution with the current measured state as the IK warm start.
