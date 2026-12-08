# Physical profile: Cube #001 (`soarm-001`)

This directory identifies **one specific SO-ARM**. Its motors use a Feetech bus at 1,000,000 baud with IDs `1, 2, 3, 4, 5, 6`, as verified during assembly on 2026-09-13.

## Calibration artifact

Successful LeRobot calibration generates:

```text
lerobot/soarm-001.json
```

This file contains homing offsets and per motor settings for this arm. Commit it only after confirming that it belongs to this physical chain and logical ID. Do not copy it to another SO-100/101.

R//LINK does not infer its safe motion envelope from that JSON. Measure and review the safe ranges separately in `configs/cube/so100_calibration.yaml` before enabling physical movement.

`mujoco_mapping.yaml` converts this arm's calibrated angles to the MJCF model's mechanical zero. It was checked by read only visual comparison. It is not a set of physical safe limits and does not authorize movement.
