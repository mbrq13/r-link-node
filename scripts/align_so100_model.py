"""Visually align the MuJoCo model to a read-only SO-100 observation.

The script never opens the serial port and cannot move the physical arm. Move
the browser sliders until the 3D model matches the stationary physical arm,
then click ``Save mapping candidate``. The saved candidate can be reviewed
before it is applied to the local real-hardware configuration.
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
import yaml

from r_link.backends.lerobot_so100 import _joint_mapping_from_config
from r_link.config import PACKAGE_ROOT, load_config


def parser() -> argparse.ArgumentParser:
    result = argparse.ArgumentParser(description=__doc__)
    result.add_argument(
        "--snapshot",
        type=Path,
        default=Path("outputs/soarm-001-observation.json"),
        help="Snapshot produced by inspect_so100_state.py --write-snapshot.",
    )
    result.add_argument(
        "--real-config",
        type=Path,
        default=Path("configs/so100_real.yaml"),
        help="Local configuration used to obtain the current joint signs.",
    )
    result.add_argument(
        "--candidate-output",
        type=Path,
        default=Path("outputs/soarm-001-mapping-candidate.yaml"),
        help="Where to save the reviewed mapping proposal after a button click.",
    )
    result.add_argument("--port", type=int, default=8081, help="Local Viser HTTP port.")
    return result


def _load_mapping_inputs(
    snapshot_path: Path, real_config_path: Path, joint_names: tuple[str, ...]
) -> tuple[dict[str, Any], np.ndarray]:
    snapshot = json.loads(snapshot_path.read_text(encoding="utf-8"))
    degrees = snapshot.get("calibrated_degrees")
    if not isinstance(degrees, dict):
        raise TypeError("snapshot is missing calibrated_degrees")
    try:
        observed_deg = np.asarray([float(degrees[name]) for name in joint_names], dtype=float)
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError("snapshot lacks a valid calibrated angle for every arm joint") from exc
    raw = yaml.safe_load(real_config_path.read_text(encoding="utf-8"))
    if not isinstance(raw, dict):
        raise TypeError("real configuration must be a YAML mapping")
    return raw, observed_deg


def main(argv: list[str] | None = None) -> int:
    args = parser().parse_args(argv)
    snapshot_path = args.snapshot.expanduser().resolve()
    real_config_path = args.real_config.expanduser().resolve()
    candidate_path = args.candidate_output.expanduser().resolve()
    if not snapshot_path.is_file():
        raise SystemExit(
            "Missing observation snapshot. First run:\n"
            "  uv run --extra real python scripts/inspect_so100_state.py "
            "--write-snapshot outputs/soarm-001-observation.json"
        )
    if not real_config_path.is_file():
        raise SystemExit(f"Missing real configuration: {real_config_path}")

    try:
        import viser
        import yourdfpy
        from viser.extras import ViserUrdf
    except ImportError as exc:
        raise SystemExit("Install visual alignment support with: uv sync --extra viser") from exc

    app_config = load_config()
    joint_names = app_config.robot.arm_joints
    raw_config, observed_deg = _load_mapping_inputs(snapshot_path, real_config_path, joint_names)
    signs, _ = _joint_mapping_from_config(
        raw_config, real_config_path, joint_count=len(joint_names)
    )

    model = mujoco.MjModel.from_xml_path(str(app_config.robot.scene))
    joint_ranges_deg = np.rad2deg(
        np.asarray([model.jnt_range[int(model.joint(name).id)] for name in joint_names])
    )
    gripper_range_deg = np.rad2deg(
        model.jnt_range[int(model.joint(app_config.robot.gripper_joint).id)]
    )
    urdf_path = PACKAGE_ROOT / "assets" / "vendor" / "so101" / "so101_new_calib.urdf"

    def resolve_mesh(fname: str) -> str:
        path = Path(fname)
        return str(path if path.is_absolute() else urdf_path.parent / path)

    server = viser.ViserServer(port=args.port)
    server.scene.add_grid("/ground", width=1.0, height=1.0, cell_size=0.05)
    urdf = yourdfpy.URDF.load(
        str(urdf_path),
        filename_handler=resolve_mesh,
        load_meshes=True,
        build_collision_scene_graph=False,
    )
    robot = ViserUrdf(server, urdf, root_node_name="/soarm-model")
    urdf_joint_order = tuple(joint.name for joint in urdf.actuated_joints)
    expected_joints = {*joint_names, app_config.robot.gripper_joint}
    if set(urdf_joint_order) != expected_joints:
        raise SystemExit(f"Unexpected SO-ARM URDF joint set: {urdf_joint_order}")
    server.gui.add_markdown(
        "### Alineación visual segura\n"
        "Este panel mueve **solamente el modelo 3D**. No hay conexión serial ni comandos al brazo. "
        "Alinea el modelo con la postura física inmóvil y guarda una propuesta para revisión."
    )
    server.gui.add_text("Snapshot", str(snapshot_path.name), disabled=True)
    server.gui.add_text(
        "Physical read (deg)", ", ".join(f"{value:.1f}" for value in observed_deg), disabled=True
    )

    sliders = []
    with server.gui.add_folder("Model joints (degrees)"):
        for name, limits in zip(joint_names, joint_ranges_deg, strict=True):
            sliders.append(
                server.gui.add_slider(
                    name,
                    min=float(limits[0]),
                    max=float(limits[1]),
                    step=0.25,
                    initial_value=0.0,
                )
            )
        gripper = server.gui.add_slider(
            "gripper (model degrees)",
            min=float(gripper_range_deg[0]),
            max=float(gripper_range_deg[1]),
            step=0.25,
            initial_value=float(gripper_range_deg[0]),
        )

    model_text = server.gui.add_text(
        "Selected model q (deg)", "0.0, 0.0, 0.0, 0.0, 0.0", disabled=True
    )
    status_text = server.gui.add_text("Candidate status", "Not saved", disabled=True)
    reset = server.gui.add_button("Reset model to zero")
    save = server.gui.add_button("Save mapping candidate", color="green")

    def update_model() -> None:
        q_deg = np.asarray([float(handle.value) for handle in sliders], dtype=float)
        values = dict(zip(joint_names, np.deg2rad(q_deg), strict=True))
        values[app_config.robot.gripper_joint] = np.deg2rad(float(gripper.value))
        robot.update_cfg(np.asarray([values[name] for name in urdf_joint_order]))
        model_text.value = ", ".join(f"{value:.2f}" for value in q_deg)

    for handle in sliders:
        handle.on_update(lambda _: update_model())
    gripper.on_update(lambda _: update_model())

    @reset.on_click
    def _reset(_: object) -> None:
        for handle in sliders:
            handle.value = 0.0
        gripper.value = float(gripper_range_deg[0])
        update_model()

    @save.on_click
    def _save(_: object) -> None:
        reference_deg = np.asarray([float(handle.value) for handle in sliders], dtype=float)
        candidate = {
            "schema_version": 1,
            "robot_id": str(raw_config.get("robot_id", "soarm-001")),
            "source_snapshot": str(snapshot_path),
            "joint_names": list(joint_names),
            "joint_signs": [int(value) for value in signs],
            "observed_calibrated_deg": [float(value) for value in observed_deg],
            "model_reference_deg": [float(value) for value in reference_deg],
            "joint_offsets_deg": [float(value) for value in (reference_deg - signs * observed_deg)],
            "status": "visual_candidate_requires_read_only_verification",
        }
        candidate_path.parent.mkdir(parents=True, exist_ok=True)
        candidate_path.write_text(yaml.safe_dump(candidate, sort_keys=False), encoding="utf-8")
        status_text.value = f"Saved candidate: {candidate_path.name}"
        print("Saved visual mapping candidate:")
        print(yaml.safe_dump(candidate, sort_keys=False))

    update_model()
    print(f"Visual alignment available at http://127.0.0.1:{args.port}")
    print("Close with Ctrl-C. This process never opens /dev/ttyACM0.")
    try:
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        server.stop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
