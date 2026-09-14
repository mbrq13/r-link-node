"""Optional browser mirror for remote inspection over SSH."""

from __future__ import annotations

from pathlib import Path

import numpy as np

from r_link.config import PACKAGE_ROOT
from r_link.contracts import CartesianCommand, IKResult, RobotState


class ViserMirror:
    def __init__(self, *, port: int = 8080) -> None:
        try:
            import viser
            import yourdfpy
            from viser.extras import ViserUrdf
        except ImportError as exc:
            raise RuntimeError(
                "Viser support is not installed. Run: uv sync --extra viser"
            ) from exc

        urdf_path = PACKAGE_ROOT / "assets" / "vendor" / "so101" / "so101_new_calib.urdf"

        def resolve_mesh(fname: str) -> str:
            path = Path(fname)
            return str(path if path.is_absolute() else urdf_path.parent / path)

        self.server = viser.ViserServer(port=port)
        self.server.scene.add_grid("/ground", width=1.0, height=1.0, cell_size=0.05)
        urdf = yourdfpy.URDF.load(
            str(urdf_path),
            filename_handler=resolve_mesh,
            load_meshes=True,
            build_collision_scene_graph=False,
        )
        self.robot = ViserUrdf(self.server, urdf, root_node_name="/so100")
        self._urdf_joint_order = tuple(joint.name for joint in urdf.actuated_joints)
        expected_joints = {
            "shoulder_pan",
            "shoulder_lift",
            "elbow_flex",
            "wrist_flex",
            "wrist_roll",
            "gripper",
        }
        if set(self._urdf_joint_order) != expected_joints:
            raise ValueError(f"Unexpected SO-ARM URDF joint set: {self._urdf_joint_order}")
        self.target = self.server.scene.add_icosphere(
            "/teleop/target", radius=0.010, color=(255, 55, 40)
        )
        self.target_frame = self.server.scene.add_frame(
            "/teleop/target_orientation", axes_length=0.045, axes_radius=0.002
        )
        self.achieved = self.server.scene.add_icosphere(
            "/teleop/measured_tcp", radius=0.007, color=(50, 220, 120)
        )
        self.ik_solution = self.server.scene.add_icosphere(
            "/teleop/ik_solution", radius=0.008, color=(75, 145, 255)
        )
        self.rejected = self.server.scene.add_icosphere(
            "/teleop/rejected", radius=0.012, color=(255, 165, 15), visible=False
        )
        self.ik_error = self.server.gui.add_text("IK target error", "0.0 mm", disabled=True)
        self.tracking_error = self.server.gui.add_text(
            "Physical tracking error", "0.0 mm", disabled=True
        )
        self.orientation_error = self.server.gui.add_text(
            "Orientation error", "0.0 deg", disabled=True
        )
        self.limit = self.server.gui.add_text("Kinematic limit", "-", disabled=True)
        self.mode = self.server.gui.add_text("Control", "ARMED", disabled=True)
        self._gripper_lower = -0.17453297762778586
        self._gripper_upper = 1.7453291995659765

    def update(
        self,
        state: RobotState,
        command: CartesianCommand,
        ik_result: IKResult,
        *,
        rejected: bool = False,
        attempted_position: np.ndarray | None = None,
        limit_label: str = "",
    ) -> None:
        gripper_q = self._gripper_lower + state.gripper_opening * (
            self._gripper_upper - self._gripper_lower
        )
        values = dict(
            zip(
                ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"),
                state.q,
                strict=True,
            )
        )
        values["gripper"] = gripper_q
        self.robot.update_cfg(np.asarray([values[name] for name in self._urdf_joint_order]))
        self.target.position = tuple(command.target_position)
        self.target_frame.position = tuple(command.target_position)
        self.target_frame.wxyz = tuple(command.target_orientation_xyzw[[3, 0, 1, 2]])
        self.achieved.position = tuple(state.tcp_pose7[:3])
        self.ik_solution.position = tuple(ik_result.achieved_position)
        self.ik_error.value = f"{ik_result.error_m * 1000:.1f} mm"
        self.tracking_error.value = (
            f"{np.linalg.norm(command.target_position - state.tcp_pose7[:3]) * 1000:.1f} mm"
        )
        self.orientation_error.value = f"{np.rad2deg(ik_result.orientation_error_rad):.1f} deg"
        self.rejected.visible = rejected
        if rejected and attempted_position is not None:
            self.rejected.position = tuple(attempted_position)
        self.limit.value = limit_label or "-"
        if command.emergency_stop:
            self.mode.value = "E-STOP"
        elif not command.armed:
            self.mode.value = "HOLD"
        elif command.precision_mode:
            self.mode.value = "ARMED · PRECISION"
        else:
            self.mode.value = "ARMED"

    def close(self) -> None:
        stop = getattr(self.server, "stop", None)
        if callable(stop):
            stop()
