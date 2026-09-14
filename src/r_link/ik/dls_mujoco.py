"""Position-priority damped least-squares IK using MuJoCo Jacobians."""

from __future__ import annotations

import mujoco
import numpy as np

from r_link.config import AppConfig
from r_link.contracts import IKResult, TargetAssessment
from r_link.geometry import normalize_quaternion, quaternion_error_rotvec
from r_link.safety.limits import validate_joint_command


class MujocoDlsIK:
    def __init__(self, config: AppConfig, *, max_iterations: int = 60) -> None:
        self.config = config
        self.model = mujoco.MjModel.from_xml_path(str(config.robot.scene))
        self.data = mujoco.MjData(self.model)
        self.max_iterations = int(max_iterations)
        self.qpos_adr = np.array(
            [int(self.model.joint(name).qposadr[0]) for name in config.robot.arm_joints], dtype=int
        )
        self.dof_adr = np.array(
            [int(self.model.joint(name).dofadr[0]) for name in config.robot.arm_joints], dtype=int
        )
        self.joint_ids = np.array(
            [int(self.model.joint(name).id) for name in config.robot.arm_joints], dtype=int
        )
        self.lower = self.model.jnt_range[self.joint_ids, 0].copy()
        self.upper = self.model.jnt_range[self.joint_ids, 1].copy()
        self.velocity_limits = config.robot.joint_velocity_limits_rad_s.copy()
        self.acceleration_limits = config.robot.joint_acceleration_limits_rad_s2.copy()
        self._previous_command_velocity = np.zeros_like(self.velocity_limits)
        self.site_id = mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_SITE, config.robot.tcp_site
        )
        if self.site_id < 0:
            raise ValueError(f"IK TCP site not found: {config.robot.tcp_site}")
        self._jacp = np.zeros((3, self.model.nv), dtype=np.float64)
        self._jacr = np.zeros((3, self.model.nv), dtype=np.float64)

    def forward_pose(self, q: np.ndarray) -> np.ndarray:
        q = np.asarray(q, dtype=np.float64)
        self.data.qpos[self.qpos_adr] = q
        mujoco.mj_forward(self.model, self.data)
        quaternion_wxyz = np.empty(4, dtype=np.float64)
        mujoco.mju_mat2Quat(quaternion_wxyz, self.data.site_xmat[self.site_id])
        return np.concatenate(
            (self.data.site_xpos[self.site_id].copy(), quaternion_wxyz[[1, 2, 3, 0]])
        )

    def forward_position(self, q: np.ndarray) -> np.ndarray:
        return self.forward_pose(q)[:3]

    def path_contacts(self, q_start: np.ndarray, q_goal: np.ndarray, *, samples: int = 25) -> set[tuple[str, str]]:
        """Return model contacts along a joint-linear path, excluding the resting demo cube."""

        start = np.asarray(q_start, dtype=np.float64)
        goal = np.asarray(q_goal, dtype=np.float64)
        if start.shape != self.lower.shape or goal.shape != self.lower.shape:
            raise ValueError("path joints must match the arm")
        contacts: set[tuple[str, str]] = set()
        for fraction in np.linspace(0.0, 1.0, max(2, int(samples))):
            self.forward_pose(start + fraction * (goal - start))
            for index in range(self.data.ncon):
                contact = self.data.contact[index]
                first = mujoco.mj_id2name(
                    self.model,
                    mujoco.mjtObj.mjOBJ_BODY,
                    int(self.model.geom_bodyid[int(contact.geom1)]),
                )
                second = mujoco.mj_id2name(
                    self.model,
                    mujoco.mjtObj.mjOBJ_BODY,
                    int(self.model.geom_bodyid[int(contact.geom2)]),
                )
                pair = tuple(sorted((first or "world", second or "world")))
                # The free cube is a simulation-only teaching prop; the
                # physical cell supplies its own observed workspace objects.
                if "practice_cube" in pair:
                    continue
                contacts.add(pair)
        return contacts

    def _pose_and_jacobian(
        self, q: np.ndarray
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        pose = self.forward_pose(q)
        mujoco.mj_jacSite(self.model, self.data, self._jacp, self._jacr, self.site_id)
        return (
            pose[:3],
            pose[3:7],
            self._jacp[:, self.dof_adr].copy(),
            self._jacr[:, self.dof_adr].copy(),
        )

    @staticmethod
    def _damped_inverse(jacobian: np.ndarray, damping: float) -> np.ndarray:
        rows = jacobian.shape[0]
        return jacobian.T @ np.linalg.solve(
            jacobian @ jacobian.T + (damping**2) * np.eye(rows),
            np.eye(rows),
        )

    def _solve_unbounded(
        self,
        q_current: np.ndarray,
        target_position: np.ndarray,
        target_orientation_xyzw: np.ndarray,
        *,
        enforce_orientation: bool,
    ) -> tuple[np.ndarray, int, float, float, float]:
        q = np.clip(np.asarray(q_current, dtype=np.float64), self.lower, self.upper).copy()
        target_position = np.asarray(target_position, dtype=np.float64).reshape(3)
        target_orientation = normalize_quaternion(target_orientation_xyzw)
        sigma_min = 0.0
        iterations = 0

        for iterations in range(1, self.max_iterations + 1):
            position, orientation, jacp, jacr = self._pose_and_jacobian(q)
            position_error = target_position - position
            orientation_error = quaternion_error_rotvec(target_orientation, orientation)
            position_norm = float(np.linalg.norm(position_error))
            orientation_norm = float(np.linalg.norm(orientation_error))
            if position_norm < 5e-4 and (
                not enforce_orientation or orientation_norm < np.deg2rad(0.75)
            ):
                break

            singular_values = np.linalg.svd(jacp, compute_uv=False)
            sigma_min = float(singular_values[-1])
            singularity = max(0.0, 1.0 - sigma_min / 0.05)
            damping = self.config.ik.damping + (self.config.ik.singularity_damping * singularity)

            # Strict position priority. A 5-DOF SO-100 cannot in general
            # satisfy arbitrary XYZ+orientation targets. During Cartesian
            # translation, orientation is intentionally free; it is imposed
            # only while the operator requests roll/pitch/yaw.
            position_inverse = self._damped_inverse(jacp, damping)
            delta_position = position_inverse @ (self.config.ik.position_weight * position_error)
            delta = delta_position
            if enforce_orientation:
                # Use an undamped projector here. A damped projector leaks the
                # secondary orientation task back into XYZ and can make a
                # perfectly reachable position look infeasible near singularities.
                position_pseudoinverse = np.linalg.pinv(jacp, rcond=1e-4)
                nullspace = np.eye(len(q)) - position_pseudoinverse @ jacp
                orientation_jacobian = jacr @ nullspace
                orientation_inverse = np.linalg.pinv(orientation_jacobian, rcond=1e-4)
                orientation_residual = orientation_error - jacr @ delta_position
                delta = delta_position + self.config.ik.orientation_weight * (
                    nullspace @ orientation_inverse @ orientation_residual
                )

            delta_norm = float(np.linalg.norm(delta))
            if delta_norm > 0.16:
                delta *= 0.16 / delta_norm
            candidate = np.clip(q + delta, self.lower, self.upper)
            if np.linalg.norm(candidate - q) < 1e-9:
                break
            q = candidate

        position, orientation, _, _ = self._pose_and_jacobian(q)
        position_error_m = float(np.linalg.norm(target_position - position))
        orientation_error_rad = float(
            np.linalg.norm(quaternion_error_rotvec(target_orientation, orientation))
        )
        return q, iterations, sigma_min, position_error_m, orientation_error_rad

    def assess_target(
        self,
        q_current: np.ndarray,
        target_position: np.ndarray,
        target_orientation_xyzw: np.ndarray,
        *,
        enforce_orientation: bool = True,
    ) -> TargetAssessment:
        q, iterations, _, position_error, orientation_error = self._solve_unbounded(
            q_current,
            target_position,
            target_orientation_xyzw,
            enforce_orientation=enforce_orientation,
        )
        return TargetAssessment(
            q_solution=q,
            position_error_m=position_error,
            orientation_error_rad=orientation_error,
            position_reachable=(position_error <= self.config.ik.reachability_position_tolerance_m),
            orientation_reachable=(not enforce_orientation)
            or (
                orientation_error
                <= np.deg2rad(self.config.ik.reachability_orientation_tolerance_deg)
            ),
            iterations=iterations,
        )

    def solve(
        self,
        q_current: np.ndarray,
        target_position: np.ndarray,
        target_orientation_xyzw: np.ndarray,
        dt_s: float,
        *,
        enforce_orientation: bool = True,
    ) -> IKResult:
        current = np.asarray(q_current, dtype=np.float64).copy()
        target = np.asarray(target_position, dtype=np.float64).reshape(3)
        orientation_target = normalize_quaternion(target_orientation_xyzw)
        if not np.all(np.isfinite(target)):
            raise ValueError("IK target must be finite")
        q, iterations, sigma_min, _, _ = self._solve_unbounded(
            current,
            target,
            orientation_target,
            enforce_orientation=enforce_orientation,
        )

        dt_s = max(float(dt_s), 1e-6)
        max_velocity = self.velocity_limits * self.config.ik.joint_speed_fraction_of_urdf_limit
        max_delta = max_velocity * dt_s
        q_limited = np.clip(q, current - max_delta, current + max_delta)
        q_limited = np.clip(q_limited, self.lower, self.upper)
        desired_velocity = np.clip((q_limited - current) / dt_s, -max_velocity, max_velocity)
        max_velocity_change = self.acceleration_limits * dt_s
        command_velocity = np.clip(
            desired_velocity,
            self._previous_command_velocity - max_velocity_change,
            self._previous_command_velocity + max_velocity_change,
        )
        q_limited = np.clip(current + command_velocity * dt_s, self.lower, self.upper)
        self._previous_command_velocity = command_velocity
        validate_joint_command(current, q_limited, self.lower, self.upper, max_delta)
        achieved = self.forward_pose(q_limited)
        final_error = float(np.linalg.norm(target - achieved[:3]))
        orientation_error = float(
            np.linalg.norm(quaternion_error_rotvec(orientation_target, achieved[3:7]))
        )
        return IKResult(
            q=q_limited,
            achieved_position=achieved[:3],
            achieved_orientation_xyzw=achieved[3:7],
            error_m=final_error,
            orientation_error_rad=orientation_error,
            iterations=iterations,
            converged=final_error < 5e-4 and orientation_error < np.deg2rad(0.75),
            sigma_min=sigma_min,
        )

    def reset_motion(self) -> None:
        """Forget velocity history after hold/E-stop so rearming starts softly."""

        self._previous_command_velocity.fill(0.0)
