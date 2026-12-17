from math import ceil
from pathlib import Path

import mujoco
import numpy as np

from ..interfaces import JOINT_NAMES, JointTarget, RobotState

INITIAL_SETTLE_SECONDS = 2.0


class MujocoBackend:
    def __init__(self, model_path: Path, cfg: dict, initial_q):
        self.model = mujoco.MjModel.from_xml_path(str(model_path))
        self.model.opt.timestep = float(cfg["timestep"])
        self.data = mujoco.MjData(self.model)
        self.enabled = False
        joints = [self.model.joint(name) for name in JOINT_NAMES]
        self.qpos = np.array([joint.qposadr[0] for joint in joints])
        self.dofs = np.array([joint.dofadr[0] for joint in joints])
        self.actuators = np.array([
            self.model.actuator(name.removesuffix("_joint")).id for name in JOINT_NAMES
        ])
        joint_ids = np.array([joint.id for joint in joints])
        if not np.array_equal(self.model.actuator_trnid[self.actuators, 0], joint_ids):
            raise ValueError("MJCF actuator-to-joint mapping does not match the policy")
        self.arm_kp = np.asarray(cfg["arm_kp"], dtype=np.float64)
        self.arm_limits = self.model.jnt_range[[joint.id for joint in joints[12:]]].copy()
        self.arm_limit = float(cfg["arm_force_limit"])
        self.model.dof_damping[self.dofs[12:]] = cfg["arm_damping"]
        self.model.actuator_forcerange[self.actuators[12:]] = [-self.arm_limit, self.arm_limit]
        self.model.actuator_forcelimited[self.actuators[12:]] = 1
        self._initialize(initial_q)

    def _initialize(self, initial_q) -> None:
        mujoco.mj_resetDataKeyframe(self.model, self.data, 0)
        self.halt()
        if initial_q is not None:
            self.data.qpos[self.qpos] = initial_q
            # Start the window after the initial passive drop has settled.
            for _ in range(ceil(INITIAL_SETTLE_SECONDS / self.model.opt.timestep)):
                self.step()
        mujoco.mj_forward(self.model, self.data)

    def read(self) -> RobotState:
        d = self.data
        mount = d.body("arm_base")
        return RobotState(
            d.time, d.time, d.time, d.qpos[self.qpos], d.qvel[self.dofs],
            float(d.qpos[2]), d.qpos[3:7].copy(), d.qvel[3:6].copy(),
            mount.xpos.copy(), mount.xquat.copy(), d.qvel[:3].copy(),
        )

    def enable(self) -> None:
        self.enabled = True

    def send(self, command: JointTarget) -> None:
        if not self.enabled:
            raise RuntimeError("simulation output is disabled")
        error = command.q - self.data.qpos[self.qpos]
        velocity = self.data.qvel[self.dofs[:12]]
        self.data.ctrl[self.actuators[:12]] = command.leg_kp * error[:12] - command.leg_kd * velocity
        self.data.ctrl[self.actuators[12:]] = np.clip(
            self.arm_kp * error[12:], -self.arm_limit, self.arm_limit
        )

    def step(self) -> None:
        warnings = self.data.warning.number.copy()
        mujoco.mj_step(self.model, self.data)
        if np.any(self.data.warning.number != warnings):
            raise RuntimeError("MuJoCo raised a physics warning")

    def halt(self) -> None:
        self.enabled = False
        self.data.ctrl[:] = 0.0

    def close(self) -> None:
        self.halt()
