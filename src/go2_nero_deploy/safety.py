import numpy as np

from .interfaces import JointTarget, RobotState


def check_feedback(state: RobotState, max_age: float) -> None:
    for values, size in (
        (state.q, 19), (state.dq, 19), (state.orientation, 4),
        (state.angular_velocity, 3), (state.mount_position, 3),
        (state.mount_orientation, 4),
    ):
        if values.shape != (size,) or not np.isfinite(values).all():
            raise ValueError("invalid robot feedback")
    velocity = state.linear_velocity
    if velocity is not None and (velocity.shape != (3,) or not np.isfinite(velocity).all()):
        raise ValueError("invalid base linear velocity")
    if not np.isfinite([state.time, state.leg_time, state.arm_time, state.base_z]).all():
        raise ValueError("invalid feedback timestamp or base height")
    for age in (state.time - state.leg_time, state.time - state.arm_time):
        if not 0 <= age <= max_age:
            raise ValueError("stale robot feedback")
    for quat in (state.orientation, state.mount_orientation):
        if not 0.98 <= np.linalg.norm(quat) <= 1.02:
            raise ValueError("invalid feedback quaternion")


def upright(state: RobotState) -> float:
    x, y = state.orientation[1:3]
    return float(1 - 2 * (x*x + y*y))


def in_stable_lying_posture(state: RobotState) -> bool:
    velocity = state.linear_velocity
    return (
        velocity is not None
        and state.base_z <= 0.20
        and upright(state) >= 0.90
        and np.linalg.norm(velocity) <= 0.10
        and np.linalg.norm(state.angular_velocity) <= 0.25
        and np.max(np.abs(state.dq)) <= 0.50
    )


def check_command(command: JointTarget) -> None:
    for values, size in ((command.q, 19), (command.leg_kp, 12), (command.leg_kd, 12)):
        if values.shape != (size,) or not np.isfinite(values).all():
            raise ValueError("invalid joint target")
    if np.any(command.leg_kp < 0) or np.any(command.leg_kd < 0):
        raise ValueError("negative PD gain")
