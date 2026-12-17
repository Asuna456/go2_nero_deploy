from dataclasses import dataclass
from typing import Protocol

import numpy as np
from numpy.typing import NDArray

Vector = NDArray[np.float64]
JOINT_NAMES = tuple(
    f"{leg}_{joint}_joint"
    for leg in ("FR", "FL", "RR", "RL")
    for joint in ("hip", "thigh", "calf")
) + tuple(f"joint{i}" for i in range(1, 8))


@dataclass(frozen=True)
class RobotState:
    """Radians, rad/s and wxyz quaternions. Times share the backend clock.

    linear_velocity, when available, is world-frame base velocity in m/s.
    """

    time: float
    leg_time: float
    arm_time: float
    q: Vector
    dq: Vector
    base_z: float
    orientation: Vector
    angular_velocity: Vector
    mount_position: Vector
    mount_orientation: Vector
    linear_velocity: Vector | None = None


@dataclass(frozen=True)
class JointTarget:
    """Positions in JOINT_NAMES order and PD gains for the twelve leg joints."""

    q: Vector
    leg_kp: Vector
    leg_kd: Vector


class RobotBackend(Protocol):
    """Transport lifecycle shared by the simulator and future real adapter.

    Feedback is available before enable. An exception from feedback or send is
    a fault. halt requests the backend-specific stop and revokes output.
    """

    def read(self) -> RobotState: ...
    def enable(self) -> None: ...
    def send(self, command: JointTarget) -> None: ...
    def halt(self) -> None: ...
    def close(self) -> None: ...
