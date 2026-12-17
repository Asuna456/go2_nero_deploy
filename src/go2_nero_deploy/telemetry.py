import mujoco
import numpy as np

from .interfaces import RobotState


VELOCITY_LABELS = "Base velocity\nForward (m/s)\nLateral (m/s)\nYaw rate (rad/s)"
VALUES_HEADER = "Actual / Expected"


def _format_velocity(value: float) -> str:
    return f"{value:+.2f}" if np.isfinite(value) else "--"


class VelocityTelemetry:
    def __init__(self):
        self.values = "\n".join((VALUES_HEADER, "-- / --", "-- / --", "-- / --"))

    def sample(self, feedback: RobotState, command: np.ndarray | None) -> None:
        forward = lateral = np.nan
        if feedback.linear_velocity is not None:
            rotation = np.empty(9)
            mujoco.mju_quat2Mat(rotation, feedback.orientation)
            forward, lateral, _ = rotation.reshape(3, 3).T @ feedback.linear_velocity
        actual = (forward, lateral, feedback.angular_velocity[2])
        expected = command if command is not None else (np.nan,) * 3
        self.values = "\n".join([
            VALUES_HEADER,
            *(f"{_format_velocity(a)} / {_format_velocity(e)}" for a, e in zip(actual, expected)),
        ])
