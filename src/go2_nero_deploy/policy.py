from pathlib import Path

import numpy as np
import torch

from .interfaces import RobotState
from .kinematics import make_ee_pose_command


def tensor(values):
    return torch.as_tensor(values, dtype=torch.float32)


class WbcPolicy:
    """Existing TorchScript contract: 219 observations, 19 joint offsets."""

    def __init__(self, path: Path, default_q):
        self.model = torch.jit.load(str(path), map_location="cpu").eval()
        self.default_q = tensor(default_q)
        self.inferences = 0
        self.reset()

    def reset(self):
        self.history = [torch.zeros(3, width) for width in (3, 3, 19, 19, 19, 3, 7)]
        self.action = torch.zeros(19)
        self.last_velocity = np.zeros(3)

    def step(self, state: RobotState, velocity, ee_xyz, *, enabled: bool):
        w, x, y, z = state.orientation
        gravity = [-2 * (x * z - w * y), -2 * (y * z + w * x), 2 * (x*x + y*y) - 1]
        pose = make_ee_pose_command(
            tensor(ee_xyz), tensor(state.mount_position), tensor(state.mount_orientation), None
        )
        observations = (
            tensor(state.angular_velocity * 0.2), tensor(gravity),
            tensor(state.q) - self.default_q, tensor(state.dq * 0.05),
            self.action, tensor(velocity), pose,
        )
        for index, obs in enumerate(observations):
            self.history[index] = torch.cat((self.history[index][1:], obs.reshape(1, -1)))
        features = torch.cat([history.flatten() for history in self.history]).unsqueeze(0)
        if features.shape != (1, 219) or not torch.isfinite(features).all():
            raise ValueError("invalid WBC observation")
        if enabled:
            with torch.inference_mode():
                action = self.model(features.clamp(-100.0, 100.0))
            if action.shape != (1, 19) or not torch.isfinite(action).all():
                raise ValueError("invalid WBC policy output")
            self.action = action[0].clamp(-10.0, 10.0)
            self.last_velocity[:] = velocity
            self.inferences += 1
        return (self.default_q + self.action * 0.25).numpy().astype(np.float64)
