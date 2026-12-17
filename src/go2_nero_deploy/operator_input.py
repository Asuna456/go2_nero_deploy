from dataclasses import dataclass
from enum import Enum, auto
from typing import Protocol


class Action(Enum):
    START = auto()
    HANDOVER = auto()
    STOP = auto()
    EMERGENCY_STOP = auto()
    RESET = auto()
    TOGGLE_MODE = auto()


@dataclass(frozen=True)
class OperatorInput:
    """Latest input sample and one-shot requests on the host monotonic clock."""

    sampled_at: float
    connected: bool
    deadman: bool = False
    axes: tuple[float, float, float] = (0.0, 0.0, 0.0)
    actions: frozenset[Action] = frozenset()
    motion_neutral: bool = True
    selected_arm_joint: int = 0


class OperatorInputSource(Protocol):
    """Keyboard or gamepad adapter. Axes are normalized vx, vy, yaw rate."""

    def poll(self) -> OperatorInput: ...
