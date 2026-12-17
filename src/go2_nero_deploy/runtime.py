from time import monotonic

import numpy as np

from .interfaces import RobotBackend, RobotState
from .operator_input import Action, OperatorInput
from .safety import check_command, check_feedback, in_stable_lying_posture, upright
from .state_machine import State, StateMachine

INACTIVE = (State.READ_ONLY, State.DONE, State.FAULT)
INPUT_TIMEOUT = 0.15
FEEDBACK_TIMEOUT = 0.10
MAX_VELOCITY = np.array([0.25, 0.15, 0.35])
VELOCITY_SLEW = np.array([0.50, 0.40, 0.80])
ARM_JOINT_SPEED = 0.25


class Runtime:
    def __init__(self, backend: RobotBackend, machine: StateMachine, decimation: int):
        self.backend = backend
        self.machine = machine
        self.decimation = decimation
        self.command = None
        self.ticks = 0
        self.fault_reason: str | None = None
        self._stop_requested = False
        self._need_neutral = True
        self._last_input_at: float | None = None
        self._feedback_time: float | None = None
        self._feedback_at = 0.0
        self.control_mode = "walk"
        self.selected_arm_joint = 0

    def _read_feedback(self, now: float) -> RobotState:
        feedback = self.backend.read()
        check_feedback(feedback, max_age=FEEDBACK_TIMEOUT)
        if self._feedback_time is None or feedback.time > self._feedback_time:
            self._feedback_time, self._feedback_at = feedback.time, now
        elif feedback.time < self._feedback_time or now - self._feedback_at > FEEDBACK_TIMEOUT:
            raise RuntimeError("robot feedback clock stopped or moved backward")
        return feedback

    def start(self, *, authorized: bool) -> None:
        if not authorized or self.machine.state != State.READ_ONLY:
            raise RuntimeError("controller must be read-only before authorization")
        try:
            feedback = self._read_feedback(monotonic())
            if not in_stable_lying_posture(feedback):
                return
            self.backend.enable()
            self.machine.enter(State.LIE, feedback)
        except Exception as exc:
            self.emergency_stop(str(exc))
            raise

    def tick(self, *, handover: bool = False) -> None:
        if self.machine.state in INACTIVE:
            return
        try:
            feedback = self._read_feedback(monotonic())
            if upright(feedback) < 0.5:
                raise RuntimeError("base tilt exceeds simulation limit")
            if self.ticks % self.decimation == 0 or self._stop_requested or handover:
                self.machine.advance(feedback, stop=self._stop_requested, handover=handover)
                self._stop_requested = False
                if self.machine.state == State.DONE:
                    self.backend.halt()
                    self.command = None
                    return
                self.command = self.machine.target(feedback)
                check_command(self.command)
            self.backend.send(self.command)
            self.ticks += 1
        except Exception as exc:
            self.emergency_stop(str(exc))
            raise

    def request_stop(self) -> None:
        if self.machine.state not in INACTIVE:
            self._stop_requested = True

    def operate(self, sample: OperatorInput, *, dt: float) -> None:
        if Action.EMERGENCY_STOP in sample.actions:
            self.emergency_stop("operator emergency stop")
            return

        now = monotonic()
        previous = self._last_input_at
        self._last_input_at = now
        expired = previous is not None and now - previous > INPUT_TIMEOUT
        axes = np.asarray(sample.axes)
        valid = (
            sample.connected and 0.0 <= now - sample.sampled_at <= INPUT_TIMEOUT
            and axes.shape == (3,) and np.isfinite(axes).all()
            and type(sample.selected_arm_joint) is int and 0 <= sample.selected_arm_joint < 7
        )
        neutral = valid and sample.motion_neutral and not sample.deadman and not np.any(axes)
        if not valid or expired or self.machine.state != State.WBC:
            self._need_neutral = True
        elif neutral:
            self._need_neutral = False

        actions = sample.actions if valid and not expired else frozenset()
        if Action.STOP in sample.actions:
            self.request_stop()
        elif Action.RESET in actions and neutral and self.machine.state in (State.DONE, State.FAULT):
            self._reset()
            return
        elif Action.START in actions and neutral and self.machine.state == State.READ_ONLY:
            self.start(authorized=True)

        selection_changed = valid and sample.selected_arm_joint != self.selected_arm_joint
        if valid:
            self.selected_arm_joint = sample.selected_arm_joint
        if self.control_mode == "arm" and selection_changed:
            self._need_neutral = True
        if Action.TOGGLE_MODE in actions and neutral and self.machine.state == State.WBC:
            self.control_mode = "arm" if self.control_mode == "walk" else "walk"
            self.machine.velocity.fill(0.0)
            self._need_neutral = True

        target = np.zeros(3)
        if (
            self.control_mode == "walk" and not self._need_neutral
            and sample.deadman and not self._stop_requested
        ):
            target = np.clip(axes, -1.0, 1.0) * MAX_VELOCITY
        if (
            self.control_mode == "arm" and not self._need_neutral
            and sample.deadman and not self._stop_requested
            and self.machine.state == State.WBC
        ):
            self.machine.adjust_arm_joint(
                self.selected_arm_joint, float(np.clip(axes[0], -1.0, 1.0)) * ARM_JOINT_SPEED * dt,
            )
        delta = VELOCITY_SLEW * dt
        self.machine.velocity += np.clip(target - self.machine.velocity, -delta, delta)
        handover = self.machine.state == State.READY and neutral and Action.HANDOVER in actions
        self.tick(handover=handover)

    def _reset(self) -> None:
        feedback = self._read_feedback(monotonic())
        if not in_stable_lying_posture(feedback):
            return
        self.command = None
        self.ticks = 0
        self._need_neutral = True
        self._stop_requested = False
        self.machine.velocity.fill(0.0)
        self.control_mode = "walk"
        self.machine.enter(State.READ_ONLY, feedback)
        self.fault_reason = None

    def emergency_stop(self, reason: str = "emergency stop") -> None:
        if self.machine.state == State.FAULT:
            return
        self.fault_reason = reason
        self._stop_requested = False
        self._need_neutral = True
        self.machine.velocity.fill(0.0)
        self.machine.state = State.FAULT
        self.machine.transitions.append(State.FAULT)
        self.command = None
        self.backend.halt()
