from enum import StrEnum

import numpy as np

from .interfaces import JointTarget, RobotState
from .policy import WbcPolicy

# Simulation poses from the tested lab configuration in FR, FL, RR, RL order.
LYING = np.array([0.0473455, 1.22187, -2.44375, -0.0473455, 1.22187, -2.44375] * 2)
STANDING = np.array([
    0.1, 0.6271, -1.6196, -0.1, 0.6271, -1.6196,
    0.1, 1.2854, -1.4732, -0.1, 1.2854, -1.4732,
])
PARK = np.array([0.0, -1.72, 0.0, 2.12, 0.0, 0.0, 1.55])


class State(StrEnum):
    READ_ONLY = "read_only"
    LIE = "S0_lying_park"
    STAND = "S1_stand_park"
    ALIGN = "S1b_stand_policy_pose"
    HOME = "S2_arm_homing"
    READY = "ready_for_handover"
    WARMUP = "S3a_warmup"
    WBC = "S3b_wbc"
    BRAKE = "braking"
    STOW = "stowing_arm"
    STOP = "controlled_stop"
    DONE = "stopped"
    FAULT = "fault_latched"


class StateMachine:
    def __init__(self, policy: WbcPolicy, default_q, ee_target):
        self.policy = policy
        self.default_q = np.asarray(default_q, dtype=np.float64)
        self.ee_target = np.asarray(ee_target, dtype=np.float64)
        self.velocity = np.zeros(3)
        self.state = State.READ_ONLY
        self.transitions = [self.state]
        self.since = 0.0
        self.start_q = self.default_q
        self.arm_target = self.default_q[12:].copy()
        self.arm_limits = np.asarray([[-np.inf, np.inf]] * 7, dtype=np.float64)
        self.stop_reason = None
        self.settled_since: float | None = None
        self.wbc_since = 0.0

    def enter(self, state: State, feedback: RobotState) -> None:
        self.state = state
        self.transitions.append(state)
        self.since = feedback.time
        self.start_q = feedback.q.copy()
        if state == State.WARMUP:
            self.policy.reset()
        elif state == State.WBC:
            self.wbc_since = feedback.time
            self.arm_target = feedback.q[12:].copy()
        elif state == State.BRAKE:
            self.settled_since = None
        elif state == State.READ_ONLY:
            self.stop_reason = None

    def advance(
        self, feedback: RobotState, *, stop: bool = False, handover: bool = False
    ) -> None:
        state = self.state
        if state in (State.READ_ONLY, State.DONE, State.FAULT):
            return
        age = feedback.time - self.since
        w, x, y, z = feedback.orientation
        roll = np.degrees(np.arctan2(2 * (w*x + y*z), 1 - 2 * (x*x + y*y)))
        pitch = np.degrees(np.arcsin(np.clip(2 * (w*y - z*x), -1, 1)))
        standing = feedback.base_z >= 0.20 and abs(roll) <= 8 and abs(pitch) <= 12
        if stop and state not in (State.BRAKE, State.STOW, State.STOP):
            stopping = State.BRAKE if state == State.WBC else State.STOP
            self.enter(stopping, feedback)
        elif state == State.LIE and age >= 1.92 and np.max(np.abs(feedback.dq[:12])) <= 0.5:
            self.enter(State.STAND, feedback)
        elif state == State.STAND and age >= 4.0 and standing:
            self.enter(State.ALIGN, feedback)
        elif state == State.ALIGN and age >= 1.28 and standing:
            self.enter(State.HOME, feedback)
        elif state == State.HOME and age >= 0.32 and standing and self._ready(feedback):
            self.enter(State.READY, feedback)
        elif state == State.READY and handover and standing and self._ready(feedback):
            self.enter(State.WARMUP, feedback)
        elif state == State.WARMUP and age >= 3.0:
            if not standing or not self._ready(feedback):
                raise RuntimeError("WBC handover posture outside tolerance")
            self.enter(State.WBC, feedback)
        elif state == State.BRAKE:
            if feedback.linear_velocity is None:
                raise RuntimeError("base velocity unavailable during braking")
            stationary = (
                standing and not np.any(self.velocity)
                and np.linalg.norm(feedback.linear_velocity[:2]) <= 0.10
                and np.linalg.norm(feedback.angular_velocity) <= 0.25
            )
            if not stationary:
                self.settled_since = None
            elif self.settled_since is None:
                self.settled_since = feedback.time
            elif feedback.time - self.settled_since >= 0.4:
                self.enter(State.STOW, feedback)
                return
            if age >= 6.0:
                raise RuntimeError("base did not settle before arm stow")
        elif state == State.STOW:
            if not standing:
                raise RuntimeError("base lost standing posture during arm stow")
            if age >= 2.0 and np.max(np.abs(feedback.q[12:] - PARK)) <= np.radians(10):
                self.enter(State.STOP, feedback)
            elif age >= 8.0:
                raise RuntimeError("arm did not reach its stowed posture")
        elif state == State.STOP and age >= 4.0:
            if feedback.base_z > 0.20 or np.max(np.abs(feedback.dq[:12])) > 0.5:
                raise RuntimeError("controlled stop did not settle")
            self.enter(State.DONE, feedback)
        elif state in (State.LIE, State.STAND, State.ALIGN, State.HOME) and age >= (
            9.0 if state == State.HOME else 6.0
        ):
            self.stop_reason = f"timeout in {state}"
            self.enter(State.STOP, feedback)

    def _ready(self, feedback: RobotState) -> bool:
        error = np.abs(feedback.q - self.default_q)
        return np.max(error[:12]) < 0.9 and np.max(error[12:]) <= np.radians(10)

    def set_arm_limits(self, limits) -> None:
        limits = np.asarray(limits, dtype=np.float64)
        if limits.shape != (7, 2) or np.isnan(limits).any() or np.any(limits[:, 0] > limits[:, 1]):
            raise ValueError("invalid arm joint limits")
        self.arm_limits = limits

    def adjust_arm_joint(self, index: int, delta: float) -> None:
        if not 0 <= index < 7 or not np.isfinite(delta):
            raise ValueError("invalid arm joint adjustment")
        lower, upper = self.arm_limits[index]
        self.arm_target[index] = np.clip(self.arm_target[index] + delta, lower, upper)

    def target(self, feedback: RobotState) -> JointTarget:
        age = feedback.time - self.since
        kp, kd = np.full(12, 50.0), np.full(12, 0.8)
        q = self.default_q.copy()
        if self.state == State.LIE:
            q[:12] = LYING
            q = self._blend(q, age, 1.2)
            kp[:] = 0.0
            kd[:] = 0.5
        elif self.state == State.STAND:
            q[:12] = STANDING
            q = self._blend(q, age, 2.5)
            kp[:] = 20 + 30 * np.tanh(age / 2.5)
            kp[6:] *= 1.5
        elif self.state == State.ALIGN:
            q = self._blend(q, age, 0.8)
        elif self.state == State.HOME:
            q = self._blend(q, age, 0.2)
            q[12:] = self._blend(self.default_q, age, 1.2)[12:]
        elif self.state in (State.WARMUP, State.WBC, State.BRAKE):
            live = self.state != State.WARMUP
            policy_q = self.policy.step(feedback, self.velocity, self.ee_target, enabled=live)
            q = policy_q.copy()
            if self.state in (State.WBC, State.BRAKE):
                q[12:] = self.arm_target
            if live:
                # Preserve the previous commanded pose at handover, then blend into WBC.
                alpha = min((feedback.time - self.wbc_since) / 0.2, 1.0)
                q = self.default_q + alpha * (q - self.default_q)
            blend = min((age if not live else 3.0 + age) / 0.5, 1.0)
            kp[:] = 50 - 20 * blend
            kd[:] = 0.8 - 0.2 * blend
        elif self.state == State.STOW:
            q[12:] = PARK
            q = self._blend(q, age, 0.8)
        elif self.state == State.STOP:
            q = self._blend(np.concatenate((LYING, self.start_q[12:])), age, 0.8)
        if self.state not in (State.HOME, State.STOW, State.STOP, State.LIE, State.STAND, State.ALIGN):
            q[12:] = self.arm_target
        return JointTarget(q, kp, kd)

    def _blend(self, target, age, duration):
        return self.start_q + np.tanh(age / duration) * (target - self.start_q)
