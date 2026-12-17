from dataclasses import replace
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

import numpy as np
import yaml

from go2_nero_deploy.backends.mujoco_backend import MujocoBackend
from go2_nero_deploy.cli import run_operator_loop
from go2_nero_deploy.operator_input import Action, OperatorInput
from go2_nero_deploy.policy import WbcPolicy
from go2_nero_deploy.runtime import INPUT_TIMEOUT, MAX_VELOCITY, Runtime
from go2_nero_deploy.state_machine import LYING, PARK, State, StateMachine


class TeleopTest(unittest.TestCase):
    def setUp(self):
        config_path = Path(__file__).resolve().parents[1] / "configs" / "sim.yaml"
        cfg = yaml.safe_load(config_path.read_text(encoding="utf-8"))
        policy = WbcPolicy(config_path.parent / cfg["policy"], cfg["default_angles"])
        self.machine = StateMachine(policy, cfg["default_angles"], cfg["end_effector_target"])
        self.backend = MujocoBackend(config_path.parent / cfg["model"], cfg, np.r_[LYING, PARK])
        self.addCleanup(self.backend.close)
        self.runtime = Runtime(self.backend, self.machine, cfg["decimation"])
        self.dt = cfg["timestep"]
        self.now = 1.0
        clock = patch("go2_nero_deploy.runtime.monotonic", side_effect=lambda: self.now)
        clock.start()
        self.addCleanup(clock.stop)

    def tick(
        self, *actions, connected=True, deadman=False, axes=(0.0, 0.0, 0.0),
        age=0.0, motion_neutral=True, selected_arm_joint=0,
    ):
        sample = OperatorInput(
            self.now - age, connected, deadman, axes, frozenset(actions), motion_neutral,
            selected_arm_joint,
        )
        self.runtime.operate(sample, dt=self.dt)
        self.backend.step()
        self.now += self.dt

    def wait_for(self, state, seconds):
        for _ in range(round(seconds / self.dt)):
            if self.machine.state == state:
                return
            self.tick()
        self.assertEqual(self.machine.state, state)

    def test_explicit_handover_and_normal_stop(self):
        self.tick(Action.START)
        self.tick(Action.HANDOVER)
        self.wait_for(State.READY, 22)
        for _ in range(round(2 / self.dt)):
            self.tick()
        self.assertEqual(self.machine.state, State.READY)
        self.assertEqual(self.machine.policy.inferences, 0)
        self.tick(Action.HANDOVER, motion_neutral=False)
        self.assertEqual(self.machine.state, State.READY)
        self.tick(Action.HANDOVER)
        self.assertEqual(self.machine.state, State.WARMUP)
        self.wait_for(State.WBC, 4)
        self.tick()
        for _ in range(round(1.5 / self.dt)):
            self.tick(deadman=True, axes=(1.0, 0.0, 0.0))
        self.assertEqual(self.machine.velocity[0], MAX_VELOCITY[0])
        self.tick(Action.STOP, deadman=True, axes=(1.0, 0.0, 0.0))
        self.assertEqual(self.machine.state, State.BRAKE)
        self.wait_for(State.DONE, 16)
        self.assertIn(State.STOW, self.machine.transitions)
        self.assertFalse(self.backend.enabled)
        self.assertFalse(np.any(self.backend.data.ctrl))

    def test_input_loss_and_timeout_require_neutral(self):
        self.machine.enter(State.WBC, self.backend.read())
        drive = {"deadman": True, "axes": (1.0, 0.0, 0.0)}
        with patch.object(self.runtime, "tick"), patch.object(self.backend, "step"):
            self.tick()
            self.tick(**drive)
            self.assertGreater(self.machine.velocity[0], 0)
            self.now += INPUT_TIMEOUT + self.dt
            self.tick(**drive)
            np.testing.assert_array_equal(self.machine.velocity, 0)
            self.tick(connected=False, **drive)
            np.testing.assert_array_equal(self.machine.velocity, 0)
            self.tick(**drive)
            np.testing.assert_array_equal(self.machine.velocity, 0)
            self.tick()
            self.tick(**drive)
            self.assertGreater(self.machine.velocity[0], 0)
            self.tick(age=INPUT_TIMEOUT + self.dt, **drive)
            np.testing.assert_array_equal(self.machine.velocity, 0)
            self.tick()
            self.tick(**drive)
            self.assertGreater(self.machine.velocity[0], 0)

    def test_policy_arm_outputs_are_not_used_as_arm_targets(self):
        self.machine.enter(State.WBC, self.backend.read())
        self.machine.wbc_since = self.backend.read().time - 0.2
        arm_target = self.backend.read().q[12:].copy()
        self.machine.arm_target = arm_target.copy()
        policy_target = np.r_[np.zeros(12), np.full(7, 2.0)]
        with patch.object(self.machine.policy, "step", return_value=policy_target):
            command = self.machine.target(self.backend.read())
        np.testing.assert_array_equal(command.q[12:], arm_target)
        np.testing.assert_allclose(command.q[:12], policy_target[:12], atol=1e-12)

    def test_keyboard_arm_mode_changes_only_selected_joint(self):
        self.machine.enter(State.WBC, self.backend.read())
        limits = self.backend.arm_limits
        self.machine.set_arm_limits(limits)
        with patch.object(self.runtime, "tick"):
            self.tick(Action.TOGGLE_MODE)
            self.assertEqual(self.runtime.control_mode, "arm")
            self.tick()
            before = self.machine.arm_target.copy()
            self.tick(deadman=True, axes=(1.0, 0.0, 0.0))
        delta = self.machine.arm_target - before
        self.assertGreater(delta[0], 0.0)
        np.testing.assert_array_equal(delta[1:], 0.0)
        self.assertEqual(self.machine.velocity[0], 0.0)

    def test_keyboard_arm_mode_obeys_model_joint_limits(self):
        self.machine.set_arm_limits(self.backend.arm_limits)
        self.machine.arm_target[0] = self.backend.arm_limits[0, 1]
        self.machine.adjust_arm_joint(0, 0.5)
        self.assertEqual(self.machine.arm_target[0], self.backend.arm_limits[0, 1])

    def test_changing_selected_joint_requires_neutral_input(self):
        self.machine.enter(State.WBC, self.backend.read())
        self.machine.set_arm_limits(self.backend.arm_limits)
        with patch.object(self.runtime, "tick"):
            self.tick(Action.TOGGLE_MODE)
            self.tick()
            self.tick(deadman=True, axes=(1.0, 0.0, 0.0))
            first_target = self.machine.arm_target.copy()
            self.tick(deadman=True, axes=(1.0, 0.0, 0.0), selected_arm_joint=1)
            changed_target = self.machine.arm_target.copy()
            self.tick(deadman=True, axes=(1.0, 0.0, 0.0), selected_arm_joint=1)
            held_target = self.machine.arm_target.copy()
            self.tick(selected_arm_joint=1)
            self.tick(deadman=True, axes=(1.0, 0.0, 0.0), selected_arm_joint=1)
        np.testing.assert_array_equal(changed_target, first_target)
        np.testing.assert_array_equal(held_target, first_target)
        self.assertGreater(self.machine.arm_target[1], first_target[1])

    def test_emergency_has_priority_and_reset_cannot_enable(self):
        floor_id = self.backend.model.geom("floor").id
        self.assertLess(self.backend.read().base_z, 0.20)
        self.assertTrue(any(
            floor_id in (contact.geom1, contact.geom2) and contact.efc_address >= 0
            for contact in self.backend.data.contact
        ))
        self.assertFalse(np.any(self.backend.data.ctrl))
        self.tick(Action.START)
        self.tick(Action.STOP, Action.EMERGENCY_STOP, Action.RESET)
        self.assertEqual(self.machine.state, State.FAULT)
        self.assertFalse(self.backend.enabled)
        self.assertFalse(np.any(self.backend.data.ctrl))
        self.tick(Action.RESET, deadman=True)
        self.assertEqual(self.machine.state, State.FAULT)
        moving = replace(self.backend.read(), linear_velocity=np.array([0.2, 0.0, 0.0]))
        with patch.object(self.backend, "read", return_value=moving):
            self.tick(Action.RESET)
        self.assertEqual(self.machine.state, State.FAULT)
        prior_time = self.backend.data.time
        prior_qpos = self.backend.data.qpos.copy()
        self.runtime.operate(OperatorInput(
            self.now, True, actions=frozenset({Action.RESET, Action.START}),
        ), dt=self.dt)
        self.assertEqual(self.machine.state, State.READ_ONLY)
        self.assertFalse(self.backend.enabled)
        self.assertEqual(self.backend.data.time, prior_time)
        np.testing.assert_array_equal(self.backend.data.qpos, prior_qpos)
        self.tick(Action.START)
        self.assertTrue(self.backend.enabled)

    def test_window_keeps_stepping_with_outputs_disabled(self):
        for state in (State.READ_ONLY, State.DONE, State.FAULT):
            with self.subTest(state=state):
                self.machine.enter(state, self.backend.read())
                source = Mock()
                source.poll.return_value = OperatorInput(self.now, True)
                view = Mock()
                view.is_running.side_effect = (True, True, True, True, False)
                prior_time = self.backend.data.time
                with patch("go2_nero_deploy.cli.time.sleep"):
                    run_operator_loop(self.runtime, self.backend, self.dt, source=source, view=view)
                self.assertAlmostEqual(self.backend.data.time, prior_time + 2 * self.dt)
                self.assertEqual(self.machine.state, state)
                self.assertFalse(np.any(self.backend.data.ctrl))

    def test_frozen_feedback_latches_fault(self):
        self.runtime.start(authorized=True)
        self.now += 0.11
        with self.assertRaisesRegex(RuntimeError, "feedback clock stopped"):
            self.runtime.tick()
        self.assertEqual(self.machine.state, State.FAULT)
        self.assertFalse(self.backend.enabled)
        self.assertFalse(np.any(self.backend.data.ctrl))
