from copy import copy
from os import getpid
from time import monotonic, sleep

import mujoco
import numpy as np
from mujoco import viewer
from Xlib import X, XK, Xatom, display, error

from .keyboard_viewer import STATE_LABELS
from .operator_input import Action, OperatorInput
from .state_machine import State
from .telemetry import VELOCITY_LABELS, VelocityTelemetry

ACTION_KEYS = {
    "z": Action.START, "c": Action.HANDOVER, "x": Action.STOP,
    "Escape": Action.EMERGENCY_STOP, "r": Action.RESET, "Tab": Action.TOGGLE_MODE,
}
AXIS_KEYS = (("w", "s"), ("a", "d"), ("q", "e"))
DIRECTION_KEYS = {key for pair in AXIS_KEYS for key in pair}
SHIFT_KEYS = {"Shift_L", "Shift_R"}
SNAPSHOT = mujoco.mjtState.mjSTATE_INTEGRATION


class X11Keyboard:
    """Read key state only while this process's MuJoCo window has focus."""

    def __init__(self):
        self.display = display.Display()
        self.pid_atom = self.display.intern_atom("_NET_WM_PID")
        self.window = None
        self.held: set[str] | None = None
        self.selected_arm_joint = 0
        self.keycodes = {
            key: self.display.keysym_to_keycode(XK.string_to_keysym(key))
            for key in DIRECTION_KEYS | SHIFT_KEYS | ACTION_KEYS.keys() | set("1234567")
        }

    def close(self) -> None:
        self.display.close()

    def _focused_window(self):
        focus = self.display.get_input_focus().focus
        if not hasattr(focus, "id"):
            return None
        if self.window is None or focus.id != self.window.id:
            pid = focus.get_full_property(self.pid_atom, Xatom.CARDINAL)
            if pid is None or not len(pid.value) or pid.value[0] != getpid():
                return None
            if focus.get_wm_class() != ("MuJoCo", "MuJoCo"):
                return None
            focus.change_attributes(event_mask=X.FocusChangeMask)
            self.window = focus
        return focus

    def poll(self) -> OperatorInput:
        try:
            focus = self._focused_window()
            bitmap = self.display.query_keymap() if focus is not None else None
            if focus is not None and self.display.get_input_focus().focus != focus:
                bitmap = None
            # A focus round trip between polls also invalidates the previous keys.
            while self.display.pending_events():
                if self.display.next_event().type == X.FocusOut:
                    self.held = None
                    bitmap = None
        except error.BadWindow:
            self.window = None
            bitmap = None

        if bitmap is None:
            self.held = None
            return OperatorInput(monotonic(), connected=False)

        held = {key for key, code in self.keycodes.items()
                if code and bitmap[code // 8] & (1 << (code % 8))}
        pressed = held - self.held if self.held is not None else set()
        self.held = held
        for key in pressed.intersection("1234567"):
            self.selected_arm_joint = int(key) - 1
        vx, vy, yaw_rate = (float((a in held) - (b in held)) for a, b in AXIS_KEYS)
        return OperatorInput(
            sampled_at=monotonic(),
            connected=True,
            deadman=bool(SHIFT_KEYS & held),
            axes=(vx, vy, yaw_rate),
            actions=frozenset(ACTION_KEYS[key] for key in pressed & ACTION_KEYS.keys()),
            motion_neutral=not bool(DIRECTION_KEYS & held),
            selected_arm_joint=self.selected_arm_joint,
        )


class NativeKeyboardViewer:
    """Native MuJoCo UI over a display-only copy of the simulated model."""

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData):
        self.model, self.data = model, data
        self.display_model = copy(model)
        self.display_data = mujoco.MjData(self.display_model)
        self.snapshot = np.empty(mujoco.mj_stateSize(model, SNAPSHOT))
        self.handle: viewer.Handle | None = None
        self.keyboard: X11Keyboard | None = None
        self.status: tuple[State, str, str | None, str] | None = None

    def __enter__(self):
        self.keyboard = X11Keyboard()
        try:
            self._copy_state()
            self.handle = viewer.launch_passive(
                self.display_model, self.display_data, show_left_ui=True, show_right_ui=True,
            )
            with self.handle.lock():
                self.handle.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
                self.handle.cam.trackbodyid = self.model.body("base_link").id
        except BaseException:
            self.__exit__()
            raise
        return self

    def __exit__(self, *_):
        try:
            if self.handle is not None:
                self.handle.close()
                # close() posts an exit request. Let the native render thread
                # release its GLFW window before Python's GLFW teardown.
                deadline = monotonic() + 2.0
                while self.handle._sim() is not None and monotonic() < deadline:
                    sleep(0.01)
        finally:
            if self.keyboard is not None:
                self.keyboard.close()

    def _copy_state(self) -> None:
        mujoco.mj_getState(self.model, self.data, self.snapshot, SNAPSHOT)
        mujoco.mj_setState(self.display_model, self.display_data, self.snapshot, SNAPSHOT)

    def is_running(self) -> bool:
        return self.handle is not None and self.handle.is_running()

    def poll(self) -> OperatorInput:
        return self.keyboard.poll()

    def render(
        self, state: State, detail: str, *, telemetry: VelocityTelemetry | None = None,
        control_detail: str = "",
    ) -> None:
        with self.handle.lock():
            self._copy_state()
        values = telemetry.values if telemetry is not None else None
        status = (state, detail, values, control_detail)
        if status != self.status:
            texts = [(None, None, STATE_LABELS[state], "\n".join(part for part in (detail, control_detail) if part))]
            if values is not None:
                texts.append((None, mujoco.mjtGridPos.mjGRID_BOTTOMRIGHT, VELOCITY_LABELS, values))
            self.handle.set_texts(texts)
            self.status = status
        self.handle.sync(state_only=True)
