import time

import glfw
import mujoco

from .operator_input import Action, OperatorInput
from .state_machine import State
from .telemetry import VELOCITY_LABELS, VelocityTelemetry


ACTION_KEYS = {
    glfw.KEY_Z: Action.START,
    glfw.KEY_C: Action.HANDOVER,
    glfw.KEY_X: Action.STOP,
    glfw.KEY_ESCAPE: Action.EMERGENCY_STOP,
    glfw.KEY_R: Action.RESET,
    glfw.KEY_TAB: Action.TOGGLE_MODE,
}
AXIS_KEYS = ((glfw.KEY_W, glfw.KEY_S), (glfw.KEY_A, glfw.KEY_D), (glfw.KEY_Q, glfw.KEY_E))
DEADMAN_KEYS = {glfw.KEY_LEFT_SHIFT, glfw.KEY_RIGHT_SHIFT}
MOTION_KEYS = DEADMAN_KEYS.union(key for pair in AXIS_KEYS for key in pair)
DIRECTION_KEYS = MOTION_KEYS - DEADMAN_KEYS
STATE_LABELS = {
    State.READ_ONLY: "Idle",
    State.LIE: "Standing up",
    State.STAND: "Standing up",
    State.ALIGN: "Standing up",
    State.HOME: "Standing up",
    State.READY: "Ready",
    State.WARMUP: "Warming up",
    State.WBC: "WBC",
    State.BRAKE: "Stopping",
    State.STOW: "Stopping",
    State.STOP: "Stopping",
    State.DONE: "Stopped",
    State.FAULT: "Fault",
}


class KeyboardViewer:
    """Main-thread GLFW window. Input callbacks never access the controller."""

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData):
        self.model = model
        self.data = data
        self.window = None
        self.context = None
        self.focused = False
        self.held: set[int] = set()
        self.actions: set[Action] = set()
        self.selected_arm_joint = 0
        self.camera = mujoco.MjvCamera()
        self.options = mujoco.MjvOption()
        self.scene = mujoco.MjvScene(model, maxgeom=5000)
        self.cursor = None

    def __enter__(self):
        if not glfw.init():
            raise RuntimeError("could not initialize GLFW for keyboard mode")
        try:
            self.window = glfw.create_window(1152, 768, "Go2 + NERO", None, None)
            if self.window is None:
                raise RuntimeError("could not open the keyboard control window")
            glfw.make_context_current(self.window)
            glfw.swap_interval(0)
            self.context = mujoco.MjrContext(self.model, mujoco.mjtFontScale.mjFONTSCALE_150)
            mujoco.mjv_defaultFreeCamera(self.model, self.camera)
            self.camera.type = mujoco.mjtCamera.mjCAMERA_TRACKING
            self.camera.trackbodyid = self.model.body("base_link").id
            self.focused = bool(glfw.get_window_attrib(self.window, glfw.FOCUSED))
            glfw.set_window_focus_callback(self.window, self._on_focus)
            glfw.set_key_callback(self.window, self._on_key)
            glfw.set_cursor_pos_callback(self.window, self._on_cursor)
            glfw.set_scroll_callback(self.window, self._on_scroll)
            return self
        except BaseException:
            self.__exit__()
            raise

    def __exit__(self, *_):
        try:
            if self.context is not None:
                self.context.free()
        finally:
            if self.window is not None:
                glfw.destroy_window(self.window)
            glfw.terminate()

    def _on_focus(self, _window, focused):
        self.focused = bool(focused)
        self.held.clear()
        self.actions.intersection_update({Action.EMERGENCY_STOP, Action.STOP})
        self.cursor = None

    def _on_key(self, _window, key, _scancode, event, _mods):
        if event == glfw.RELEASE:
            self.held.discard(key)
        elif event == glfw.PRESS and self.focused:
            if key in MOTION_KEYS:
                self.held.add(key)
            if key in ACTION_KEYS:
                self.actions.add(ACTION_KEYS[key])
            if glfw.KEY_1 <= key <= glfw.KEY_7:
                self.selected_arm_joint = key - glfw.KEY_1

    def _on_cursor(self, window, x, y):
        previous, self.cursor = self.cursor, (x, y)
        if not self.focused or previous is None:
            return
        if glfw.get_mouse_button(window, glfw.MOUSE_BUTTON_LEFT) != glfw.PRESS:
            return
        height = max(glfw.get_window_size(window)[1], 1)
        mujoco.mjv_moveCamera(
            self.model, mujoco.mjtMouse.mjMOUSE_ROTATE_V,
            (x - previous[0]) / height, (y - previous[1]) / height, self.camera,
        )

    def _on_scroll(self, _window, _dx, dy):
        mujoco.mjv_moveCamera(
            self.model, mujoco.mjtMouse.mjMOUSE_ZOOM, 0.0, -0.05 * dy, self.camera,
        )

    def is_running(self) -> bool:
        return not glfw.window_should_close(self.window)

    def poll(self) -> OperatorInput:
        glfw.poll_events()
        vx, vy, yaw_rate = (
            float((positive in self.held) - (negative in self.held))
            for positive, negative in AXIS_KEYS
        )
        sample = OperatorInput(
            sampled_at=time.monotonic(),
            connected=self.focused,
            deadman=bool(DEADMAN_KEYS & self.held),
            axes=(vx, vy, yaw_rate),
            actions=frozenset(self.actions),
            motion_neutral=not bool(DIRECTION_KEYS & self.held),
            selected_arm_joint=self.selected_arm_joint,
        )
        self.actions.clear()
        return sample

    def render(
        self, state: State, detail: str, *, telemetry: VelocityTelemetry | None = None,
        control_detail: str = "",
    ) -> None:
        width, height = glfw.get_framebuffer_size(self.window)
        if width <= 0 or height <= 0:
            return
        viewport = mujoco.MjrRect(0, 0, width, height)
        mujoco.mjv_updateScene(
            self.model, self.data, self.options, None, self.camera,
            mujoco.mjtCatBit.mjCAT_ALL, self.scene,
        )
        mujoco.mjr_render(viewport, self.scene, self.context)
        if telemetry is not None:
            mujoco.mjr_overlay(
                mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_BOTTOMRIGHT, viewport,
                VELOCITY_LABELS, telemetry.values, self.context,
            )
        mujoco.mjr_overlay(
            mujoco.mjtFont.mjFONT_NORMAL, mujoco.mjtGridPos.mjGRID_TOPLEFT, viewport,
            STATE_LABELS[state], "\n".join(part for part in (detail, control_detail) if part), self.context,
        )
        glfw.swap_buffers(self.window)
