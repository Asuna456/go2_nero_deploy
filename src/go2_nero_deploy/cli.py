import argparse
import math
import os
from pathlib import Path
import time
from typing import TYPE_CHECKING

import numpy as np
import yaml

from .backends.mujoco_backend import MujocoBackend
from .operator_input import OperatorInputSource
from .policy import WbcPolicy
from .runtime import INACTIVE, Runtime
from .state_machine import LYING, PARK, State, StateMachine
from .telemetry import VelocityTelemetry

if TYPE_CHECKING:
    from .keyboard_viewer import KeyboardViewer
    from .native_viewer import NativeKeyboardViewer

DEFAULT_CONFIG = Path(__file__).resolve().parents[2] / "configs" / "sim.yaml"


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(prog="go2-nero")
    subparsers = parser.add_subparsers(dest="mode", required=True)
    sim = subparsers.add_parser("sim", help="open the MuJoCo keyboard control window")
    sim.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    sim.add_argument("--telemetry", action="store_true", help="show actual and expected WBC velocities")
    args = parser.parse_args(argv)
    try:
        return run_sim(args.config.resolve(), telemetry=args.telemetry)
    except (OSError, ValueError, RuntimeError) as exc:
        parser.exit(1, f"[fail] {exc}\n")


def run_sim(path: Path, *, telemetry: bool = False) -> int:
    if os.environ.get("DISPLAY") and os.environ.get("XDG_SESSION_TYPE") != "wayland":
        from .native_viewer import NativeKeyboardViewer as SimViewer
    else:
        from .keyboard_viewer import KeyboardViewer as SimViewer

    cfg = yaml.safe_load(path.read_text(encoding="utf-8"))
    dt, decimation = float(cfg["timestep"]), cfg["decimation"]
    if not math.isfinite(dt) or dt <= 0 or type(decimation) is not int or decimation < 1:
        raise ValueError("invalid model timestep or control decimation")
    policy = WbcPolicy(path.parent / cfg["policy"], cfg["default_angles"])
    machine = StateMachine(policy, cfg["default_angles"], cfg["end_effector_target"])
    backend = MujocoBackend(path.parent / cfg["model"], cfg, np.concatenate((LYING, PARK)))
    runtime = Runtime(backend, machine, decimation)
    machine.set_arm_limits(backend.arm_limits)
    try:
        with SimViewer(backend.model, backend.data) as window:
            diagnostics = VelocityTelemetry() if telemetry else None
            run_operator_loop(runtime, backend, dt, source=window, view=window, telemetry=diagnostics)
        return int(machine.state == State.FAULT)
    except (Exception, KeyboardInterrupt):
        runtime.emergency_stop()
        raise
    finally:
        backend.close()


def run_operator_loop(
    runtime: Runtime, backend: MujocoBackend, dt: float, *,
    source: OperatorInputSource, view: "KeyboardViewer | NativeKeyboardViewer",
    telemetry: VelocityTelemetry | None = None,
) -> None:
    previous = None
    next_tick = next_frame = time.monotonic()
    while view.is_running():
        sample = source.poll()
        if not view.is_running():
            break
        try:
            runtime.operate(sample, dt=dt)
        except (RuntimeError, ValueError, OSError) as exc:
            runtime.emergency_stop(str(exc))
        try:
            backend.step()
        except RuntimeError as exc:
            runtime.emergency_stop(str(exc))
        state = runtime.machine.state
        detail = runtime.fault_reason or runtime.machine.stop_reason or ""
        mode_detail = (
            f"Mode: {runtime.control_mode.upper()} | J{runtime.selected_arm_joint + 1} selected | "
            "Tab mode, Shift+W/S move selected joint"
            if runtime.control_mode == "arm"
            else "Mode: WALK | Tab mode, Shift+W/S forward, A/D strafe, Q/E turn"
        )
        if state != previous:
            print(f"[state] t={backend.data.time:.2f}s {state} {detail}".rstrip(), flush=True)
            previous = state
        now = time.monotonic()
        if now >= next_frame:
            if telemetry is not None:
                command = runtime.machine.policy.last_velocity if state in (State.WBC, State.BRAKE) else None
                telemetry.sample(backend.read(), command)
            view.render(state, detail, telemetry=telemetry, control_detail=mode_detail)
            next_frame = now + 1.0 / 60
        next_tick = max(next_tick + dt, now)
        time.sleep(max(0.0, next_tick - time.monotonic()))
    if runtime.machine.state not in INACTIVE:
        runtime.emergency_stop("operator window closed")


if __name__ == "__main__":
    raise SystemExit(main())
