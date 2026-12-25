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
DEFAULT_REAL_CONFIG = Path(__file__).resolve().parents[2] / "configs" / "real.example.yaml"


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(prog="go2-nero")
    subparsers = parser.add_subparsers(dest="mode", required=True)
    sim = subparsers.add_parser("sim", help="open the MuJoCo keyboard control window")
    sim.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    sim.add_argument("--telemetry", action="store_true", help="show actual and expected WBC velocities")
    probe = subparsers.add_parser("probe-go2", help="read Go2 rt/lowstate without sending commands")
    probe.add_argument("--iface", required=True, help="Ethernet interface connected to Go2")
    probe.add_argument("--domain", type=int, default=0, help="Unitree DDS domain ID")
    probe.add_argument("--timeout", type=float, default=5.0, help="feedback wait timeout in seconds")
    real_config = subparsers.add_parser("check-real-config", help="check confirmed real-robot settings")
    real_config.add_argument("--config", type=Path, default=DEFAULT_REAL_CONFIG)
    args = parser.parse_args(argv)
    try:
        if args.mode == "sim":
            return run_sim(args.config.resolve(), telemetry=args.telemetry)
        if args.mode == "probe-go2":
            return run_go2_probe(args.iface, args.domain, args.timeout)
        return check_real_config(args.config.resolve())
    except (OSError, ValueError, RuntimeError) as exc:
        parser.exit(1, f"[fail] {exc}\n")


def run_go2_probe(network_interface: str, dds_domain: int, timeout: float) -> int:
    from .backends.go2_probe import Go2ReadOnlyProbe

    snapshot = Go2ReadOnlyProbe(network_interface, dds_domain).wait_for_state(timeout)
    print("Go2 read-only DDS probe received rt/lowstate")
    print(f"motor states: {snapshot.q.size}")
    print(f"q rad: {np.array2string(snapshot.q, precision=4)}")
    print(f"dq rad/s: {np.array2string(snapshot.dq, precision=4)}")
    print(f"IMU quaternion wxyz: {np.array2string(snapshot.quaternion_wxyz, precision=5)}")
    print(f"IMU gyro rad/s: {np.array2string(snapshot.gyro_xyz, precision=5)}")
    if snapshot.battery_percent is not None:
        print(f"battery SOC: {snapshot.battery_percent}%")
    print("No Go2 command publisher was created.")
    return 0


def check_real_config(path: Path) -> int:
    cfg = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(cfg, dict):
        raise ValueError("real config must contain a YAML mapping")
    required = {
        "go2": ("network_interface", "robot_model", "firmware", "low_level_mode"),
        "nero": ("host", "can_interface", "firmware", "joint_order", "joint_limits_rad"),
        "safety": ("confirmed_go2_stop_behavior", "confirmed_nero_stop_behavior"),
    }
    missing = [
        f"{section}.{key}"
        for section, keys in required.items()
        for key in keys
        if key not in cfg.get(section, {}) or _is_unconfirmed(cfg[section][key])
    ]
    if missing:
        raise ValueError("confirm these real hardware settings first: " + ", ".join(missing))
    go2 = cfg["go2"]
    if type(go2.get("dds_domain")) is not int or go2["dds_domain"] < 0:
        raise ValueError("go2.dds_domain must be a non-negative integer")
    indices = go2.get("motor_indices")
    if (
        not isinstance(indices, list) or len(indices) != 12
        or any(type(index) is not int or not 0 <= index < 20 for index in indices)
        or len(set(indices)) != 12
    ):
        raise ValueError("go2.motor_indices must contain 12 unique indices in [0, 19]")
    policy = cfg.get("policy", {})
    if policy.get("observation_size") != 219 or policy.get("output_size") != 19:
        raise ValueError("policy must match the current 219-input, 19-output model")
    if policy.get("controlled_outputs") != 12:
        raise ValueError("only the first 12 policy outputs may control Go2 leg joints")
    safety = cfg["safety"]
    if safety.get("enable_motion") is not False:
        raise ValueError("real motion is not enabled by this deployment entry point")
    limits = cfg["nero"]["joint_limits_rad"]
    if len(limits) != 7 or any(
        not isinstance(pair, list) or len(pair) != 2
        or any(not isinstance(value, (int, float)) or not np.isfinite(value) for value in pair)
        or pair[0] >= pair[1]
        for pair in limits
    ):
        raise ValueError("nero.joint_limits_rad must contain 7 confirmed [min, max] pairs")
    print(f"Real hardware configuration is complete: {path}")
    print("This validates settings only. Motion output remains unavailable until the real backends are commissioned.")
    return 0


def _is_unconfirmed(value) -> bool:
    if isinstance(value, str):
        return not value.strip() or "REPLACE" in value
    return value is None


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
