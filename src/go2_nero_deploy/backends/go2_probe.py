"""Read-only Unitree DDS inspection for a directly connected Go2."""

from __future__ import annotations

from dataclasses import dataclass
from threading import Event, Lock
from time import monotonic

import numpy as np


@dataclass(frozen=True)
class Go2Snapshot:
    received_at: float
    q: np.ndarray
    dq: np.ndarray
    quaternion_wxyz: np.ndarray
    gyro_xyz: np.ndarray
    battery_percent: int | None


class Go2ReadOnlyProbe:
    """Subscribes to ``rt/lowstate`` and never creates a command publisher."""

    def __init__(self, network_interface: str, dds_domain: int = 0):
        if not network_interface or dds_domain < 0:
            raise ValueError("network interface and non-negative DDS domain are required")

        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_

        self._lock = Lock()
        self._received = Event()
        self._snapshot: Go2Snapshot | None = None
        ChannelFactoryInitialize(dds_domain, network_interface)
        self._subscriber = ChannelSubscriber("rt/lowstate", LowState_)
        self._subscriber.Init(self._on_state, 10)

    def _on_state(self, message) -> None:
        motors = message.motor_state
        battery = getattr(message, "bms_state", None)
        percent = getattr(battery, "soc", None) if battery is not None else None
        snapshot = Go2Snapshot(
            received_at=monotonic(),
            q=np.asarray([motor.q for motor in motors], dtype=np.float64),
            dq=np.asarray([motor.dq for motor in motors], dtype=np.float64),
            quaternion_wxyz=np.asarray(message.imu_state.quaternion, dtype=np.float64),
            gyro_xyz=np.asarray(message.imu_state.gyroscope, dtype=np.float64),
            battery_percent=int(percent) if percent is not None else None,
        )
        with self._lock:
            self._snapshot = snapshot
            self._received.set()

    def wait_for_state(self, timeout: float = 5.0) -> Go2Snapshot:
        if timeout <= 0:
            raise ValueError("timeout must be positive")
        if not self._received.wait(timeout):
            raise TimeoutError("no rt/lowstate received; check interface, subnet and DDS domain")
        with self._lock:
            assert self._snapshot is not None
            snapshot = self._snapshot
        if snapshot.q.size < 12 or snapshot.dq.size < 12:
            raise RuntimeError(f"expected at least 12 motor states, received {snapshot.q.size}")
        if snapshot.quaternion_wxyz.shape != (4,) or snapshot.gyro_xyz.shape != (3,):
            raise RuntimeError("Go2 IMU fields have unexpected dimensions")
        if not all(np.isfinite(values).all() for values in (
            snapshot.q, snapshot.dq, snapshot.quaternion_wxyz, snapshot.gyro_xyz
        )):
            raise RuntimeError("Go2 feedback contains non-finite values")
        age = monotonic() - snapshot.received_at
        if age > min(timeout, 0.5):
            raise TimeoutError(f"last Go2 feedback is stale ({age:.3f} s)")
        return snapshot
