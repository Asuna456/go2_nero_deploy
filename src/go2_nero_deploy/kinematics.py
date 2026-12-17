"""NERO WBC geometry shared by the Isaac trainer and MuJoCo policy runner."""

import math

import torch


# FK of go2_nero.urdf at q=[0,0,0,1.22,0,0,1.31]. The shoulder uses
# link0 axes and joint1's origin, so joint1 motion cannot rotate a goal.
SHOULDER_HEIGHT = 0.138
HOME_X = -0.36696577
HOME_Y = 0.00000059
HOME_EE_HEIGHT_ABOVE_TRUNK = 0.47258797
# q_aim(home)^-1 * q_tool(home), in wxyz order.
TOOL_OFFSET = (0.000001473, 0.999884995, 0.000000748, 0.015165424)


def target_in_mount(xyz, mount_pos_w, mount_quat_w):
    """Resolve mount-local XY and absolute world Z into mount-local XYZ."""
    w, qx, qy, qz = mount_quat_w.unbind(-1)
    x, y, height = xyz.unbind(-1)
    rz0 = 2 * (qx * qz - w * qy)
    rz1 = 2 * (qy * qz + w * qx)
    rz2 = 1 - 2 * (qx.square() + qy.square())
    # A sideways mount has no unique solution. Keep commands finite through
    # resets after a fall; valid WBC poses terminate before reaching this tilt.
    denom = torch.where(rz2 >= 0, rz2.clamp_min(1e-5), rz2.clamp_max(-1e-5))
    z = (height - mount_pos_w[..., 2] - rz0 * x - rz1 * y) / denom
    return torch.stack((x, y, z), dim=-1)


def make_ee_pose_command(xyz, mount_pos_w, mount_quat_w, rpy_offset=None):
    """Return [mount x, mount y, world z, tool qw, qx, qy, qz]."""
    x, y, z = target_in_mount(xyz, mount_pos_w, mount_quat_w).unbind(-1)
    # The entire workspace is on the negative-x side. Use a continuous yaw
    # branch around pi so crossing y=0 also preserves the quaternion signal.
    yaw = math.pi + torch.atan2(-y, -x)
    pitch = -torch.atan2(z - SHOULDER_HEIGHT, torch.hypot(x, y))
    roll = torch.zeros_like(pitch)
    if rpy_offset is not None:
        dr, dp, dy = rpy_offset.unbind(-1)
        roll, pitch, yaw = dr, pitch + dp, yaw + dy
    # 2026-11-27: lower bound -85deg -> -135deg. aim pitch goes down to -85deg, and the
    # -90deg offset needed to level the tool would otherwise be cut off by the clamp.
    # Upper bound stays +60deg.
    pitch = pitch.clamp(math.radians(-135), math.radians(60))
    cr, sr = (roll / 2).cos(), (roll / 2).sin()
    cp, sp = (pitch / 2).cos(), (pitch / 2).sin()
    cy, sy = (yaw / 2).cos(), (yaw / 2).sin()
    w = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    ow, ox, oy, oz = TOOL_OFFSET
    quat = torch.stack(
        (
            w * ow - qx * ox - qy * oy - qz * oz,
            w * ox + qx * ow + qy * oz - qz * oy,
            w * oy - qx * oz + qy * ow + qz * ox,
            w * oz + qx * oy - qy * ox + qz * ow,
        ),
        dim=-1,
    )
    return torch.cat((xyz, quat), dim=-1)
