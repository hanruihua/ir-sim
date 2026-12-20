"""Batched dash commands for the four supported kinematics."""

import torch

from irsim.gpu._geometry import wrap_to_pi as _wrap
from irsim.gpu._state import current_goal


def dash_velocity(env):
    """Command tensor (B, n_obj, 3), zero for objects without a dash goal."""
    B, n_obj = env.B, env.n_obj
    cmd = torch.zeros(B, n_obj, 3, dtype=env.dtype, device=env.device)
    if not bool(env.dash.any()):
        return cmd
    goal = current_goal(env)
    has_goal = env.n_goals > 0
    d = goal[..., :2] - env.state[..., :2]
    dist = torch.sqrt(d[..., 0] ** 2 + d[..., 1] ** 2)
    radian = torch.atan2(d[..., 1], d[..., 0])
    theta = env.state[..., 2]
    diff = _wrap(radian - theta)
    thr, tol = env.goal_threshold[None], env.angle_tolerance[None]
    vmax = env.vel_max[None]
    kin = env.kin[None]

    def ramp(
        err, a, limit
    ):  # largest turn rate from which the object still stops inside the tolerance
        finite = torch.isfinite(a) & (a > 0)
        a_safe = torch.where(finite, a, torch.ones_like(a))
        a_dt = a_safe * env.dt
        lim = -a_dt + torch.sqrt(
            torch.clamp(a_dt**2 + 2.0 * a_safe * (err.abs() - tol), min=0.0)
        )
        return torch.where(
            finite, torch.minimum(limit.abs(), lim), limit.abs().expand_as(lim)
        )

    # diff: turn towards the goal, speed scaled by the heading error
    far = dist >= thr
    lin = vmax[..., 0] * torch.cos(diff)
    ang = torch.where(
        diff.abs() < tol,
        torch.zeros_like(diff),
        torch.sign(diff)
        * ramp(diff, env.acce[None, :, 1].expand(B, n_obj), vmax[..., 1]),
    )
    v_diff = torch.stack(
        (
            torch.where(far, lin, torch.zeros_like(lin)),
            torch.where(far, ang, torch.zeros_like(ang)),
            torch.zeros_like(lin),
        ),
        -1,
    )
    # omni / omni_angular: head for the goal in the body frame
    out = dist > thr
    fwd = torch.where(out, vmax[..., 0] * torch.cos(diff), torch.zeros_like(diff))
    lat = torch.where(out, vmax[..., 1] * torch.sin(diff), torch.zeros_like(diff))
    v_omni = torch.stack((fwd, lat, torch.zeros_like(fwd)), -1)
    goal_theta = torch.where(env.goal_dim > 2, goal[..., 2], theta)
    yaw_err = _wrap(torch.where(out, radian, goal_theta) - theta)
    yaw = torch.where(
        yaw_err.abs() <= tol,
        torch.zeros_like(yaw_err),
        torch.sign(yaw_err)
        * ramp(yaw_err, env.acce[None, :, 2].expand(B, n_obj), vmax[..., 2]),
    )
    v_oa = torch.stack((fwd, lat, yaw), -1)
    # acker: full speed, steer by the heading error
    steer_err = torch.where(diff.abs() < tol, torch.zeros_like(diff), diff)
    steer = torch.minimum(torch.maximum(steer_err, -vmax[..., 1]), vmax[..., 1])
    v_ack = torch.stack(
        (
            torch.where(far, vmax[..., 0].expand(B, n_obj), torch.zeros_like(diff)),
            torch.where(far, steer, torch.zeros_like(steer)),
            torch.zeros_like(diff),
        ),
        -1,
    )
    k = kin[..., None]
    beh = torch.where(
        k == 1,
        v_diff,
        torch.where(k == 2, v_omni, torch.where(k == 3, v_oa, v_ack)),
    )
    return torch.where((env.dash[None] & has_goal)[..., None], beh, cmd)
