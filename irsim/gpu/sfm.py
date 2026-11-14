"""Batched port of the Social Force Model behaviours (``irsim.lib.algorithm.social_force_model`` and its callers).

Two forms exist on the CPU and both are reproduced:

* ``behavior: {name: sfm}`` on an object (``beh_diff_sfm`` / ``beh_omni_sfm``): the object reads the other objects
  when it is its turn in the step, like ``rvo`` (:func:`sfm_velocity`);
* ``group_behavior: {name: sfm}`` on a group (``SfmGroupBehavior``): every member is evaluated from the state at
  the start of the step, with the optional social-group forces of Moussaid et al. 2010 - coherence, repulsion
  and gaze (:func:`sfm_group_velocity`).

Both sum the same three forces (:func:`_velocity`): relaxation towards the desired velocity, the anisotropic
repulsion of Moussaid-Helbing 2009 from the other objects taken as discs at their centroids, and the
Helbing-Molnar 1995 repulsion from every line-string segment within ``5 * sigma_obstacle``. The forces are
smooth functions of the state, so the result follows the CPU to rounding (unlike ``rvo`` there is no sample to
pick).
"""

from __future__ import annotations

import math

import torch

from irsim.gpu.rvo import _wrap, velocity_xy

# order of the per-object / per-group parameter rows built by ``spec_from_env``
PARAMS = (
    "vmax", "neighbor_threshold", "relaxation_time", "force_factor_desired", "force_factor_social",
    "force_factor_obstacle", "sigma_obstacle", "lambda_importance", "gamma", "n_angular", "n_velocity",
    "safety_radius",
)  # fmt: skip
DEFAULTS = (1.5, 10.0, 0.5, 1.0, 2.1, 10.0, 0.8, 2.0, 0.35, 2.0, 3.0, 0.0)
GROUP_PARAMS = (
    "force_factor_coherence", "force_factor_group_repulsion", "group_repulsion_threshold", "force_factor_gaze",
    "gaze_vision_angle",
)  # fmt: skip
GROUP_DEFAULTS = (2.0, 1.0, None, 3.0, 90.0)


def read_params(cfg, name):
    """Parameter row of one ``sfm`` configuration, checked as the CPU classes check it."""
    row = [
        float(cfg.get(key, default))
        for key, default in zip(PARAMS, DEFAULTS, strict=True)
    ]
    for key in ("relaxation_time", "gamma", "sigma_obstacle"):
        if row[PARAMS.index(key)] <= 0.0:
            raise ValueError(
                f"{key} must be > 0, got {row[PARAMS.index(key)]} ({name})"
            )
    return row


def _desired(env, idx, vmax):
    """Desired velocity ``(B, A, 2)``: ``ObjectBase.desired_omni_vel`` rescaled to ``vmax`` along its direction."""
    st = env.state[:, idx]
    goal = torch.gather(
        env.goals, 2, env.goal_index[..., None, None].expand(-1, -1, 1, 3)
    )[:, :, 0][:, idx]
    has_goal = (env.n_goals > 0)[:, idx]
    gx, gy = goal[..., 0] - st[..., 0], goal[..., 1] - st[..., 1]
    far = (torch.sqrt(gx * gx + gy * gy) > 0.1) & has_goal
    bearing = torch.atan2(gy, gx)
    kin = env.kin[idx]
    sx = env.vel_max[idx, 0][None]
    sy = torch.where((kin == 1) | (kin == 4), env.vel_max[idx, 0], env.vel_max[idx, 1])[
        None
    ]
    zero = torch.zeros_like(gx)
    vx = torch.where(far, sx * torch.cos(bearing), zero)
    vy = torch.where(far, sy * torch.sin(bearing), zero)
    norm = torch.sqrt(vx * vx + vy * vy)
    moving = norm > 1e-9
    safe = torch.where(moving, norm, torch.ones_like(norm))
    vx = torch.where(moving, vmax[None] * vx / safe, vx)
    vy = torch.where(moving, vmax[None] * vy / safe, vy)
    return torch.stack((vx, vy), -1), has_goal


def _velocity(env, idx, par, disc_mask, seg_mask, inclusive, extra=None):
    """World-frame velocity ``(B, A, 2)`` after one SFM step for the objects ``idx (A,)``.

    ``par (A, 12)`` in the order of :data:`PARAMS`; ``disc_mask (A, n_obj)`` the objects each one reads as discs;
    ``seg_mask (A, L)`` the line-string segments; ``inclusive``: a neighbour exactly at the range counts (the
    group form) or not (the object form); ``extra (B, A, 2)``: further accelerations (the group forces).
    """
    p = {name: par[:, k][None] for k, name in enumerate(PARAMS)}  # each (1, A)

    def norm(a, b):
        """Length of ``(a, b)`` as the CPU form computes it: ``numpy.hypot`` in the group solver, ``sqrt`` of the
        sum of squares in the object one. The two differ in the last bit, and for a neighbour straight ahead
        (both at rest, as at the first step) that bit decides to which side the sideways force points."""
        return torch.hypot(a, b) if inclusive else torch.sqrt(a * a + b * b)

    st = env.state[:, idx]
    x, y = st[..., 0], st[..., 1]
    vxy = velocity_xy(env)
    vx, vy = vxy[:, idx, 0], vxy[:, idx, 1]
    r = env.obj_radius[:, idx] + 0.1  # radius_extend
    des, _ = _desired(env, idx, par[:, 0])
    tau = p["relaxation_time"]
    ax = p["force_factor_desired"] * (des[..., 0] - vx) / tau
    ay = p["force_factor_desired"] * (des[..., 1] - vy) / tau

    # social force from the discs
    cen = env.centroids()
    if inclusive:  # the group solver takes its members where their states are, the outside objects by centroid
        cen = cen.clone()
        cen[:, idx] = st[..., :2]
    dx = cen[:, None, :, 0] - x[..., None]  # (B, A, n_obj)
    dy = cen[:, None, :, 1] - y[..., None]
    dist = norm(dx, dy)
    rng = p["neighbor_threshold"][..., None]
    near = (
        (dist <= rng)
        if inclusive
        else ((dx * dx + dy * dy < rng * rng) & (dist <= rng))
    )
    valid = disc_mask[None] & (dist >= 1e-6) & near
    one = torch.ones_like(dist)
    safe_d = torch.where(valid, dist, one)
    dhx, dhy = dx / safe_d, dy / safe_d
    lam = p["lambda_importance"][..., None]
    tx = lam * (vx[..., None] - vxy[:, None, :, 0]) + dhx
    ty = lam * (vy[..., None] - vxy[:, None, :, 1]) + dhy
    t_norm = norm(tx, ty)
    valid = valid & (t_norm >= 1e-9)
    safe_t = torch.where(valid, t_norm, one)
    thx, thy = tx / safe_t, ty / safe_t
    b = p["gamma"][..., None] * safe_t
    theta = torch.atan2(thx * dhy - thy * dhx, thx * dhx + thy * dhy)
    gap = torch.clamp(dist - 2.0 * p["safety_radius"][..., None], min=0.0)
    decay = -gap / b
    f_v = -torch.exp(decay - (p["n_velocity"][..., None] * b * theta) ** 2)
    f_a = -torch.sign(theta) * torch.exp(
        decay - (p["n_angular"][..., None] * b * theta) ** 2
    )
    zero = torch.zeros_like(dist)
    fsx = torch.where(valid, f_v * thx - f_a * thy, zero).sum(-1)
    fsy = torch.where(valid, f_v * thy + f_a * thx, zero).sum(-1)
    ax = ax + p["force_factor_social"] * fsx
    ay = ay + p["force_factor_social"] * fsy

    # obstacle force from the line-string segments
    L = env.line_seg_index.shape[0]
    if L:
        a = env.transform_points(
            env.seg_obj[env.line_seg_index], env.seg_a_local[:, env.line_seg_index]
        )
        e = env.transform_points(
            env.seg_obj[env.line_seg_index], env.seg_b_local[:, env.line_seg_index]
        )
        ax1, ay1 = a[:, None, :, 0], a[:, None, :, 1]  # (B, 1, L)
        abx, aby = e[:, None, :, 0] - ax1, e[:, None, :, 1] - ay1
        l2 = abx * abx + aby * aby
        degenerate = l2 < 1e-12
        apx, apy = x[..., None] - ax1, y[..., None] - ay1  # (B, A, L)
        t = (apx * abx + apy * aby) / torch.where(degenerate, torch.ones_like(l2), l2)
        t = torch.clamp(torch.where(degenerate, torch.zeros_like(t), t), 0.0, 1.0)
        ddx, ddy = x[..., None] - (ax1 + t * abx), y[..., None] - (ay1 + t * aby)
        dc = norm(ddx, ddy)
        within = seg_mask[None] & (
            dc <= 5.0 * p["sigma_obstacle"][..., None] + r[..., None]
        )
        overlap = within & (dc < 1e-9)
        regular = within & ~overlap
        amount = torch.exp(
            -torch.clamp(dc - r[..., None], min=0.0) / p["sigma_obstacle"][..., None]
        )
        scale = torch.where(
            regular,
            amount / torch.where(regular, dc, torch.ones_like(dc)),
            torch.zeros_like(dc),
        )
        ax = ax + p["force_factor_obstacle"] * (
            (scale * ddx).sum(-1) + overlap.sum(-1).to(dc.dtype)
        )
        ay = ay + p["force_factor_obstacle"] * (scale * ddy).sum(-1)
    if extra is not None:
        ax, ay = ax + extra[..., 0], ay + extra[..., 1]

    nvx, nvy = vx + env.dt * ax, vy + env.dt * ay
    speed = norm(nvx, nvy)
    over = (speed > p["vmax"]) & (speed > 1e-9)
    scale = torch.where(
        over,
        p["vmax"] / torch.where(over, speed, torch.ones_like(speed)),
        torch.ones_like(speed),
    )
    return torch.stack((nvx * scale, nvy * scale), -1)


def _to_command(env, idx, world):
    """World velocity ``(B, A, 2)`` -> command ``(B, A, 3)`` of the kinematics (``vel_world2omni`` /
    ``vel_world2diff`` with the tight tracking the SFM behaviours ask for)."""
    th = env.state[:, idx, 2]
    wx, wy = world[..., 0], world[..., 1]
    zero = torch.zeros_like(wx)
    c, s = torch.cos(th), torch.sin(th)
    omni = torch.stack((wx * c + wy * s, -wx * s + wy * c, zero), -1)
    # the angular limit is the upper end of the velocity range, acceleration window included
    w_max = torch.minimum(env.vel_max, env.velocity + env.acce * env.dt)[:, idx, 1]
    speed = torch.sqrt(wx * wx + wy * wy)
    d = _wrap(th - torch.atan2(wy, wx))
    w = -d / env.dt
    w = torch.where(w > w_max, w_max, w)
    w = torch.where(w < -w_max, -w_max, w)
    w = torch.where(d.abs() < 0.02, zero, w)
    v = torch.clamp(speed * torch.cos(d), min=0.0)
    still = speed <= 0.02
    diff = torch.stack(
        (torch.where(still, zero, v), torch.where(still, zero, w), zero), -1
    )
    kin = env.kin[idx][None, :, None]
    raw = torch.stack((wx, wy, zero), -1)
    return torch.where(kin == 1, diff, torch.where(kin == 2, omni, raw))


def sfm_velocity(env, sel=None):
    """Commands ``(B, A, 3)`` of the objects with ``behavior: {name: sfm}``; ``sel``: positions in ``env.sfm_obj``."""
    pick = (lambda t: t) if sel is None else (lambda t: t[sel])
    idx = pick(env.sfm_obj)
    world = _velocity(
        env,
        idx,
        pick(env.sfm_par),
        pick(env.sfm_disc_mask),
        pick(env.sfm_seg_mask),
        False,
    )
    out = _to_command(env, idx, world)
    has_goal = (env.n_goals > 0)[:, idx]
    return torch.where(
        has_goal[..., None], out, torch.zeros_like(out)
    )  # no goal: the behaviour waits


def _group_forces(env, g):
    """Coherence, repulsion and gaze accelerations ``(B, M, 2)`` of one group's social groups, already weighted."""
    idx = g["members"]
    pos = env.state[:, idx, :2]
    vel = velocity_xy(env)[:, idx]
    radius = env.obj_radius[:, idx] + 0.1
    same = g[
        "same"
    ]  # (M, M): in the same social group (the diagonal included), False for the others
    grouped = g["grouped"]  # (M,)
    size = same.sum(-1).clamp(min=1).to(pos.dtype)  # (M,)
    w = same.to(pos.dtype)
    mean = torch.einsum("ij,bjk->bik", w, pos) / size[None, :, None]
    # coherence
    rel = mean - pos
    dist = torch.sqrt(rel[..., 0] ** 2 + rel[..., 1] ** 2)
    soft = (torch.tanh(dist - (size[None] - 1.0) / 2.0) + 1.0) / 2.0
    force = g["coherence"] * rel * soft[..., None]
    # repulsion between members that are too close
    diff = pos[:, :, None] - pos[:, None]  # (B, M, M, 2)
    dd = torch.sqrt(diff[..., 0] ** 2 + diff[..., 1] ** 2)
    limit = (
        radius[:, :, None] + radius[:, None]
        if g["threshold"] is None
        else g["threshold"]
    )
    off_diagonal = ~torch.eye(idx.shape[0], dtype=torch.bool, device=pos.device)
    close = (dd < limit) & (same & off_diagonal)[None]
    force = force + g["repulsion"] * (diff * close[..., None]).sum(2)
    # gaze: brake when the others of the group are out of view
    others = (size[None, :, None] * mean - pos) / (size[None, :, None] - 1.0).clamp(
        min=1.0
    )
    rel = others - pos
    speed = torch.sqrt(vel[..., 0] ** 2 + vel[..., 1] ** 2)
    rel_dist = torch.sqrt(rel[..., 0] ** 2 + rel[..., 1] ** 2)
    ok = (speed > 1e-9) & (rel_dist > 1e-9)
    cos_phi = (vel * rel).sum(-1) / torch.where(
        ok, speed * rel_dist, torch.ones_like(speed)
    )
    phi = torch.acos(torch.clamp(cos_phi, -1.0, 1.0))
    rotation = torch.where(
        ok, torch.clamp(phi - math.radians(g["vision"]), min=0.0), torch.zeros_like(phi)
    )
    force = force - g["gaze"] * rotation[..., None] * vel
    return torch.where(grouped[None, :, None], force, torch.zeros_like(force))


def sfm_group_velocity(env, g):
    """Commands ``(B, M, 3)`` of the members of one ``group_behavior: {name: sfm}`` group."""
    idx = g["members"]
    extra = _group_forces(env, g) if g["has_social"] else None
    world = _velocity(env, idx, g["par"], g["disc_mask"], g["seg_mask"], True, extra)
    return _to_command(env, idx, world)
