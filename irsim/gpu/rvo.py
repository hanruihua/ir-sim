"""Batched port of the ``rvo`` behaviour (``irsim.lib.algorithm.rvo`` and its callers).

For every object that runs ``behavior: {name: rvo}`` (kinematics ``diff`` or ``omni``) this reproduces
``beh_diff_rvo`` / ``beh_omni_rvo``: the neighbours are the other objects as discs at their centroids
(radius + 0.1) within ``neighbor_threshold``, line-string obstacles contribute one cone per segment, the
velocity-obstacle cones of the modes ``rvo`` / ``hrvo`` / ``vo`` are built, the reachable velocities are sampled
every 0.05 inside the acceleration window, and the sample outside every cone that is closest to the desired
velocity is chosen (or, when none is outside, the one with the smallest time-to-collision penalty).

The same formulas are evaluated in the same order as on the CPU (the sample grid is filled with the rounding of
``numpy.arange``), so in float64 on the CPU device the selected velocity is the CPU's sample at every step of the
tests. CUDA rounds ``hypot``, ``atan2``, ``asin`` and ``cos`` differently in the last bit, so among samples whose
cost is equal up to rounding it can select another one (2 of 2,100 decisions where robots are driven through the
pedestrians, none in an avoidance scene); float32 moves the sample grid itself, and such a world follows the same
rule without repeating the CPU trajectory.

``BatchEnv`` calls this once per object (``reactive_update="sequential"``, the CPU's object-by-object step) or
once for all of them (``"synchronous"``, every object decides from the state at the start of the step).
"""

from __future__ import annotations

import math

import torch

STEP = 0.05  # spacing of the candidate velocities (reciprocal_vel_obs._axis_candidates)
MODES = {"rvo": 0, "hrvo": 1, "vo": 2}
ROLES = {"all": 0, "robot": 1, "obstacle": 2}


def _wrap(theta):
    return torch.remainder(theta + math.pi, 2 * math.pi) - math.pi


def velocity_xy(env):
    """World-frame velocity ``(B, n_obj, 2)`` of every object (``KinematicsHandler.velocity_to_xy``)."""
    v, th = env.velocity, env.state[..., 2]
    c, s = torch.cos(th), torch.sin(th)
    kin = env.kin[None]
    body = (kin == 2) | (kin == 3)
    vx = torch.where(body, v[..., 0] * c - v[..., 1] * s, v[..., 0] * c)
    vy = torch.where(body, v[..., 0] * s + v[..., 1] * c, v[..., 0] * s)
    wheel = ((kin > 0) & (kin != 5))[
        ..., None
    ]  # 5: a pushed body, whose velocity is in the world frame
    return torch.where(wheel, torch.stack((vx, vy), -1), v[..., :2])


def _axis(cur, acce, vmax, n_max):
    """Candidates along one axis: ``(values (R, n_max), count (R,))``."""
    low = torch.maximum(cur - acce, -vmax)
    high = torch.minimum(cur + acce, vmax)
    single = high <= low
    count = torch.where(
        single, torch.ones_like(low), torch.ceil((high - low) / STEP)
    ).long()
    k = torch.arange(n_max, device=cur.device, dtype=cur.dtype)[None]
    # numpy.arange fills ``start + k * ((start + step) - start)``; the same rounding keeps the samples identical
    delta = (low + STEP) - low
    values = torch.where(
        single[:, None],
        torch.minimum(torch.maximum(cur, -vmax), vmax)[:, None].expand(-1, n_max),
        low[:, None] + k * delta[:, None],
    )
    return values, count.clamp(max=n_max)


def rvo_velocity(env, sel=None):
    """Commands ``(B, A, 3)`` of the rvo objects, in the format of their kinematics.

    ``sel``: positions in ``env.rvo_obj`` of the objects to compute (default: all of them). The state and the
    velocity of every object are read from ``env.state`` and ``env.velocity`` as they are at the call.
    """
    pick = (lambda t: t) if sel is None else (lambda t: t[sel])
    idx = pick(env.rvo_obj)
    p_vxmax, p_vymax, p_acce = (
        pick(env.rvo_vxmax),
        pick(env.rvo_vymax),
        pick(env.rvo_acce),
    )
    p_factor, p_thr, p_mode = (
        pick(env.rvo_factor),
        pick(env.rvo_threshold),
        pick(env.rvo_mode),
    )
    disc_mask, seg_mask = pick(env.rvo_disc_mask), pick(env.rvo_seg_mask)
    B, A, dev, dtype = env.B, idx.shape[0], env.device, env.dtype
    st = env.state[:, idx]
    x, y, th = st[..., 0], st[..., 1], st[..., 2]
    vxy = velocity_xy(env)
    vx, vy = vxy[:, idx, 0], vxy[:, idx, 1]
    radius = env.obj_radius + 0.1  # radius_extend, (B, n_obj)
    r = radius[:, idx]

    # desired velocity, ObjectBase.desired_omni_vel (its own 0.1 m threshold)
    goal = torch.gather(
        env.goals, 2, env.goal_index[..., None, None].expand(-1, -1, 1, 3)
    )[:, :, 0][:, idx]
    has_goal = (env.n_goals > 0)[:, idx]
    gx, gy = goal[..., 0] - x, goal[..., 1] - y
    far = torch.sqrt(gx * gx + gy * gy) > 0.1
    bearing = torch.atan2(gy, gx)
    sx = env.vel_max[idx, 0][None]
    sy = torch.where(
        (env.kin[idx] == 1) | (env.kin[idx] == 4),
        env.vel_max[idx, 0],
        env.vel_max[idx, 1],
    )[None]
    zero = torch.zeros_like(x)
    vdx = torch.where(far & has_goal, sx * torch.cos(bearing), zero)
    vdy = torch.where(far & has_goal, sy * torch.sin(bearing), zero)

    # neighbours: discs at the centroids of the other objects, inside the threshold
    cen = env.centroids()  # (B, n_obj, 2)
    dx = cen[:, None, :, 0] - x[..., None]  # (B, A, n_obj)
    dy = cen[:, None, :, 1] - y[..., None]
    dist2 = dx * dx + dy * dy
    thr = p_thr[None, :, None]
    nb = disc_mask[None] & (dist2 < thr * thr)  # (B, A, n_obj)
    mvx, mvy = vxy[:, None, :, 0], vxy[:, None, :, 1]
    comb = r[..., None] + radius[:, None]
    dis_mr = torch.sqrt(dist2)
    angle = torch.atan2(dy, dx)
    dis_c = torch.where(dis_mr < comb, comb, dis_mr)
    half = torch.asin(torch.clamp(comb / dis_c, -1.0, 1.0))
    left, right = angle + half, angle - half
    rvo_ax, rvo_ay = (vx[..., None] + mvx) / 2, (vy[..., None] + mvy) / 2
    # hybrid apex (config_hrvo_mode)
    dis_rv = torch.hypot(rvo_ax - mvx, rvo_ay - mvy)
    rad_rv = torch.atan2(rvo_ay - mvy, rvo_ax - mvx)
    temp = math.pi - 2 * half
    temp = torch.where(temp == 0, temp + 0.01, temp)
    dis_diff = dis_rv * torch.sin(left - rad_rv) / torch.sin(temp)
    cur_x, cur_y = vx[..., None] - rvo_ax, vy[..., None] - rvo_ay
    cl_cross = dx * cur_y - cur_x * dy
    hx = torch.where(
        cl_cross <= 0,
        rvo_ax - dis_diff * torch.cos(right),
        mvx + dis_diff * torch.cos(right),
    )
    hy = torch.where(
        cl_cross <= 0,
        rvo_ay - dis_diff * torch.sin(right),
        mvy + dis_diff * torch.sin(right),
    )
    mode = p_mode[None, :, None]
    apex_x = torch.where(
        mode == 0, rvo_ax, torch.where(mode == 1, hx, mvx.expand_as(rvo_ax))
    )
    apex_y = torch.where(
        mode == 0, rvo_ay, torch.where(mode == 1, hy, mvy.expand_as(rvo_ay))
    )
    cone = [
        apex_x,
        apex_y,
        torch.cos(left),
        torch.sin(left),
        torch.cos(right),
        torch.sin(right),
    ]
    cone_ok = nb

    # line-string obstacles: one static cone per segment (config_vo_lines)
    L = env.line_seg_index.shape[0]
    if L:
        a = env.transform_points(
            env.seg_obj[env.line_seg_index], env.seg_a_local[:, env.line_seg_index]
        )
        b = env.transform_points(
            env.seg_obj[env.line_seg_index], env.seg_b_local[:, env.line_seg_index]
        )
        x1, y1, x2, y2 = (
            a[:, None, :, 0],
            a[:, None, :, 1],
            b[:, None, :, 0],
            b[:, None, :, 1],
        )  # (B, 1, L)
        ex, ey = x[..., None], y[..., None]
        sdx, sdy = x2 - x1, y2 - y1
        len2 = sdx * sdx + sdy * sdy
        seg_ok = seg_mask[None] & (len2 >= 1e-12)
        a1, a2 = torch.atan2(y1 - ey, x1 - ex), torch.atan2(y2 - ey, x2 - ex)
        d1 = torch.sqrt((x1 - ex) ** 2 + (y1 - ey) ** 2)
        d2 = torch.sqrt((x2 - ex) ** 2 + (y2 - ey) ** 2)
        rr = r[..., None]
        half_pi = torch.full_like(d1, math.pi / 2)
        e1 = torch.where(
            d1 > 1e-6,
            torch.asin(torch.clamp(rr / torch.maximum(d1, rr), max=1.0)),
            half_pi,
        )
        e2 = torch.where(
            d2 > 1e-6,
            torch.asin(torch.clamp(rr / torch.maximum(d2, rr), max=1.0)),
            half_pi,
        )
        turn = torch.atan2(torch.sin(a2 - a1), torch.cos(a2 - a1))
        l_ang = torch.where(turn >= 0, a2 + e2, a1 + e1)
        r_ang = torch.where(turn >= 0, a1 - e1, a2 - e2)
        zl = torch.zeros_like(l_ang)
        line = [
            zl,
            zl,
            torch.cos(l_ang),
            torch.sin(l_ang),
            torch.cos(r_ang),
            torch.sin(r_ang),
        ]
        cone = [torch.cat((c, ln), -1) for c, ln in zip(cone, line, strict=True)]
        cone_ok = torch.cat((nb, seg_ok.expand(B, A, L)), -1)
        seg = (
            x1.expand(B, A, L),
            y1.expand(B, A, L),
            x2.expand(B, A, L),
            y2.expand(B, A, L),
        )
    n_cone = cone_ok.shape[-1]

    # candidate velocities, one row per (world, ego)
    R = B * A
    flat = lambda t: t.reshape(R, *t.shape[2:])  # noqa: E731
    acce = p_acce[None].expand(B, A).reshape(R)
    n_max = env.rvo_n_max
    vxs, nx = _axis(flat(vx), acce, p_vxmax[None].expand(B, A).reshape(R), n_max)
    vys, ny = _axis(flat(vy), acce, p_vymax[None].expand(B, A).reshape(R), n_max)
    k = torch.arange(n_max, device=dev)
    cand_ok = (
        (k[None, :, None] < nx[:, None, None]) & (k[None, None, :] < ny[:, None, None])
    ).reshape(R, -1)
    cvx = (
        vxs[:, :, None].expand(-1, -1, n_max).reshape(R, -1)
    )  # "ij" order: vx major, vy minor
    cvy = vys[:, None, :].expand(-1, n_max, -1).reshape(R, -1)
    des_x, des_y = flat(vdx)[:, None], flat(vdy)[:, None]
    dist_des = torch.hypot(cvx - des_x, cvy - des_y)
    cone = [flat(c) for c in cone]
    cone_ok_f = flat(cone_ok)
    inf = torch.full((), float("inf"), dtype=dtype, device=dev)
    chosen = torch.zeros(R, dtype=torch.long, device=dev)
    n_cand = cvx.shape[1]
    rows = max(1, env.chunk_elements // max(1, n_cand * max(n_cone, 1)))
    ex_f, ey_f, r_f, vx_f, vy_f = flat(x), flat(y), flat(r), flat(vx), flat(vy)
    for p0 in range(0, R, rows):
        sl = slice(p0, p0 + rows)
        ax, ay, lx, ly, rx, ry = (c[sl][:, None] for c in cone)  # (rows, 1, n_cone)
        rel_x, rel_y = cvx[sl][:, :, None] - ax, cvy[sl][:, :, None] - ay
        inside = (
            (lx * rel_y - rel_x * ly <= 0)
            & (rx * rel_y - rel_x * ry >= 0)
            & cone_ok_f[sl][:, None]
        )
        outside = cand_ok[sl] & ~inside.any(-1)
        free = torch.where(outside, dist_des[sl], inf)
        # fallback: time-to-collision penalty over the neighbours and segments (penalties)
        ok = flat(nb)[sl][:, None]  # (rows, 1, n_obj)
        d2 = flat(dist2)[sl][:, None]
        dis_vel = torch.sqrt(torch.clamp(d2 - flat(comb)[sl][:, None] ** 2, min=0.0))
        tx = (
            2 * cvx[sl][:, :, None]
            - vx_f[sl][:, None, None]
            - flat(mvx.expand(B, A, -1))[sl][:, None]
        )
        ty = (
            2 * cvy[sl][:, :, None]
            - vy_f[sl][:, None, None]
            - flat(mvy.expand(B, A, -1))[sl][:, None]
        )
        tc = torch.where(ok, dis_vel / (torch.sqrt(tx * tx + ty * ty) + 1e-7), inf)
        tc_min = tc.min(-1).values
        if L:
            sx1, sy1, sx2, sy2 = (flat(t)[sl][:, None] for t in seg)  # (rows, 1, L)
            ddx, ddy = sx2 - sx1, sy2 - sy1
            seg_len = torch.sqrt(ddx * ddx + ddy * ddy)
            safe = torch.where(seg_len < 1e-12, torch.ones_like(seg_len), seg_len)
            nx_, ny_ = -ddy / safe, ddx / safe
            px, py = ex_f[sl][:, None, None] - sx1, ey_f[sl][:, None, None] - sy1
            flip = nx_ * px + ny_ * py < 0
            nx_, ny_ = torch.where(flip, -nx_, nx_), torch.where(flip, -ny_, ny_)
            perp = nx_ * px + ny_ * py
            cx_, cy_ = cvx[sl][:, :, None], cvy[sl][:, :, None]
            toward = -(nx_ * cx_ + ny_ * cy_)
            approaching = toward > 1e-7
            rad = r_f[sl][:, None, None]
            tcl = torch.clamp(
                (perp - rad)
                / torch.where(approaching, toward, torch.ones_like(toward)),
                min=0.0,
            )
            col_x, col_y = (
                ex_f[sl][:, None, None] + cx_ * tcl,
                ey_f[sl][:, None, None] + cy_ * tcl,
            )
            t_proj = ((col_x - sx1) * ddx + (col_y - sy1) * ddy) / (safe * safe)
            margin = rad / safe
            hits = approaching & (t_proj >= -margin) & (t_proj <= 1 + margin)
            tcl = torch.where(hits, tcl, torch.full_like(tcl, 1e6))
            tcl = torch.where(seg_len < 1e-12, torch.full_like(tcl, 1e6), tcl)
            seg_on = flat(seg_mask[None].expand(B, A, L))[sl][:, None]
            tc_min = torch.minimum(tc_min, torch.where(seg_on, tcl, inf).min(-1).values)
        tc_min = torch.where(tc_min == 0, torch.full_like(tc_min, 0.0001), tc_min)
        factor = p_factor[None].expand(B, A).reshape(R)[sl][:, None]
        cost = torch.where(
            torch.isfinite(tc_min), factor * (1 / tc_min) + dist_des[sl], dist_des[sl]
        )
        cost = torch.where(cand_ok[sl], cost, inf)
        chosen[sl] = torch.where(outside.any(-1), free.argmin(-1), cost.argmin(-1))
    wx = torch.gather(cvx, 1, chosen[:, None])[:, 0].reshape(B, A)
    wy = torch.gather(cvy, 1, chosen[:, None])[:, 0].reshape(B, A)

    # world velocity -> command of the kinematics
    c, s = torch.cos(th), torch.sin(th)
    omni = torch.stack((wx * c + wy * s, -wx * s + wy * c, zero), -1)  # vel_world2omni

    def world2diff(ux, uy):  # vel_world2diff with its defaults
        speed = torch.sqrt(ux * ux + uy * uy)
        d = _wrap(th - torch.atan2(uy, ux))
        w = torch.where(d.abs() < 0.1, zero, torch.clamp(-d / 0.2, -1.5, 1.5))
        v = torch.clamp(speed * torch.cos(d), min=0.0)
        still = speed <= 0.02
        return torch.where(still, zero, v), torch.where(still, zero, w)

    dv, dw = world2diff(wx, wy)
    alone = ~cone_ok.any(-1) if not L else ~nb.any(-1) & ~seg_mask.any(-1)[None]
    idle = (
        (dv == 0) & (dw == 0) & alone
    )  # nothing around: turn towards the goal without moving
    _, tw = world2diff(vdx, vdy)
    diff = torch.stack((dv, torch.where(idle, tw, dw), zero), -1)
    out = torch.where((env.kin[idx] == 1)[None, :, None], diff, omni)
    return torch.where(has_goal[..., None], out, torch.zeros_like(out))
