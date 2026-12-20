"""Rigid-body contacts (``collision_mode: contact``) of :class:`irsim.gpu.BatchEnv`, solved on the device.

The rules are those of :mod:`irsim.lib.algorithm.contact`: overlapping bodies are pushed apart along the contact
normal of the separating axis theorem, pair by pair in Gauss-Seidel sweeps, with the correction shared by inverse
mass and inertia, the traction of a driven object against the ground friction of what it pushes, blocked
directions and friction cones at immovable bodies, forces from the constraint impulse, and restitution.

The CPU solver walks the pairs one after another. Here every world is solved at once and the pairs of one sweep
are taken in rounds: a pair waits only for the earlier pairs that share a movable body with it, so all pairs of a
round are independent and are resolved in one tensor operation, and the result is the one of the sequential
walk. Pairs that neither touch at the start of a sweep nor have a body moved before their turn are skipped.

Pair order. As on the CPU, pairs are ordered by their contact-graph distance from the immovable bodies. Pairs of
equal distance are taken in a fixed pseudo-random order (:func:`pair_key` of the two object indices), which keeps
the number of rounds small; the CPU takes them in the order of its spatial index. The two orders give the same
result unless one body has several contacts of equal distance in the same step and their order matters.

The solver always computes in ``float64`` (the slop between separated bodies is one micrometre); the states of a
``float32`` environment are converted on the way in and out.
"""

from __future__ import annotations

from types import SimpleNamespace

import numpy as np
import torch

from irsim.gpu._batch import tile_worlds
from irsim.gpu._geometry import PASSIVE, transform_xy, world_velocity_xy, wrap_to_pi
from irsim.lib.algorithm.contact import (
    _EPS,
    _FEATURE_TOL,
    _LEVER_TOL,
    CONTACT_ITERATIONS,
    CONTACT_SLOP,
    REST_TOLERANCE,
    Contact,
    _mark_contact,
    object_pieces,
)
from irsim.util.util import cross_2d

_HASH_MASK = (1 << 20) - 1


def pair_key(i, j):
    """Order key of the pair of objects ``i < j`` among pairs of equal rank (integers or integer tensors)."""
    return ((i * 73856093) ^ (j * 19349663)) & _HASH_MASK


# ------------------------------------------------------------------ transfer
def contact_spec(env, objs) -> dict:
    """What the contact rules read from every object of a CPU environment, and its convex pieces in the object's
    own frame (the pieces of :func:`irsim.lib.algorithm.contact.object_pieces`, moved back to the origin)."""
    n = len(objs)
    c = {
        "gravity": float(env.world_param.gravity),
        "passive": np.array([bool(o.passive) for o in objs]),
        "inv_mass": np.array([float(o.inv_mass) for o in objs]),
        "inv_inertia": np.array([float(o.inv_inertia) for o in objs]),
        "friction": np.array([float(o.friction) for o in objs]),
        "friction_force": np.array([float(o.friction_force) for o in objs]),
        "restitution": np.array([float(o.restitution) for o in objs]),
        "gyration": np.array([float(o.gyration) for o in objs]),
        "tau": np.array([float(o.drive_tau) for o in objs]),
        "max_speed": np.array([float(o.max_speed) for o in objs]),
        "drive_velocity": np.zeros((n, 3)),
        "pieces": [],
    }
    c["friction_force"] = np.where(
        np.isnan(c["friction_force"]), np.inf, c["friction_force"]
    )
    for i, o in enumerate(objs):
        if o.shape == "map":
            raise NotImplementedError(
                "BatchEnv: a grid map is not supported with collision_mode 'contact'"
            )
        dv = np.asarray(o._drive_velocity, float).ravel()[:3]
        c["drive_velocity"][i, : len(dv)] = dv
        st = np.asarray(o.state, float).ravel()
        th = float(st[2]) if len(st) > 2 else 0.0
        rot = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])

        def local(points, origin=st[:2], rot=rot):
            return (np.asarray(points, float).reshape(-1, 2) - origin) @ rot

        pieces = []
        for piece in object_pieces(o):
            if piece[0] == "circle":
                pieces.append(("circle", local(piece[1])[0], float(piece[2])))
            else:
                pieces.append(("polygon", local(piece[1])))
        c["pieces"].append(pieces)
    return c


def _lever(r, n):
    """Lever arm ``r x n`` of a push along ``n`` at ``r`` from the pivot; arms below a micrometre count as zero."""
    lever = cross_2d(r, n)
    return torch.where(lever.abs() > _LEVER_TOL, lever, torch.zeros_like(lever))


def _slots(key):
    """Position of every entry among the entries with the same key, in the given order."""
    order = torch.argsort(key, stable=True)
    ks = key[order]
    first = torch.searchsorted(ks, ks)
    slot = torch.empty_like(key)
    slot[order] = torch.arange(key.shape[0], device=key.device) - first
    return slot


class BatchContact:
    """Contact solver and contact readings of a :class:`irsim.gpu.BatchEnv` (``env.contact``).

    Readings of the last step, as the ``contact2d`` sensor of every object gives them on the CPU:

    * ``in_contact (B, n_obj)``, ``force (B, n_obj, 2)`` (net world-frame contact force in newtons),
      ``contact_time`` / ``air_time (B, n_obj)`` in seconds, ``started`` / ``ended (B, n_obj)``;
    * ``pairs``: the contacts of all worlds in the solver's order, a dict of tensors ``world``, ``a``, ``b``
      (object indices), ``normal`` (from ``b`` to ``a``), ``depth``, ``point`` and ``force``.
    """

    def __init__(self, env, specs):
        self.env = env
        B, n_obj, dev = env.B, env.n_obj, env.device
        n_scene = len(specs)
        f64 = torch.float64
        cs = [sp["contact"] for sp in specs]

        def pw(key):
            a = np.stack([np.asarray(c[key], float) for c in cs])
            return torch.as_tensor(tile_worlds(a, B // n_scene), dtype=f64, device=dev)

        self.gravity = cs[0]["gravity"]
        self.passive = torch.as_tensor(cs[0]["passive"], device=dev)  # (n_obj,)
        self.inv_mass, self.inv_inertia = (
            pw("inv_mass"),
            pw("inv_inertia"),
        )  # (B, n_obj)
        self.friction, self.friction_force = pw("friction"), pw("friction_force")
        self.restitution, self.gyration = pw("restitution"), pw("gyration")
        self.tau, self.max_speed = pw("tau"), pw("max_speed")
        self.pushable = self.inv_mass > 0
        self._drive0 = pw("drive_velocity")
        self.any_passive = bool((self.passive[None] & self.pushable).any())
        self.any_bounce = bool((self.restitution > 0).any())
        self.centroid_local = env.centroid_local.to(f64)

        # ---- convex pieces, a flat list over the objects
        first = cs[0]["pieces"]
        for k, c in enumerate(cs[1:], start=1):
            same = len(c["pieces"]) == len(first) and all(
                len(p) == len(q)
                and all(
                    x[0] == y[0] and (x[0] == "circle" or len(x[1]) == len(y[1]))
                    for x, y in zip(p, q, strict=True)
                )
                for p, q in zip(c["pieces"], first, strict=True)
            )
            if not same:
                raise ValueError(
                    f"BatchEnv: scene {k} differs from scene 0 in the convex pieces of its shapes"
                )
        count = [len(p) for p in first]
        flat = [piece for pieces in first for piece in pieces]
        PT = len(flat)
        V = max([len(p[1]) for p in flat if p[0] == "polygon"] + [2])
        self.PT, self.V = PT, V
        tl = lambda a: torch.as_tensor(np.asarray(a, dtype=np.int64), device=dev)  # noqa: E731
        self.pcount = tl(count)
        self.pstart = tl(np.concatenate(([0], np.cumsum(count)[:-1])) if n_obj else [])
        self.pc_obj = tl(np.repeat(np.arange(n_obj), count))
        self.pc_circle = torch.as_tensor(
            np.array([p[0] == "circle" for p in flat], dtype=bool), device=dev
        )
        self.pc_nv = tl([1 if p[0] == "circle" else len(p[1]) for p in flat])
        self.single = bool(all(c == 1 for c in count))
        self.any_circle, self.all_circle = (
            bool(self.pc_circle.any()),
            bool(self.pc_circle.all()) and PT > 0,
        )
        local = np.zeros((n_scene, PT, V, 2))
        normal = np.zeros((n_scene, PT, V, 2))
        normal_ok = np.zeros((n_scene, PT, V), dtype=bool)
        radius = np.zeros((n_scene, PT))
        for s, c in enumerate(cs):
            for k, piece in enumerate(p for pieces in c["pieces"] for p in pieces):
                if piece[0] == "circle":
                    local[s, k, :] = piece[1]
                    radius[s, k] = piece[2]
                    continue
                v = piece[1]
                m = len(v)
                local[s, k, :m] = v
                local[s, k, m:] = v[-1]
                # ``contact._polygon_normals``: one normal per edge, a single one for a two-vertex segment
                edges = (np.roll(v, -1, axis=0) - v)[: (1 if m == 2 else m)]
                nrm = np.stack([edges[:, 1], -edges[:, 0]], axis=1)
                length = np.linalg.norm(nrm, axis=1)
                ok = length > _EPS
                normal[s, k, : len(nrm)] = nrm / np.where(ok, length, 1.0)[:, None]
                normal_ok[s, k, : len(nrm)] = ok
        tile = B // n_scene

        def t64(a):
            return torch.as_tensor(tile_worlds(a, tile), dtype=f64, device=dev)

        self.pc_local, self.pc_normal = t64(local), t64(normal)  # (B, PT, V, 2)
        self.pc_radius = t64(radius)  # (B, PT)
        self.pc_normal_ok = torch.as_tensor(tile_worlds(normal_ok, tile), device=dev)
        self._ar_v = torch.arange(V, device=dev)

        # ---- bodies of the broad phase: the CPU geometries (a circle is its buffer polygon)
        self.unit_verts = env.unit_verts.to(f64)
        self.cir_radius, self.cir_center_local = (
            env.cir_radius.to(f64),
            env.cir_center_local.to(f64),
        )
        self.pol_verts = env.pol_verts.to(f64)
        self._upper = torch.triu(
            torch.ones(n_obj, n_obj, dtype=torch.bool, device=dev), diagonal=1
        )

        self._reset_all()
        #: sweeps and rounds of the last step (diagnostics)
        self.sweeps, self.rounds = 0, 0
        #: number of piece pairs from which the cheap one-axis test runs before the full test
        self.cull_from = 2048

    # --------------------------------------------------------------- readings
    def _reset_all(self):
        """Start with empty readings and no contact history, as in Contact2D.reset."""
        self._clear_readings()
        self._was = torch.zeros_like(self.in_contact)
        self.started = torch.zeros_like(self.in_contact)
        self.ended = torch.zeros_like(self.in_contact)
        self.contact_time = torch.zeros_like(self.in_contact, dtype=torch.float64)
        self.air_time = torch.zeros_like(self.contact_time)

    def _clear_readings(self):
        """Like Contact2D.clear, forget the current contacts but keep the last tick."""
        B, n_obj = self.env.B, self.env.n_obj
        dev, f64 = self.env.device, torch.float64
        self.in_contact = torch.zeros(B, n_obj, dtype=torch.bool, device=dev)
        self.force = torch.zeros(B, n_obj, 2, dtype=f64, device=dev)
        e = torch.zeros(0, dtype=torch.long, device=dev)
        z = torch.zeros(0, dtype=f64, device=dev)
        z2 = torch.zeros(0, 2, dtype=f64, device=dev)
        self.pairs = {
            "world": e,
            "a": e,
            "b": e,
            "normal": z2,
            "depth": z,
            "point": z2,
            "force": z,
        }

    def _accumulate_pairs(self, fa, fb):
        """Record both endpoints in cleared buffers, including resting contacts."""
        hit = self.in_contact.view(-1)
        hit[fa] = True
        hit[fb] = True
        push = self.pairs["force"][:, None] * self.pairs["normal"]
        net = self.force.view(-1, 2)
        net.index_add_(0, fa, push)
        net.index_add_(0, fb, -push)

    # ------------------------------------------------------------- kinematics
    def drive_velocity0(self):
        return self._drive0.to(self.env.dtype)

    def coast(self, velocity, obj=slice(None)):
        """``PassiveKinematics.coast``: a pushed body keeps its momentum, slowed by ground friction."""
        env = self.env
        dtype = velocity.dtype
        brake = (self.friction[:, obj] * (self.gravity * env.dt)).to(dtype)
        gyr = self.gyration[:, obj].to(dtype)
        speed = torch.hypot(velocity[..., 0], velocity[..., 1])
        keep = torch.where(
            speed > 0,
            torch.clamp(speed - brake, min=0.0)
            / torch.where(speed > 0, speed, torch.ones_like(speed)),
            torch.zeros_like(speed),
        )
        rate = velocity[..., 2]
        spin = torch.where(
            gyr > 0,
            torch.sign(rate)
            * torch.clamp(
                rate.abs() - brake / torch.where(gyr > 0, gyr, torch.ones_like(gyr)),
                min=0.0,
            ),
            torch.zeros_like(rate),
        )
        return torch.stack((velocity[..., 0] * keep, velocity[..., 1] * keep, spin), -1)

    def drive_response(self, cmd, commanded, obj=slice(None)):
        """``ObjectBase._drive_response`` for the objects ``obj``: the velocity the drive reaches this step.

        A driven object follows its command through its drive lag ``tau``, and its speed changes by at most
        ``friction * gravity`` per second (the grip of its wheels). A passive body that is not commanded coasts."""
        env = self.env
        dtype = cmd.dtype
        kin = env.kin[obj][None]
        drive = env.drive_velocity[:, obj]
        tau = self.tau[:, obj].to(dtype)
        lag = tau > 0
        alpha = torch.clamp(
            env.dt / torch.where(lag, tau, torch.ones_like(tau)), max=1.0
        )
        target = torch.where(
            lag[..., None], drive + alpha[..., None] * (cmd - drive), cmd
        )
        body = (kin == 2) | (kin == 3)
        rows = torch.stack(
            (torch.ones_like(body), body, torch.zeros_like(body)), -1
        )  # the rows that move the body
        change = torch.where(rows, target - drive, torch.zeros_like(target))
        wanted = torch.sqrt((change * change).sum(-1))
        allowed = (self.friction[:, obj] * (self.gravity * env.dt)).to(dtype)
        over = wanted > allowed
        ratio = allowed / torch.where(over, wanted, torch.ones_like(wanted))
        capped = torch.where(rows, drive + change * ratio[..., None], target)
        target = torch.where(over[..., None], capped, target)
        passive = kin == PASSIVE
        if bool(passive.any()):
            free = torch.where(
                commanded[..., None], cmd, self.coast(env.velocity[:, obj], obj)
            )
            target = torch.where(passive[..., None], free, target)
        return target

    _velocity_xy = staticmethod(world_velocity_xy)

    # ------------------------------------------------------------ broad phase
    def _aabb(self, st):
        env = self.env
        B, n_obj = env.B, env.n_obj
        lo = torch.zeros(B, n_obj, 2, dtype=torch.float64, device=env.device)
        hi = torch.zeros_like(lo)
        for obj, loc in (
            (
                env.cir_obj,
                self.unit_verts[None, None] * self.cir_radius[..., None, None]
                + self.cir_center_local[:, :, None]
                if env.C
                else None,
            ),
            (env.pol_obj, self.pol_verts if env.P else None),
        ):
            if loc is None:
                continue
            c = torch.cos(st[:, obj, 2])[..., None]
            s = torch.sin(st[:, obj, 2])[..., None]
            x = loc[..., 0] * c - loc[..., 1] * s + st[:, obj, 0:1]
            y = loc[..., 0] * s + loc[..., 1] * c + st[:, obj, 1:2]
            lo[:, obj, 0], hi[:, obj, 0] = x.min(-1).values, x.max(-1).values
            lo[:, obj, 1], hi[:, obj, 1] = y.min(-1).values, y.max(-1).values
        return lo, hi

    def _candidates(self, st, vxy):
        """``EnvBase._contact_candidates``: pairs ``i < j`` of one world whose bounding boxes come within the
        contact margin, without ``unobstructed`` objects and without pairs that nothing can move."""
        env = self.env
        B, n_obj = env.B, env.n_obj
        lo, hi = self._aabb(st)
        speed = torch.hypot(vxy[..., 0], vxy[..., 1])
        travel = (
            torch.where(
                env.static[None],
                torch.zeros_like(speed),
                torch.maximum(self.max_speed, speed),
            )
            .max(1)
            .values
        )
        margin = 2 * travel * env.dt + CONTACT_SLOP
        part = ~env.unobstructed
        allowed = self._upper & part[:, None] & part[None, :]
        out = []
        block = max(1, env.chunk_elements // max(1, 8 * n_obj * n_obj))
        for b0 in range(0, B, block):
            s = slice(b0, b0 + block)
            m = margin[s, None, None]
            near = (
                (lo[s, :, None, 0] - m <= hi[s, None, :, 0])
                & (hi[s, :, None, 0] + m >= lo[s, None, :, 0])
                & (lo[s, :, None, 1] - m <= hi[s, None, :, 1])
                & (hi[s, :, None, 1] + m >= lo[s, None, :, 1])
                & allowed[None]
                & (self.pushable[s, :, None] | self.pushable[s, None, :])
            )
            w, a, b = torch.nonzero(near, as_tuple=True)
            out.append((w + b0, a, b))
        if len(out) == 1:
            return out[0]
        return tuple(torch.cat(parts) for parts in zip(*out, strict=True))

    # ----------------------------------------------------------- narrow phase
    def _prepare(self, st):
        """Pieces, normals and centres of mass of every object where the kinematic step put it."""
        env = self.env
        B, n_obj = env.B, env.n_obj
        po = self.pc_obj
        c, s = torch.cos(st[..., 2]), torch.sin(st[..., 2])
        cp, sp = c[:, po, None], s[:, po, None]
        self._base_v = transform_xy(self.pc_local, cp, sp, st[:, po, None, :2])
        self._base_n = transform_xy(self.pc_normal, cp, sp)
        self._pivot = transform_xy(self.centroid_local, c, s, st[..., :2]).reshape(
            B * n_obj, 2
        )
        self._off = torch.zeros(B * n_obj, 2, dtype=torch.float64, device=env.device)
        self._ang = torch.zeros(B * n_obj, dtype=torch.float64, device=env.device)
        self._touched = torch.zeros(B * n_obj, dtype=torch.bool, device=env.device)
        self._any_touched = False

    def _center(self, f):
        return self._pivot[f] + self._off[f]

    def _current(self, w, f, pc):
        """Vertices ``(Q, V, 2)`` and edge normals of the pieces ``pc`` of the objects ``f`` after the moves so far."""
        base, normal = self._base_v[w, pc], self._base_n[w, pc]
        if not self._any_touched:
            return base, normal
        pivot, t = self._pivot[f], self._touched[f]
        c, s = torch.cos(self._ang[f])[:, None], torch.sin(self._ang[f])[:, None]
        r = base - pivot[:, None]
        shift = pivot + self._off[f]
        v = transform_xy(r, c, s, shift[:, None])
        n = transform_xy(normal, c, s)
        return torch.where(t[:, None, None], v, base), torch.where(
            t[:, None, None], n, normal
        )

    def _mtv(self, w, a, b):
        """``_ContactSolver.mtv`` of the pairs ``(a, b)`` in the worlds ``w``: ``(touching, normal, depth, point)``,
        the deepest overlap over the pieces of the two objects, with resting pairs counted (negative depth)."""
        n_obj = self.env.n_obj
        fa, fb = w * n_obj + a, w * n_obj + b
        if self.single:
            return self._piece_mtv(w, fa, self.pstart[a], fb, self.pstart[b])
        K = w.shape[0]
        ca, cb = self.pcount[a], self.pcount[b]
        nq = ca * cb
        q = torch.repeat_interleave(torch.arange(K, device=w.device), nq)
        Q = q.shape[0]
        loc = torch.arange(Q, device=w.device) - (torch.cumsum(nq, 0) - nq)[q]
        pa = self.pstart[a][q] + torch.div(loc, cb[q], rounding_mode="floor")
        pb = self.pstart[b][q] + loc % cb[q]
        ok, n, d, p = self._piece_mtv(w[q], fa[q], pa, fb[q], pb)
        # the deepest piece pair, the first one among equals
        neg = torch.full((), -float("inf"), dtype=d.dtype, device=d.device)
        best = torch.full((K,), -float("inf"), dtype=d.dtype, device=d.device)
        best = best.scatter_reduce(0, q, torch.where(ok, d, neg), "amax")
        cand = torch.where(
            ok & (d == best[q]), torch.arange(Q, device=w.device), torch.full_like(q, Q)
        )
        idx = torch.full((K,), Q, dtype=torch.long, device=w.device).scatter_reduce(
            0, q, cand, "amin"
        )
        found = idx < Q
        idx = idx.clamp(max=max(Q - 1, 0))
        if Q == 0:
            z2 = torch.zeros(K, 2, dtype=torch.float64, device=w.device)
            return found, z2, torch.zeros(K, dtype=torch.float64, device=w.device), z2
        return found, n[idx], d[idx], p[idx]

    def _piece_mtv(self, w, fa, pa, fb, pb):
        Q = w.shape[0]
        if self.cull_from <= Q:
            # most candidate pairs are apart: one axis of the test shows it at a fraction of the cost
            k = torch.nonzero(self._cull(w, fa, pa, fb, pb)).flatten()
            if k.numel() < Q:
                dev, f64 = w.device, torch.float64
                ok = torch.zeros(Q, dtype=torch.bool, device=dev)
                n = torch.zeros(Q, 2, dtype=f64, device=dev)
                d = torch.zeros(Q, dtype=f64, device=dev)
                p = torch.zeros(Q, 2, dtype=f64, device=dev)
                if k.numel():
                    ok[k], n[k], d[k], p[k] = self._piece_mtv_all(
                        w[k], fa[k], pa[k], fb[k], pb[k]
                    )
                return ok, n, d, p
        return self._piece_mtv_all(w, fa, pa, fb, pb)

    def _cull(self, w, fa, pa, fb, pb):
        """``False`` where a candidate axis of the separating-axis test (the face of one piece that looks at the
        other) already separates the two pieces by more than the rest tolerance: the test would find no contact."""
        tol = REST_TOLERANCE + 1e-9
        inf = float("inf")
        Va, Na = self._current(w, fa, pa)
        Vb, Nb = self._current(w, fb, pb)
        ra, rb = self.pc_radius[w, pa], self.pc_radius[w, pb]
        if self.all_circle:
            d = Va[:, 0] - Vb[:, 0]
            return torch.hypot(d[:, 0], d[:, 1]) - ra - rb <= tol
        va_ok = self._ar_v[None] < self.pc_nv[pa][:, None]
        vb_ok = self._ar_v[None] < self.pc_nv[pb][:, None]
        ca, cb = self.pc_circle[pa], self.pc_circle[pb]
        toward = self._center(fb) - self._center(fa)
        row = torch.arange(w.shape[0], device=w.device)

        def gap(Vp, Np, n_ok, p_ok, Vo, o_ok, o_circle, o_radius, direction):
            score = (Np * direction[:, None]).sum(-1)
            k = torch.where(n_ok, score, torch.full_like(score, -inf)).argmax(1)
            axis = Np[row, k]
            top = (Vp * axis[:, None]).sum(-1)
            top = torch.where(p_ok, top, torch.full_like(top, -inf)).max(1).values
            low = (Vo * axis[:, None]).sum(-1)
            bottom = torch.where(o_ok, low, torch.full_like(low, inf)).min(1).values
            if self.any_circle:
                bottom = torch.where(o_circle, low[:, 0] - o_radius, bottom)
            return n_ok.any(1) & (bottom - top > tol)

        apart = gap(
            Va, Na, self.pc_normal_ok[w, pa], va_ok, Vb, vb_ok, cb, rb, toward
        ) | gap(Vb, Nb, self.pc_normal_ok[w, pb], vb_ok, Va, va_ok, ca, ra, -toward)
        if self.any_circle:
            d = Va[:, 0] - Vb[:, 0]
            apart = torch.where(
                ca & cb, torch.hypot(d[:, 0], d[:, 1]) - ra - rb > tol, apart
            )
        return ~apart

    def _piece_mtv_all(self, w, fa, pa, fb, pb):
        Q = w.shape[0]
        block = max(1, self.env.chunk_elements // (8 * self.V * self.V))
        if block >= Q:
            return self._sat(w, fa, pa, fb, pb)
        parts = [
            self._sat(w[s], fa[s], pa[s], fb[s], pb[s])
            for s in (slice(q0, q0 + block) for q0 in range(0, Q, block))
        ]
        return tuple(torch.cat(p) for p in zip(*parts, strict=True))

    def _sat(self, w, fa, pa, fb, pb):
        """``contact.piece_mtv`` with the rest tolerance for the piece pairs ``(pa, pb)``."""
        tol = REST_TOLERANCE
        Va, Na = self._current(w, fa, pa)
        Vb, Nb = self._current(w, fb, pb)
        if self.all_circle:
            return self._circles(
                Va[:, 0], self.pc_radius[w, pa], Vb[:, 0], self.pc_radius[w, pb]
            )
        inf = float("inf")
        va_ok = self._ar_v[None] < self.pc_nv[pa][:, None]
        vb_ok = self._ar_v[None] < self.pc_nv[pb][:, None]
        na_ok, nb_ok = self.pc_normal_ok[w, pa], self.pc_normal_ok[w, pb]
        circ = self.any_circle
        if circ:
            ca, cb = self.pc_circle[pa], self.pc_circle[pb]
            ra, rb = self.pc_radius[w, pa], self.pc_radius[w, pb]
            cen_a, cen_b = Va[:, 0], Vb[:, 0]
            first = self._ar_v[None] == 0
            ax, ok = self._circle_axis(cen_a, Vb, vb_ok)
            Na = torch.where(ca[:, None, None], ax[:, None], Na)
            na_ok = torch.where(ca[:, None], first & ok[:, None], na_ok)
            ax, ok = self._circle_axis(cen_b, Va, va_ok)
            Nb = torch.where(cb[:, None, None], ax[:, None], Nb)
            nb_ok = torch.where(cb[:, None], first & ok[:, None], nb_ok)
        AX, AX_ok = torch.cat((Na, Nb), 1), torch.cat((na_ok, nb_ok), 1)  # (Q, 2V, 2)

        def project(Vp, ok_v):
            p = torch.einsum("qvd,qkd->qvk", Vp, AX)
            m = ok_v[:, :, None]
            return (
                torch.where(m, p, torch.full_like(p, inf)).min(1).values,
                torch.where(m, p, torch.full_like(p, -inf)).max(1).values,
            )

        low_a, high_a = project(Va, va_ok)
        low_b, high_b = project(Vb, vb_ok)
        if circ:
            pc = (AX * cen_a[:, None]).sum(-1)
            low_a = torch.where(ca[:, None], pc - ra[:, None], low_a)
            high_a = torch.where(ca[:, None], pc + ra[:, None], high_a)
            pc = (AX * cen_b[:, None]).sum(-1)
            low_b = torch.where(cb[:, None], pc - rb[:, None], low_b)
            high_b = torch.where(cb[:, None], pc + rb[:, None], high_b)
        down, up = high_a - low_b, high_b - low_a
        apart = (AX_ok & ((down < -tol) | (up < -tol))).any(1)
        depths = torch.where(AX_ok, torch.minimum(down, up), torch.full_like(down, inf))
        best = depths.argmin(1, keepdim=True)
        ok = AX_ok.any(1) & ~apart
        depth = depths.gather(1, best)[:, 0]
        axis = AX.gather(1, best[..., None].expand(-1, 1, 2))[:, 0]
        keep = up.gather(1, best)[:, 0] <= down.gather(1, best)[:, 0]
        normal = torch.where(keep[:, None], axis, -axis)
        depth = torch.where(ok, depth, torch.zeros_like(depth))
        # contact point: midway through the overlap, at the middle of where the two features meet
        tangent = torch.stack((-normal[:, 1], normal[:, 0]), -1)

        def support(Vp, ok_v, sign, is_c=None, cen=None, rad=None):
            along = sign * (Vp * normal[:, None]).sum(-1)
            along = torch.where(ok_v, along, torch.full_like(along, -inf))
            extreme = along.max(1).values
            feature = ok_v & (along >= extreme[:, None] - _FEATURE_TOL)
            t = (Vp * tangent[:, None]).sum(-1)
            t_lo = torch.where(feature, t, torch.full_like(t, inf)).min(1).values
            t_hi = torch.where(feature, t, torch.full_like(t, -inf)).max(1).values
            coord = sign * extreme
            if is_c is not None:
                tc = (cen * tangent).sum(-1)
                coord = torch.where(is_c, (cen * normal).sum(-1) + sign * rad, coord)
                t_lo, t_hi = torch.where(is_c, tc, t_lo), torch.where(is_c, tc, t_hi)
            return coord, t_lo, t_hi

        if circ:
            la, a0, a1 = support(Va, va_ok, -1.0, ca, cen_a, ra)
            hb, b0, b1 = support(Vb, vb_ok, 1.0, cb, cen_b, rb)
        else:
            la, a0, a1 = support(Va, va_ok, -1.0)
            hb, b0, b1 = support(Vb, vb_ok, 1.0)
        t_low, t_high = torch.maximum(a0, b0), torch.minimum(a1, b1)
        t_mid = torch.where(
            t_low <= t_high, 0.5 * (t_low + t_high), 0.25 * (a0 + a1 + b0 + b1)
        )
        point = normal * (0.5 * (la + hb))[:, None] + tangent * t_mid[:, None]
        if circ:
            both = ca & cb
            ok2, n2, d2, p2 = self._circles(cen_a, ra, cen_b, rb)
            ok = torch.where(both, ok2, ok)
            normal = torch.where(both[:, None], n2, normal)
            depth = torch.where(both, d2, depth)
            point = torch.where(both[:, None], p2, point)
        point = torch.where(ok[:, None], point, torch.zeros_like(point))
        return ok, normal, depth, point

    @staticmethod
    def _circles(ca, ra, cb, rb):
        offset = ca - cb
        distance = torch.hypot(offset[:, 0], offset[:, 1])
        depth = ra + rb - distance
        ok = depth >= -REST_TOLERANCE
        far = distance > _EPS
        unit = offset / torch.where(far, distance, torch.ones_like(distance))[:, None]
        x_axis = torch.zeros_like(offset)
        x_axis[:, 0] = 1.0
        normal = torch.where(far[:, None], unit, x_axis)
        point = cb + normal * (rb - 0.5 * depth)[:, None]
        return ok, normal, depth, point

    @staticmethod
    def _circle_axis(center, Vo, ok_v):
        """``contact._axes`` of a circle against a polygon: from the polygon's closest vertex to the centre."""
        d = Vo - center[:, None]
        dist = torch.sqrt(d[..., 0] ** 2 + d[..., 1] ** 2)
        dist = torch.where(ok_v, dist, torch.full_like(dist, float("inf")))
        k = dist.argmin(1)
        closest = Vo[torch.arange(Vo.shape[0], device=Vo.device), k]
        direction = center - closest
        length = torch.sqrt(direction[:, 0] ** 2 + direction[:, 1] ** 2)
        ok = length > _EPS
        return direction / torch.where(ok, length, torch.ones_like(length))[:, None], ok

    # ------------------------------------------------------------------ order
    @staticmethod
    def _rounds(fa, fb, ma, mb):
        """Round of every entry of a sequence: one more than the latest round of the earlier entries that share a
        body it may change (``ma`` / ``mb``: the entry may change its first / second body). Also the largest
        number of entries that share one such body."""
        K, dev = fa.shape[0], fa.device
        idx = torch.arange(K, device=dev)
        key = torch.cat((fa[ma], fb[mb]))
        pair = torch.cat((idx[ma], idx[mb]))
        second = torch.cat(
            (
                torch.zeros(int(ma.sum()), dtype=torch.bool, device=dev),
                torch.ones(int(mb.sum()), dtype=torch.bool, device=dev),
            )
        )
        rounds = torch.ones(K + 1, dtype=torch.long, device=dev)
        rounds[K] = 0
        if key.numel() == 0:
            return rounds[:K], 1
        order = torch.argsort(key * K + pair)
        ks, ps, ss = key[order], pair[order], second[order]
        same = torch.zeros_like(ss)
        same[1:] = ks[1:] == ks[:-1]
        before = torch.where(same, torch.roll(ps, 1), torch.full_like(ps, K))
        prev_a = torch.full((K,), K, dtype=torch.long, device=dev)
        prev_b = torch.full((K,), K, dtype=torch.long, device=dev)
        prev_a[ps[~ss]] = before[~ss]
        prev_b[ps[ss]] = before[ss]
        for it in range(K + 4):
            new = 1 + torch.maximum(rounds[prev_a], rounds[prev_b])
            if it % 4 == 3 and torch.equal(new, rounds[:K]):
                break
            rounds[:K] = new
        degree = int(torch.unique_consecutive(ks, return_counts=True)[1].max())
        return rounds[:K], degree

    # ------------------------------------------------------------------- step
    @torch.no_grad()
    def step(self):
        """``EnvBase._contact_step`` of every world, after the kinematic step."""
        env = self.env
        self._clear_readings()
        self.sweeps = self.rounds = 0
        if env.n_obj > 1:
            st = env.state.to(torch.float64)
            vel = env.velocity.to(torch.float64)
            kin = env.kin[None]
            vxy = self._velocity_xy(kin, st, vel)
            w, a, b = self._candidates(st, vxy)
            if w.numel():
                self._prepare(st)
                first = self._mtv(w, a, b)
                if bool(first[0].any()):
                    self._solve(st, vel, vxy, w, a, b, first)
        self._tick()

    def _tick(self):
        dt = self.env.dt
        now = self.in_contact
        self.started, self.ended = now & ~self._was, self._was & ~now
        self._was = now.clone()
        zero = torch.zeros_like(self.contact_time)
        self.contact_time = torch.where(now, self.contact_time + dt, zero)
        self.air_time = torch.where(now, zero, self.air_time + dt)

    def _solve(self, st, vel, vxy, w, a, b, first):
        env = self.env
        n_obj, dev = env.n_obj, env.device
        f64 = torch.float64
        K = w.shape[0]
        fa, fb = w * n_obj + a, w * n_obj + b
        inv_mass = self.inv_mass.reshape(-1)

        # 1. ``contact._anchored_order``: pairs sorted by their distance from the immovable bodies
        far = n_obj + 1
        level = torch.where(
            inv_mass <= 0,
            torch.zeros_like(inv_mass, dtype=torch.long),
            torch.full_like(inv_mass, far, dtype=torch.long),
        )
        for _ in range(n_obj + 1):
            new = level.clone()
            new.scatter_reduce_(0, fa, level[fb] + 1, "amin")
            new.scatter_reduce_(0, fb, level[fa] + 1, "amin")
            new.clamp_(max=far)
            if torch.equal(new, level):
                break
            level = new
        la, lb = level[fa], level[fb]
        o1 = torch.argsort(pair_key(a, b), stable=True)
        rank = (w * (far + 1) + torch.minimum(la, lb)) * (far + 1) + torch.maximum(
            la, lb
        )
        perm = o1[torch.argsort(rank[o1], stable=True)]
        w, a, b, fa, fb = w[perm], a[perm], b[perm], fa[perm], fb[perm]
        first = tuple(x[perm] for x in first)

        # 2. what ``contact._make_pair`` keeps of every pair
        P = SimpleNamespace(w=w, a=a, b=b, fa=fa, fb=fb, K=K)
        P.wa, P.wb = inv_mass[fa], inv_mass[fb]
        inertia = self.inv_inertia.reshape(-1)
        P.ia, P.ib = inertia[fa], inertia[fb]
        P.passive_a, P.passive_b = self.passive[a], self.passive[b]
        P.driver_a = ~P.passive_a & P.passive_b & (P.wb > 0)
        P.driver_b = ~P.passive_b & P.passive_a & (P.wa > 0)
        P.any_driver = bool((P.driver_a | P.driver_b).any())
        friction = self.friction.reshape(-1)
        P.mu_a, P.mu_b = friction[fa], friction[fb]
        rest = self.restitution.reshape(-1)
        P.bounce = 0.5 * (rest[fa] + rest[fb])
        P.vxy = vxy.reshape(-1, 2)
        P.impulse = torch.zeros(K, dtype=f64, device=dev)
        P.rec = torch.zeros(K, dtype=torch.bool, device=dev)
        P.rec_n = torch.zeros(K, 2, dtype=f64, device=dev)
        P.rec_d = torch.zeros(K, dtype=f64, device=dev)
        P.rec_p = torch.zeros(K, 2, dtype=f64, device=dev)
        P.rec_order = torch.zeros(K, dtype=torch.long, device=dev)
        P.bn = torch.zeros(K, dtype=torch.bool, device=dev)
        P.bn_n = torch.zeros(K, 2, dtype=f64, device=dev)
        P.bn_target = torch.zeros(K, dtype=f64, device=dev)
        P.bn_free_a = torch.zeros(K, dtype=torch.bool, device=dev)
        P.bn_free_b = torch.zeros(K, dtype=torch.bool, device=dev)
        P.bn_order = torch.zeros(K, dtype=torch.long, device=dev)

        # 3. rounds: a pair waits for the earlier pairs that share a movable body with it
        rounds, degree = self._rounds(fa, fb, P.wa > 0, P.wb > 0)
        by_round = torch.argsort(rounds, stable=True)
        R = int(rounds.max())
        start = torch.searchsorted(
            rounds[by_round], torch.arange(R + 2, device=dev)
        ).tolist()
        n_body = env.B * n_obj
        self._blk_dir = torch.zeros(n_body, degree, 2, dtype=f64, device=dev)
        self._blk_mu = torch.zeros(n_body, degree, dtype=f64, device=dev)
        self._ar_blk = torch.arange(degree, device=dev)

        # 4. Gauss-Seidel sweeps until one moves nothing
        for sweep in range(CONTACT_ITERATIONS):
            start_of_sweep = first if sweep == 0 else self._mtv(w, a, b)
            ok0 = start_of_sweep[0]
            self.sweeps = sweep + 1
            if not bool(ok0.any()):
                break
            if P.any_driver:
                self._touching(P, ok0, start_of_sweep[1])
            self._blk_n = torch.zeros(n_body, dtype=torch.long, device=dev)
            dirty = torch.zeros(n_body, dtype=torch.bool, device=dev)
            need = torch.zeros(R + 2, dtype=torch.bool, device=dev)
            need[rounds[ok0]] = True
            moved_any, r = False, 0
            while True:
                later = torch.nonzero(need[r + 1 :])
                if later.numel() == 0:
                    break
                r = r + 1 + int(later[0])
                idx = by_round[start[r] : start[r + 1]]
                idx = idx[ok0[idx] | dirty[fa[idx]] | dirty[fb[idx]]]
                if idx.numel() == 0:
                    continue
                self.rounds += 1
                if self._separate(P, idx, sweep, dirty, start_of_sweep):
                    moved_any = True
                    need[rounds[dirty[fa] | dirty[fb]]] = True
            if not moved_any:
                break
        self._apply(P, st, vel)

    def _touching(self, P, ok0, normal):
        """``_ContactSolver._passive_contacts``: the pushable passive bodies that touch, as padded neighbour lists."""
        n_obj, dev = self.env.n_obj, self.env.device
        both = P.passive_a & P.passive_b & (P.wa * P.wb > 0) & ok0
        k = torch.nonzero(both).flatten()
        src = torch.cat((P.fa[k], P.fb[k]))
        dst = torch.cat((P.b[k], P.a[k]))  # object index inside the same world
        nrm = torch.cat((normal[k], -normal[k]))
        n_body = self.env.B * n_obj
        if src.numel() == 0:
            self._nb = torch.full((n_body, 1), -1, dtype=torch.long, device=dev)
            self._nb_n = torch.zeros(n_body, 1, 2, dtype=torch.float64, device=dev)
            return
        slot = _slots(src)
        width = int(slot.max()) + 1
        self._nb = torch.full((n_body, width), -1, dtype=torch.long, device=dev)
        self._nb_n = torch.zeros(n_body, width, 2, dtype=torch.float64, device=dev)
        self._nb[src, slot] = dst
        self._nb_n[src, slot] = nrm

    def _load(self, w, obj, direction):
        """``_ContactSolver._load``: the ground friction a push along ``direction`` on the bodies ``obj`` of the
        worlds ``w`` must overcome - their own and that of every touching passive body ahead of them."""
        n_obj, dev = self.env.n_obj, self.env.device
        D = w.shape[0]
        row = torch.arange(D, device=dev)
        reached = torch.zeros(D, n_obj, dtype=torch.bool, device=dev)
        reached[row, obj] = True
        frontier = reached.clone()
        while True:
            d, o = torch.nonzero(frontier, as_tuple=True)
            if d.numel() == 0:
                break
            f = w[d] * n_obj + o
            nb, nn = self._nb[f], self._nb_n[f]  # (F, T), (F, T, 2)
            ahead = (nb >= 0) & ((direction[d][:, None] * nn).sum(-1) < -_EPS)
            frontier = torch.zeros_like(reached)
            dd = d[:, None].expand_as(nb)[ahead]
            frontier[dd, nb[ahead]] = True
            frontier &= ~reached
            reached |= frontier
        force = self.friction_force[w]
        return torch.where(reached, force, torch.zeros_like(force)).sum(-1)

    def _free_motion(self, f, direction, mu, sticks):
        """``contact._free_motion`` of the bodies ``f`` for a wanted move along ``direction``."""
        count = self._blk_n[f]
        dirs, mus = self._blk_dir[f], self._blk_mu[f]
        into = (dirs * direction[:, None]).sum(-1)
        into = torch.where(
            self._ar_blk[None] < count[:, None],
            into,
            torch.full_like(into, -float("inf")),
        )
        worst = into.argmax(1, keepdim=True)
        press = into.gather(1, worst)[:, 0]
        blocked = (count > 0) & (press > 0)
        press = torch.where(blocked, press, torch.zeros_like(press))
        nb = dirs.gather(1, worst[..., None].expand(-1, 1, 2))[:, 0]
        motion = direction - press[:, None] * nb
        gain = (motion * direction).sum(-1)
        stuck = gain <= _EPS
        cone = 0.5 * (mu + mus.gather(1, worst)[:, 0])
        length = torch.sqrt(motion[:, 0] ** 2 + motion[:, 1] ** 2)
        stuck = stuck | (sticks & (length <= cone * press))
        zero = blocked & stuck
        motion = torch.where(
            blocked[:, None],
            torch.where(zero[:, None], torch.zeros_like(motion), motion),
            direction,
        )
        gain = torch.where(
            blocked,
            torch.where(zero, torch.zeros_like(gain), gain),
            torch.ones_like(gain),
        )
        return motion, gain

    def _separate(self, P, idx, sweep, dirty, start_of_sweep):
        """``_ContactSolver._separate`` for the pairs ``idx`` of one round; ``True`` when a body moved."""
        fa, fb = P.fa[idx], P.fb[idx]
        if bool((dirty[fa] | dirty[fb]).any()):
            ok, n, depth, point = self._mtv(P.w[idx], P.a[idx], P.b[idx])
        else:  # nothing of these pairs has moved in this sweep: they are where the sweep found them
            ok, n, depth, point = (x[idx] for x in start_of_sweep)
        depth = depth + CONTACT_SLOP
        moved = ok & (depth > 0)
        wa, wb = P.wa[idx], P.wb[idx]
        # 1. what each body can do about the overlap
        move_a, gain_a = self._free_motion(fa, n, P.mu_a[idx], P.passive_a[idx])
        move_b, gain_b = self._free_motion(fb, -n, P.mu_b[idx], P.passive_b[idx])
        share_a, share_b = wa * gain_a, wb * gain_b
        lever_a = _lever(point - self._center(fa), n)
        lever_b = _lever(point - self._center(fb), n)
        turn_a, turn_b = P.ia[idx] * lever_a**2, P.ib[idx] * lever_b**2
        if P.any_driver:
            zero = torch.zeros_like(share_a)
            traction = self.friction_force.reshape(-1)
            k = torch.nonzero(P.driver_a[idx] & ok).flatten()
            if k.numel():
                covers = torch.zeros_like(ok)
                stalls = torch.zeros_like(ok)
                enough = traction[fa[k]] >= self._load(P.w[idx][k], P.b[idx][k], -n[k])
                covers[k], stalls[k] = enough, ~enough
                yields = covers & (share_b > 0)
                share_a, turn_a = (
                    torch.where(yields, zero, share_a),
                    torch.where(yields, zero, turn_a),
                )
                share_b, turn_b = (
                    torch.where(stalls, zero, share_b),
                    torch.where(stalls, zero, turn_b),
                )
            k = torch.nonzero(P.driver_b[idx] & ok).flatten()
            if k.numel():
                covers = torch.zeros_like(ok)
                stalls = torch.zeros_like(ok)
                enough = traction[fb[k]] >= self._load(P.w[idx][k], P.a[idx][k], n[k])
                covers[k], stalls[k] = enough, ~enough
                yields = covers & (share_a > 0)
                share_b, turn_b = (
                    torch.where(yields, zero, share_b),
                    torch.where(yields, zero, turn_b),
                )
                share_a, turn_a = (
                    torch.where(stalls, zero, share_a),
                    torch.where(stalls, zero, turn_a),
                )
        total = share_a + turn_a + share_b + turn_b
        live = ok & (total > 0)
        mv = live & moved
        any_moved = bool(mv.any())

        # 2. split the depth by those generalized inverse masses
        if any_moved:
            scale = torch.where(
                mv,
                depth / torch.where(total > 0, total, torch.ones_like(total)),
                torch.zeros_like(depth),
            )
            P.impulse[idx] += scale
            if self.any_bounce:
                approach = ((P.vxy[fa] - P.vxy[fb]) * n).sum(-1)
                new = mv & (P.bounce[idx] > 0) & ~P.bn[idx] & (approach < 0)
                k = idx[new]
                P.bn[k] = True
                P.bn_n[k] = n[new]
                P.bn_target[k] = -P.bounce[idx][new] * approach[new]
                P.bn_free_a[k] = (share_a + turn_a)[new] > 0
                P.bn_free_b[k] = (share_b + turn_b)[new] > 0
                P.bn_order[k] = sweep * P.K + k
            for f, on, delta in (
                (fa, mv & (share_a > 0), (scale * wa)[:, None] * move_a),
                (fb, mv & (share_b > 0), (scale * wb)[:, None] * move_b),
            ):
                self._off.index_add_(0, f[on], delta[on])
                self._touched[f[on]] = True
                dirty[f[on]] = True
            for f, on, delta in (
                (fa, mv & (turn_a > 0), scale * P.ia[idx] * lever_a),
                (fb, mv & (turn_b > 0), -scale * P.ib[idx] * lever_b),
            ):
                self._ang.index_add_(0, f[on], delta[on])
                self._touched[f[on]] = True
                dirty[f[on]] = True
            self._any_touched = True

        # 3. whoever could not yield now blocks its partner along the normal
        for f, on, direction, mu in (
            (fa, live & (share_b <= 0) & (wa > 0), -n, P.mu_b[idx]),
            (fb, live & (share_a <= 0) & (wb > 0), n, P.mu_a[idx]),
        ):
            g = f[on]
            slot = self._blk_n[g]
            self._blk_dir[g, slot] = direction[on]
            self._blk_mu[g, slot] = mu[on]
            self._blk_n[g] = slot + 1

        # the pair's contact, resting or pushed, with its deepest push
        k = idx[live]
        fresh = ~P.rec[k]
        deeper = fresh | (depth[live] > P.rec_d[k])
        P.rec_order[k[fresh]] = sweep * P.K + k[fresh]
        P.rec[k] = True
        ku = k[deeper]
        P.rec_n[ku], P.rec_d[ku], P.rec_p[ku] = (
            n[live][deeper],
            depth[live][deeper],
            point[live][deeper],
        )
        return any_moved

    def _apply(self, P, st, vel):
        """``_ContactSolver.apply``: displacements and turns, folded into the velocities; forces; bounces."""
        env = self.env
        B, n_obj, dt = env.B, env.n_obj, env.dt
        kin = env.kin[None].expand(B, n_obj)
        touched = self._touched.view(B, n_obj)
        if self._any_touched:
            off, ang = self._off.view(B, n_obj, 2), self._ang.view(B, n_obj)
            pivot = self._pivot.view(B, n_obj, 2)
            turn = ang != 0
            c, s = torch.cos(ang), torch.sin(ang)
            rx, ry = st[..., 0] - pivot[..., 0], st[..., 1] - pivot[..., 1]
            x = (
                torch.where(turn, pivot[..., 0] + (c * rx - s * ry), st[..., 0])
                + off[..., 0]
            )
            y = (
                torch.where(turn, pivot[..., 1] + (s * rx + c * ry), st[..., 1])
                + off[..., 1]
            )
            wrapped = wrap_to_pi(st[..., 2] + ang)
            th = torch.where(turn, wrapped, st[..., 2])
            new = torch.stack((x, y, th), -1)
            st = st.clone()
            st[..., :3] = torch.where(touched[..., None], new, st[..., :3])
            env.state = torch.where(touched[..., None], st.to(env.dtype), env.state)
            # the correction over the step time, in the command frame of each object
            vx, vy, rate = off[..., 0] / dt, off[..., 1] / dt, ang / dt
            ch, sh = torch.cos(th), torch.sin(th)
            forward, lateral = vx * ch + vy * sh, -vx * sh + vy * ch
            zero = torch.zeros_like(vx)
            body = (kin == 2) | (kin == 3)
            passive = kin == PASSIVE
            v0 = torch.where(passive, vx, forward)
            v1 = torch.where(passive, vy, torch.where(body, lateral, zero))
            v1 = v1 + torch.where((kin == 1) & turn, rate, zero)
            v2 = torch.where(((kin == 3) | passive) & turn, rate, zero)
            fold = torch.stack((v0, v1, v2), -1)
            vel = torch.where((touched & (kin > 0))[..., None], vel + fold, vel)
            env.velocity = torch.where(
                touched[..., None], vel.to(env.dtype), env.velocity
            )
        # contact records in the solver's order
        k = torch.nonzero(P.rec).flatten()
        k = k[torch.argsort(P.rec_order[k])]
        fa, fb, normal = P.fa[k], P.fb[k], P.rec_n[k]
        force = P.impulse[k] / dt**2
        # a driven object pushing into the contact transmits at most its traction
        drive_xy = self._velocity_xy(
            kin, st, env.drive_velocity.to(torch.float64)
        ).reshape(-1, 2)
        traction = self.friction_force.reshape(-1)
        pushes = (~self.passive[None] & self.pushable).reshape(-1)
        for f, into in ((fa, -normal), (fb, normal)):
            cap = pushes[f] & ((drive_xy[f] * into).sum(-1) > 0) & (P.impulse[k] > 0)
            force = torch.where(cap, torch.minimum(force, traction[f]), force)
        self.pairs = {
            "world": P.w[k],
            "a": P.a[k],
            "b": P.b[k],
            "normal": normal,
            "depth": P.rec_d[k],
            "point": P.rec_p[k],
            "force": force,
        }
        self._accumulate_pairs(fa, fb)
        if self.any_bounce and bool(P.bn.any()):
            self._bounce(P, st, vel)

    def _bounce(self, P, st, vel):
        """Restitution: a bouncy pair separates at its restitution times its approach speed; what the position
        fold left short of that is added to the passive bodies the contact could move, shared by inverse mass."""
        env = self.env
        B, n_obj = env.B, env.n_obj
        kin = env.kin[None].expand(B, n_obj)
        k = torch.nonzero(P.bn).flatten()
        k = k[torch.argsort(P.bn_order[k])]
        fa, fb, n = P.fa[k], P.fb[k], P.bn_n[k]
        zero = torch.zeros_like(P.wa[k])
        w_a = torch.where(P.passive_a[k] & P.bn_free_a[k], P.wa[k], zero)
        w_b = torch.where(P.passive_b[k] & P.bn_free_b[k], P.wb[k], zero)
        vxy = self._velocity_xy(kin, st, vel).reshape(-1, 2).clone()
        add = torch.zeros_like(vxy)
        rounds, _ = self._rounds(fa, fb, w_a > 0, w_b > 0)
        for r in range(1, int(rounds.max()) + 1):
            m = rounds == r
            a_, b_, n_ = fa[m], fb[m], n[m]
            separating = ((vxy[a_] - vxy[b_]) * n_).sum(-1)
            missing = P.bn_target[k][m] - separating
            wa, wb = w_a[m], w_b[m]
            total = wa + wb
            act = (total > 0) & (missing > 0)
            share = torch.where(
                act,
                missing / torch.where(total > 0, total, torch.ones_like(total)),
                zero[m],
            )
            for f, kick in (
                (a_, (share * wa)[:, None] * n_),
                (b_, -(share * wb)[:, None] * n_),
            ):
                vxy.index_add_(0, f, kick)
                add.index_add_(0, f, kick)
        vel = vel.clone()
        vel[..., :2] += add.view(B, n_obj, 2)
        changed = (add != 0).any(-1).view(B, n_obj)
        env.velocity = torch.where(changed[..., None], vel.to(env.dtype), env.velocity)

    def _discard_pairs(self, mask):
        """Discard contacts involving selected objects, preserving solver order.

        ``sync_to`` rebuilds CPU contacts from ``pairs``. Clearing only the
        flags would let stale contacts reappear before the next step.
        """
        pairs = self.pairs
        w, a, b = pairs["world"], pairs["a"], pairs["b"]
        if not w.numel():
            return
        reset_a, reset_b = mask[w, a], mask[w, b]
        keep = torch.nonzero(~(reset_a | reset_b)).flatten()
        if keep.numel() == w.numel():
            return
        if not keep.numel():
            self._clear_readings()
            return
        self.pairs = {key: values[keep] for key, values in pairs.items()}
        # Only pairs with one selected endpoint leave a neighbour to update.
        cut = torch.nonzero(reset_a ^ reset_b).flatten()
        if not cut.numel():
            self.in_contact = self.in_contact & ~mask
            self.force = self.force.masked_fill(mask[..., None], 0)
            return

        # A neighbour may still touch other bodies. Rebuild from retained pairs
        # instead of subtracting forces and accumulating round-off across edits.
        affected = mask.clone()
        affected[w[cut], a[cut]] = True
        affected[w[cut], b[cut]] = True
        previous = self.force
        self.in_contact = torch.zeros_like(self.in_contact)
        self.force = torch.zeros_like(previous)
        offset = self.pairs["world"] * self.env.n_obj
        self._accumulate_pairs(offset + self.pairs["a"], offset + self.pairs["b"])
        # Keep unrelated forces bitwise intact even with CUDA atomic reductions.
        self.force = torch.where(affected[..., None], self.force, previous)

    # ------------------------------------------------------------- user access
    def reset(self, env_index=None, mask=None):
        """Reset selected worlds (all by default) or the objects in ``mask``.

        Both ends lose a removed contact. Only selected objects forget their
        history, so their neighbours can still report ``ended`` on the next tick.
        """
        if mask is None:
            if env_index is None or (
                isinstance(env_index, slice) and env_index == slice(None)
            ):
                self._reset_all()
                return
            mask = torch.zeros_like(self.in_contact)
            mask[env_index] = True
        else:
            # Legacy byte masks need logical negation before indexing pair endpoints.
            mask = torch.as_tensor(mask, dtype=torch.bool, device=self.env.device)
            mask = mask.expand_as(self.in_contact)
        self._discard_pairs(mask)
        self._was = self._was & ~mask
        self.started, self.ended = self.started & ~mask, self.ended & ~mask
        self.contact_time = self.contact_time.masked_fill(mask, 0)
        self.air_time = self.air_time.masked_fill(mask, 0)

    def sync_to(self, cpu_env, b: int = 0):
        """Write the contact readings of world ``b`` into the ``contact`` sensors of the CPU objects."""
        objs = cpu_env.objects
        p = self.pairs
        sel = torch.nonzero(p["world"] == b).flatten()
        records = []
        for o in objs:
            o.contact.clear()
        for a, c, n, d, pt, force in zip(
            p["a"][sel].tolist(),
            p["b"][sel].tolist(),
            p["normal"][sel].cpu().numpy(),
            p["depth"][sel].tolist(),
            p["point"][sel].cpu().numpy(),
            p["force"][sel].tolist(),
            strict=True,
        ):
            record = Contact(objs[a], objs[c], n, d, pt, force)
            records.append(record)
            _mark_contact(record)
        cpu_env._contacts = records
        # Timers are complete readings. Calling Contact2D.tick would advance them twice.
        net = self.force[b].cpu().numpy()
        times = torch.stack((self.contact_time[b], self.air_time[b]), dim=-1).tolist()
        flags = torch.stack(
            (self.started[b], self.ended[b], self._was[b]), dim=-1
        ).tolist()
        for i, obj in enumerate(objs):
            sensor = obj.contact
            sensor.force = net[i].reshape(2, 1).copy()
            sensor.contact_time, sensor.air_time = times[i]
            sensor.started, sensor.ended, sensor._was_in_contact = flags[i]
