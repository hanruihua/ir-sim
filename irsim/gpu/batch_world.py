"""Device-resident batched IR-SIM world in PyTorch (opt-in GPU backend).

Steps ``B`` worlds of ``N`` robots as ``(B, N, ...)`` tensors on a torch device,
reproducing the NumPy/numba path of :mod:`irsim` for the supported subset. The
worlds may be identical copies of one scenario or differ in their obstacles and
robot states.

Supported:

* ``kinematics: diff`` with velocity clipping to ``vel_min``/``vel_max``, Euler
  integration and heading wrap to ``[-pi, pi)``, and ``kinematics: omni``
  (body-frame velocity, heading unchanged);
* static rectangle obstacles and static circle obstacles, per world;
* moving circle obstacles whose velocity is given at every step, each with its
  own radius;
* ``collision_mode: stop``: a robot whose body intersects any other body after a
  step keeps its state from the next step on until the intersection ends; bodies
  are the same geometries as in IR-SIM (``Point.buffer(radius)`` polygons for
  circles, rectangles as boxes) and the intersection test is exact
  (separating-axis test), needed only for pairs in the thin band between the
  inscribed and circumscribed circles; and ``collision_mode: unobstructed`` (no
  body collisions, nothing stops);
* ``lidar2d`` without noise: the batched caster of
  :mod:`irsim.lib.algorithm.ray_cast2d_batch` ported to tensors (range pairing,
  beam-segment intersections, circle pre-test then the exact edge test around
  the entry point, all edges when the beam starts inside the circle, misses read
  ``range_max``), with a mounting yaw ``offset_theta`` and the switches
  ``robots_visible`` / ``moving_visible`` for whether LiDARs see robots and
  moving obstacles; ``cast(index)`` casts a subset of the sensors;
* ``set_robot_state`` to reset individual robots.

Not supported: behaviors (ORCA, RVO, dash, ...), other kinematics, polygon or
line obstacles, maps, contact dynamics and sensor noise.

``dtype=torch.float64`` reproduces the CPU results to about 1e-13 m;
``torch.float32`` to about 1e-5 m (rare grazing-beam hit/miss flips) and is the
precision GPU simulators usually run at. Unsupported features raise
``NotImplementedError``; the default :func:`irsim.make` path is unchanged.

Example::

    import irsim
    from irsim.gpu import TorchBatchWorld

    env = irsim.make("world.yaml", display=False)         # resolves the YAML as usual
    world = TorchBatchWorld.from_env(env, num_envs=1024, device="cuda")
    for _ in range(100):
        ranges, states = world.step(actions)              # (N, 2) shared or (B, N, 2) per world
        # ranges (B, N, beams), states (B, N, 3) stay on the device
"""

from __future__ import annotations

import math

import numpy as np
import torch

ORIGIN_EPS = 1e-9  # irsim.lib.algorithm.ray_casting_2d.ORIGIN_EPS
_NEIGHBOURS = (-1, 0, 1)


def _circle_polygon(radius: float):
    """Vertices of IR-SIM's circle body (``Point(0, 0).buffer(radius)``), sorted by angle as in
    ``LidarBatchCaster._circle_arrays``: ``(vertices (M, 2), angles (M,), inscribed radius)``."""
    from shapely.geometry import Point

    coords = np.asarray(Point(0.0, 0.0).buffer(radius).exterior.coords, dtype=float)[
        :-1
    ]
    coords = coords - coords.mean(axis=0)
    angles = np.arctan2(coords[:, 1], coords[:, 0])
    order = np.argsort(angles)
    verts, angles = coords[order], angles[order]
    mid = 0.5 * (verts + np.roll(verts, -1, axis=0))
    return verts, angles, float(np.hypot(mid[:, 0], mid[:, 1]).min())


def _unit_circle_polygon():
    """``Point(0, 0).buffer(1)`` sorted by angle; IR-SIM's circle of radius r is r times these vertices
    (shapely builds the buffer by scaling the same unit directions)."""
    return _circle_polygon(1.0)


def _rect_vertices(cx, cy, length, width, theta=0.0):
    """Corners of IR-SIM's rectangle body (centred box rotated by ``theta``)."""
    hx, hy = length / 2, width / 2
    local = np.array([[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]])
    c, s = math.cos(theta), math.sin(theta)
    return np.stack(
        (
            local[:, 0] * c - local[:, 1] * s + cx,
            local[:, 0] * s + local[:, 1] * c + cy,
        ),
        axis=1,
    )


def _is_rectangle(v, rtol=1e-6):
    """``v (4, 2)`` corners in order form a rectangle (right angles)."""
    e = np.roll(v, -1, axis=0) - v
    return all(
        abs(float(np.dot(e[i], e[(i + 1) % 4])))
        <= rtol * float(np.linalg.norm(e[i]) * np.linalg.norm(e[(i + 1) % 4]))
        for i in range(4)
    )


class TorchBatchWorld:
    """``B`` IR-SIM worlds on a torch device; see the module docstring."""

    def __init__(
        self,
        robots: dict,
        rectangles: np.ndarray,
        dt: float,
        lidar: dict | None,
        num_envs: int = 1,
        device: str = "cuda",
        dtype=torch.float32,
        chunk_elements: int = 1 << 26,
        circles=None,
        moving: dict | None = None,
        collision_mode: str = "stop",
        robots_visible: bool = True,
    ):
        """
        Args:
            robots: ``{"state": (N, 3) or (B, N, 3), "radius": float, "vel_min": (2,), "vel_max": (2,),
                "kinematics": "diff" (default) or "omni"}``.
            rectangles: ``(R, 4, 2)`` (shared) or ``(B, R, 4, 2)`` corner vertices of static rectangles (may be empty).
            dt: world step time.
            lidar: ``None`` or ``{"number", "range_max", "angle_range", "offset_theta" (default 0)}`` for every robot.
            num_envs: number of worlds ``B``.
            device, dtype: torch device and floating-point precision.
            chunk_elements: largest ``(pairs x beams)`` block processed at once.
            circles: ``None`` or static circle obstacles ``(C, 3)`` / ``(B, C, 3)`` as ``[x, y, radius]``.
            moving: ``None`` or ``{"state": (M, 2) / (B, M, 2), "radius": (M,), "vel_min": (2,), "vel_max": (2,),
                "visible": bool}``: omni circle obstacles with heading 0, velocity given to :meth:`step`.
            collision_mode: ``"stop"`` (bundle behaviour; robots and rectangles only) or ``"unobstructed"``.
            robots_visible: whether LiDARs see the other robots.
        """
        st = np.asarray(robots["state"], dtype=float)
        self.B, self.N = int(num_envs), int(st.shape[-2])
        self.device, self.dtype = torch.device(device), dtype
        self.dt = float(dt)
        self.radius = float(robots["radius"])
        self.kinematics = robots.get("kinematics", "diff")
        if self.kinematics not in ("diff", "omni"):
            raise NotImplementedError(
                "TorchBatchWorld supports diff and omni kinematics"
            )
        if collision_mode not in ("stop", "unobstructed"):
            raise NotImplementedError(
                "TorchBatchWorld supports collision_mode stop and unobstructed"
            )
        self.collision_mode, self.robots_visible = collision_mode, bool(robots_visible)
        self.chunk_elements = chunk_elements

        def t(a):
            return torch.as_tensor(
                np.asarray(a, dtype=float), dtype=dtype, device=self.device
            )

        self._t = t

        self.state = (
            t(st)[None].repeat(self.B, 1, 1) if st.ndim == 2 else t(st)
        ).contiguous()
        assert self.state.shape == (self.B, self.N, 3)
        self.vel_min, self.vel_max = (
            t(robots["vel_min"]).reshape(-1),
            t(robots["vel_max"]).reshape(-1),
        )
        verts, angles, r_in = _circle_polygon(self.radius)
        self.M = len(verts)
        self.local_verts, self.vert_angles, self.r_in = t(verts), t(angles), r_in
        uverts, uangles, _ = _unit_circle_polygon()
        self.unit_verts, self.unit_angles = t(uverts), t(uangles)
        self.stopped = torch.zeros(self.B, self.N, dtype=torch.bool, device=self.device)
        self.collided = torch.zeros(
            self.B, self.N, dtype=torch.bool, device=self.device
        )

        rv = np.asarray(rectangles, dtype=float)
        rv = rv.reshape(-1, 4, 2)[None].repeat(self.B, axis=0) if rv.ndim <= 3 else rv
        self.R = rv.shape[1]
        if self.R:
            self.rect_verts = t(rv)  # (B, R, 4, 2)
            sa, sb = (
                rv.reshape(self.B, -1, 2),
                np.roll(rv, -1, axis=2).reshape(self.B, -1, 2),
            )
            self.seg_a, self.seg_b = t(sa), t(sb)  # (B, G, 2)
            self.seg_box = t(
                np.stack(
                    (
                        np.minimum(sa[..., 0], sb[..., 0]),
                        np.maximum(sa[..., 0], sb[..., 0]),
                        np.minimum(sa[..., 1], sb[..., 1]),
                        np.maximum(sa[..., 1], sb[..., 1]),
                    ),
                    axis=-1,
                )
            )
            self.rect_center = t(rv.mean(axis=2))
            ex, ey = rv[:, :, 1] - rv[:, :, 0], rv[:, :, 3] - rv[:, :, 0]
            lx, ly = np.hypot(ex[..., 0], ex[..., 1]), np.hypot(ey[..., 0], ey[..., 1])
            self.rect_half = t(np.stack((lx / 2, ly / 2), axis=-1))
            self.rect_axes = t(
                np.stack((ex / lx[..., None], ey / ly[..., None]), axis=2)
            )

        self.C = 0
        if circles is not None and np.asarray(circles).size:
            cs = np.asarray(circles, dtype=float)
            cs = cs[None].repeat(self.B, axis=0) if cs.ndim == 2 else cs
            self.C = cs.shape[1]
            self.cir_center, self.cir_radius = (
                t(cs[..., :2]).contiguous(),
                t(cs[..., 2]).contiguous(),
            )
        self.Mv = 0
        self.moving_visible = False
        if moving is not None and np.asarray(moving["state"]).size:
            ms = np.asarray(moving["state"], dtype=float)
            ms = ms[None].repeat(self.B, axis=0) if ms.ndim == 2 else ms
            self.Mv = ms.shape[1]
            self.mov_pos = t(ms[..., :2]).contiguous()
            mr = np.asarray(moving["radius"], dtype=float)
            self.mov_radius = (
                t(mr)[None].repeat(self.B, 1) if mr.ndim == 1 else t(mr)
            ).contiguous()
            self.mov_vel_min = t(moving.get("vel_min", [-1, -1])).reshape(-1)
            self.mov_vel_max = t(moving.get("vel_max", [1, 1])).reshape(-1)
            self.moving_visible = bool(moving.get("visible", True))
        if collision_mode == "stop" and (self.C or self.Mv or not self.robots_visible):
            raise NotImplementedError(
                "collision_mode stop is implemented for robots and rectangles only"
            )

        if lidar is None:
            self.beams = 0
        else:
            self.beams = int(lidar["number"])
            self.range_max = float(lidar["range_max"])
            self.offset_theta = float(lidar.get("offset_theta", 0.0))
            angle_range = min(max(float(lidar["angle_range"]), 0.0), 2 * math.pi)
            amin, amax = (
                (-angle_range / 2, angle_range / 2) if self.beams > 1 else (0.0, 0.0)
            )
            self.angle_list = torch.as_tensor(
                np.linspace(amin, amax, num=self.beams), dtype=dtype, device=self.device
            )
        self.ranges = None
        self._bi = torch.arange(self.B, device=self.device).repeat_interleave(self.N)
        self._ni = torch.arange(self.N, device=self.device).repeat(self.B)

    # ----------------------------------------------------------- constructors
    @classmethod
    def from_config(cls, config: dict, **kwargs) -> TorchBatchWorld:
        """Build from the ``world`` / ``robot`` / ``obstacle`` dictionary of an IR-SIM YAML file
        (manual robot states and rectangle obstacles with explicit states)."""
        w = config["world"]
        if w.get("collision_mode", "stop") != "stop":
            raise NotImplementedError(
                "TorchBatchWorld supports collision_mode: stop only"
            )
        groups = (
            config["robot"] if isinstance(config["robot"], list) else [config["robot"]]
        )
        if (
            len(groups) != 1
            or groups[0].get("kinematics", {}).get("name") != "diff"
            or groups[0].get("shape", {}).get("name") != "circle"
        ):
            raise NotImplementedError(
                "TorchBatchWorld supports one group of diff-drive circle robots"
            )
        rob = groups[0]
        rects = []
        for group in config.get("obstacle", []) or []:
            shapes, states = group["shape"], group["state"]
            if isinstance(shapes, dict):
                shapes = [shapes] * len(states)
            for shp, st in zip(shapes, states, strict=False):
                if shp.get("name") != "rectangle":
                    raise NotImplementedError(
                        "TorchBatchWorld supports rectangle obstacles only"
                    )
                rects.append(
                    _rect_vertices(
                        st[0],
                        st[1],
                        shp["length"],
                        shp["width"],
                        st[2] if len(st) > 2 else 0.0,
                    )
                )
        sensors = rob.get("sensors", []) or []
        lid = next((s for s in sensors if s.get("name") == "lidar2d"), None)
        if lid is not None and (
            lid.get("noise", False) or lid.get("offset") not in (None, [0, 0, 0])
        ):
            raise NotImplementedError(
                "TorchBatchWorld supports noise-free lidar2d without offset"
            )
        lidar = (
            None
            if lid is None
            else {
                "number": lid["number"],
                "range_max": lid.get("range_max", 10.0),
                "angle_range": lid.get("angle_range", math.pi),
            }
        )
        robots = {
            "state": np.asarray(rob["state"], dtype=float).reshape(-1, 3),
            "radius": rob["shape"]["radius"],
            "vel_min": rob.get("vel_min", [-1, -1]),
            "vel_max": rob.get("vel_max", [1, 1]),
        }
        return cls(
            robots,
            np.asarray(rects).reshape(-1, 4, 2),
            w.get("step_time", 0.1),
            lidar,
            **kwargs,
        )

    @classmethod
    def from_env(cls, env, **kwargs) -> TorchBatchWorld:
        """Build from a constructed :class:`irsim.env.EnvBase` (``irsim.make(...)``), so that every
        scenario IR-SIM resolves from YAML (distributions, defaults) is supported as it stands."""
        from irsim.world.sensors.lidar2d import Lidar2D

        if env._world_param.collision_mode != "stop":
            raise NotImplementedError(
                "TorchBatchWorld supports collision_mode: stop only"
            )
        robots = list(env.robot_list)
        if not robots:
            raise NotImplementedError("TorchBatchWorld needs at least one robot")
        for r in robots:
            if r.kinematics != "diff" or r.shape != "circle":
                raise NotImplementedError(
                    "TorchBatchWorld supports diff-drive circle robots only"
                )
        radii = {float(r.radius) for r in robots}
        vmin = {tuple(np.asarray(r.vel_min, dtype=float).reshape(-1)) for r in robots}
        vmax = {tuple(np.asarray(r.vel_max, dtype=float).reshape(-1)) for r in robots}
        if len(radii) != 1 or len(vmin) != 1 or len(vmax) != 1:
            raise NotImplementedError(
                "TorchBatchWorld needs identical radius and velocity limits for all robots"
            )
        lidars = [[s for s in r.sensors if type(s) is Lidar2D] for r in robots]
        if any(len(ls) > 1 for ls in lidars) or len({len(ls) for ls in lidars}) != 1:
            raise NotImplementedError(
                "TorchBatchWorld supports at most one lidar2d per robot, on all or none"
            )
        lidar = None
        if lidars[0]:
            s0 = lidars[0][0]
            keys = {
                (
                    s.number,
                    float(s.range_max),
                    float(s.angle_range),
                    bool(s.noise),
                    tuple(np.asarray(s.offset, dtype=float).reshape(-1)[:3]),
                )
                for ls in lidars
                for s in ls
            }
            if (
                len(keys) != 1
                or s0.noise
                or any(
                    abs(v) > 0
                    for v in np.asarray(s0.offset, dtype=float).reshape(-1)[:3]
                )
            ):
                raise NotImplementedError(
                    "TorchBatchWorld supports one identical noise-free lidar2d without offset"
                )
            lidar = {
                "number": s0.number,
                "range_max": s0.range_max,
                "angle_range": s0.angle_range,
            }
        rects = []
        for obj in env.obstacle_list:
            if not getattr(obj, "static", False):
                raise NotImplementedError(
                    "TorchBatchWorld supports static obstacles only"
                )
            coords = np.asarray(obj.geometry.exterior.coords, dtype=float)[:-1]
            if coords.shape[0] != 4 or not _is_rectangle(coords):
                raise NotImplementedError(
                    "TorchBatchWorld supports rectangle obstacles only"
                )
            rects.append(coords)
        state = np.stack(
            [np.asarray(r.state, dtype=float).reshape(-1)[:3] for r in robots]
        )
        return cls(
            {
                "state": state,
                "radius": radii.pop(),
                "vel_min": list(vmin.pop()),
                "vel_max": list(vmax.pop()),
            },
            np.asarray(rects).reshape(-1, 4, 2),
            env._world_param.step_time,
            lidar,
            **kwargs,
        )

    # ------------------------------------------------------------------ step
    @torch.no_grad()
    def step(self, actions, moving_vel=None, cast: bool = True):
        """Advance all worlds by one step. ``actions``: ``(N, 2)`` shared by every world or ``(B, N, 2)``
        (diff: linear, angular; omni: forward, lateral in the body frame). ``moving_vel``: ``(B, M, 2)``
        world-frame velocities of the moving obstacles. Returns ``(ranges (B, N, beams) or None, states (B, N, 3))``."""
        a = torch.as_tensor(
            np.asarray(actions) if not torch.is_tensor(actions) else actions,
            dtype=self.dtype,
            device=self.device,
        )
        if a.dim() == 2:
            a = a[None].expand(self.B, -1, -1)
        v = torch.minimum(
            torch.maximum(a, self.vel_min), self.vel_max
        )  # np.clip(vel, min, max)
        moving = ~self.stopped
        x, y, th = self.state.unbind(-1)
        if self.kinematics == "diff":
            vx, wz = v[..., 0], v[..., 1]
            nx = torch.where(moving, x + vx * torch.cos(th) * self.dt, x)
            ny = torch.where(moving, y + vx * torch.sin(th) * self.dt, y)
            nth = torch.where(moving, self._wrap(th + wz * self.dt), th)
        else:  # omni_kinematics
            fwd, lat = v[..., 0], v[..., 1]
            c, s = torch.cos(th), torch.sin(th)
            nx = torch.where(moving, x + (fwd * c - lat * s) * self.dt, x)
            ny = torch.where(moving, y + (fwd * s + lat * c) * self.dt, y)
            nth = th
        self.state = torch.stack((nx, ny, nth), dim=-1)
        if self.Mv and moving_vel is not None:
            mv = torch.minimum(
                torch.maximum(moving_vel.to(self.dtype), self.mov_vel_min),
                self.mov_vel_max,
            )
            self.mov_pos = self.mov_pos + mv * self.dt
        if self.beams and cast:
            self.ranges = self.cast()
        if self.collision_mode == "stop":
            self.collided = self._collisions()
            self.stopped = (
                self.collided.clone()
            )  # stop mode: stop_flag = any colliding object
        return self.ranges, self.state

    @torch.no_grad()
    def set_robot_state(self, bi, ni, state, recast: bool = True):
        """Place robots ``(bi, ni)`` (index tensors) at ``state (S, 3)``; with ``recast`` their scans are
        cast from the new pose (the other robots keep the scans of the last step)."""
        self.state[bi, ni] = state.to(self.dtype)
        if self.beams and recast and self.ranges is not None and bi.numel():
            self.ranges[bi, ni] = self.cast((bi, ni))

    @staticmethod
    def _wrap(theta):
        return torch.remainder(theta + math.pi, 2 * math.pi) - math.pi

    def _world_vertices(self):
        """Robot polygons in the world frame ``(B, N, M, 2)``."""
        x, y, th = self.state.unbind(-1)
        c, s = torch.cos(th)[..., None], torch.sin(th)[..., None]
        vx, vy = self.local_verts[:, 0], self.local_verts[:, 1]
        return torch.stack(
            (vx * c - vy * s + x[..., None], vx * s + vy * c + y[..., None]), dim=-1
        )

    # ------------------------------------------------------------ collisions
    def _collisions(self):
        """``(B, N)`` robots whose body intersects any rectangle or other robot (``shapely.intersects`` semantics)."""
        B, N, r = self.B, self.N, self.radius
        pos = self.state[..., :2]
        hit = torch.zeros(B, N, dtype=torch.bool, device=self.device)
        verts = None
        if self.R:
            d = pos[:, :, None, :] - self.rect_center[:, None]  # (B, N, R, 2)
            local = torch.stack(
                (
                    torch.sum(d * self.rect_axes[:, None, :, 0], -1),
                    torch.sum(d * self.rect_axes[:, None, :, 1], -1),
                ),
                -1,
            ).abs()
            excess = torch.clamp(local - self.rect_half[:, None], min=0.0)
            dist = torch.sqrt(torch.sum(excess * excess, -1))  # 0 inside the rectangle
            sure = dist <= self.r_in
            maybe = (dist <= r) & ~sure
            hit |= sure.any(-1)
            if bool(maybe.any()):
                bi, ni, ri = torch.nonzero(maybe, as_tuple=True)
                verts = self._world_vertices() if verts is None else verts
                hit[bi, ni] |= self._sat(verts[bi, ni], self.rect_verts[bi, ri])
        if N > 1:
            dx = pos[:, :, None, 0] - pos[:, None, :, 0]
            dy = pos[:, :, None, 1] - pos[:, None, :, 1]
            dist = torch.sqrt(dx * dx + dy * dy)
            eye = torch.eye(N, dtype=torch.bool, device=self.device)[None]
            sure = (dist <= 2 * self.r_in) & ~eye
            maybe = (dist <= 2 * r) & ~sure & ~eye
            hit |= sure.any(-1)
            if bool(maybe.any()):
                bi, ni, nj = torch.nonzero(maybe, as_tuple=True)
                verts = self._world_vertices() if verts is None else verts
                hit[bi, ni] |= self._sat(verts[bi, ni], verts[bi, nj])
        return hit

    @staticmethod
    def _sat(P, Q):
        """Separating-axis intersection test of convex polygons ``P (K, m, 2)`` and ``Q (K, n, 2)`` -> ``(K,)``;
        touching counts as intersecting, like ``shapely.intersects``."""

        def normals(V):
            E = torch.roll(V, -1, dims=1) - V
            return torch.stack((-E[..., 1], E[..., 0]), -1)

        axes = torch.cat((normals(P), normals(Q)), dim=1)
        pP = torch.einsum("kav,kmv->kam", axes, P)
        pQ = torch.einsum("kav,knv->kan", axes, Q)
        separated = (pP.max(-1).values < pQ.min(-1).values) | (
            pQ.max(-1).values < pP.min(-1).values
        )
        return ~separated.any(-1)

    # ----------------------------------------------------------------- lidar
    @torch.no_grad()
    def cast(self, index=None):
        """Nearest hit per beam. ``index=None``: all sensors, ``(B, N, K)``; ``index=(bi, ni)``: those sensors,
        ``(S, K)``. Every sensor is paired only with the primitives inside its range, the surviving pairs are
        intersected with all beams of the sensor and folded with a minimum."""
        K = self.beams
        bi, ni = (self._bi, self._ni) if index is None else index
        st = self.state[bi, ni]  # (S, 3)
        ang = (st[:, 2] + self.offset_theta)[:, None] + self.angle_list
        D = torch.stack((torch.cos(ang), torch.sin(ang)), -1)  # (S, K, 2)
        origin = st[:, :2]
        best = torch.full(
            (bi.shape[0] * K,), float("inf"), dtype=self.dtype, device=self.device
        )
        if self.R:
            self._segments(bi, origin, D, best)
        if self.C:
            self._circles(
                bi, origin, D, best, self.cir_center, self.cir_radius, None, None
            )
        if self.Mv and self.moving_visible:
            self._circles(
                bi, origin, D, best, self.mov_pos, self.mov_radius, None, None
            )
        if self.robots_visible and self.N > 1:
            rad = torch.full(
                (self.B, self.N), self.radius, dtype=self.dtype, device=self.device
            )
            self._circles(
                bi, origin, D, best, self.state[..., :2], rad, self.state[..., 2], ni
            )
        out = torch.clamp(best.view(-1, K), max=self.range_max)
        return out.view(self.B, self.N, K) if index is None else out

    def _lidar(self):
        return self.cast()

    def _fold(self, best, si, t):
        K = self.beams
        idx = (si * K)[:, None] + torch.arange(K, device=self.device)[None]
        best.scatter_reduce_(
            0, idx.reshape(-1), t.reshape(-1), reduce="amin", include_self=True
        )

    def _ray_segments(self, origin, D, A, Bv, maxr):
        """Port of ``lidar_batch._pair_segment_distances``: rays ``origin``, ``D`` against segments ``A``, ``Bv``
        (broadcast together) -> distances, ``inf`` where missed; collinear overlaps as in the caster."""
        V = Bv - A
        AO = A - origin
        denom = D[..., 0] * V[..., 1] - D[..., 1] * V[..., 0]
        num_t = AO[..., 0] * V[..., 1] - AO[..., 1] * V[..., 0]
        num_u = AO[..., 0] * D[..., 1] - AO[..., 1] * D[..., 0]
        crossing = denom != 0
        safe = torch.where(crossing, denom, torch.ones_like(denom))
        t = num_t / safe
        u = num_u / safe
        valid = crossing & (u >= 0) & (u <= 1) & (t > ORIGIN_EPS) & (t <= maxr)
        t = torch.where(valid, t, torch.full_like(t, float("inf")))
        coll = ~crossing & (num_t.abs() <= ORIGIN_EPS)
        if bool(coll.any()):
            dA = torch.sum(AO * D, -1)
            dB = torch.sum((Bv - origin) * D, -1)
            lo, hi = torch.minimum(dA, dB), torch.maximum(dA, dB)
            hitd = torch.where(lo > ORIGIN_EPS, lo, torch.clamp(hi, max=maxr))
            ok = coll & (hi > ORIGIN_EPS) & (lo <= maxr) & (hitd <= maxr)
            t = torch.where(ok, hitd, t)
        return t

    def _segments(self, bi, origin, D, best):
        r, K = self.range_max, self.beams
        ox, oy = origin[:, 0:1], origin[:, 1:2]
        bx = self.seg_box[bi]  # (S, G, 4)
        near = (
            (bx[..., 0] <= ox + r)
            & (bx[..., 1] >= ox - r)
            & (bx[..., 2] <= oy + r)
            & (bx[..., 3] >= oy - r)
        )
        si, gi = torch.nonzero(near, as_tuple=True)
        block = max(1, self.chunk_elements // K)
        for p0 in range(0, si.shape[0], block):
            s, g = si[p0 : p0 + block], gi[p0 : p0 + block]
            w = bi[s]
            t = self._ray_segments(
                origin[s][:, None],
                D[s],
                self.seg_a[w, g][:, None],
                self.seg_b[w, g][:, None],
                r,
            )
            self._fold(best, s, t)

    def _circles(self, bi, origin, D, best, centers, radii, thetas, self_index):
        """Beams against circle bodies (``Point.buffer`` polygons): ``centers (B, C, 2)``, ``radii (B, C)``,
        ``thetas (B, C)`` or ``None`` (heading 0), ``self_index (S,)`` = the circle that is the sensor's own body."""
        K, M, rmax = self.beams, self.M, self.range_max
        cen_s, rad_s = centers[bi], radii[bi]  # (S, C, 2), (S, C)
        dx = origin[:, None, 0] - cen_s[..., 0]
        dy = origin[:, None, 1] - cen_s[..., 1]
        near = dx * dx + dy * dy <= (rmax + rad_s) ** 2
        if self_index is not None:
            near[torch.arange(bi.shape[0], device=self.device), self_index] = False
        si, ci = torch.nonzero(near, as_tuple=True)
        if si.shape[0] == 0:
            return
        nb = torch.tensor(_NEIGHBOURS, device=self.device)[None]
        block = max(1, self.chunk_elements // K)
        for p0 in range(0, si.shape[0], block):
            s, c = si[p0 : p0 + block], ci[p0 : p0 + block]
            w = bi[s]
            Op, Dp, cen, r = origin[s], D[s], centers[w, c], radii[w, c]
            oc = Op - cen
            bq = oc[:, None, 0] * Dp[..., 0] + oc[:, None, 1] * Dp[..., 1]
            cc = (oc[:, 0] ** 2 + oc[:, 1] ** 2 - r * r)[:, None]
            disc = bq * bq - cc
            sq = torch.sqrt(torch.clamp(disc, min=0.0))
            t_in, t_out = -bq - sq, -bq + sq
            touches = (disc >= 0) & (t_out > ORIGIN_EPS) & (t_in <= rmax)
            pi_, ki = torch.nonzero(touches, as_tuple=True)
            if pi_.shape[0] == 0:
                continue
            Ok, Dk, tin = Op[pi_], Dp[pi_, ki], t_in[pi_, ki]
            cen_q, r_q = cen[pi_], r[pi_]
            th_c = torch.zeros_like(r_q) if thetas is None else thetas[w[pi_], c[pi_]]
            cth, sth = torch.cos(th_c), torch.sin(th_c)

            def world(idx, r_q=r_q, cth=cth, sth=sth, cen_q=cen_q):
                """Polygon vertices ``idx (Q, J)`` of each hit circle, world frame."""
                lv = self.unit_verts[idx] * r_q[:, None, None]
                return torch.stack(
                    (
                        lv[..., 0] * cth[:, None]
                        - lv[..., 1] * sth[:, None]
                        + cen_q[:, None, 0],
                        lv[..., 0] * sth[:, None]
                        + lv[..., 1] * cth[:, None]
                        + cen_q[:, None, 1],
                    ),
                    -1,
                )

            t_q = torch.full(
                (pi_.shape[0],), float("inf"), dtype=self.dtype, device=self.device
            )
            inside = tin <= ORIGIN_EPS
            out = ~inside
            if bool(out.any()):
                p = Ok[out] + tin[out, None] * Dk[out]
                phi = (
                    torch.atan2(p[:, 1] - cen_q[out, 1], p[:, 0] - cen_q[out, 0])
                    - th_c[out]
                )
                phi = torch.remainder(phi + math.pi, 2 * math.pi) - math.pi
                j = (
                    torch.searchsorted(self.unit_angles, phi.contiguous(), right=True)
                    - 1
                )
                idx = torch.zeros(
                    (pi_.shape[0], 3), dtype=torch.long, device=self.device
                )
                idx[out] = (j[:, None] + nb) % M
                A, Bv = world(idx)[out], world((idx + 1) % M)[out]
                t_q[out] = (
                    self._ray_segments(Ok[out][:, None], Dk[out][:, None], A, Bv, rmax)
                    .min(-1)
                    .values
                )
            if bool(inside.any()):
                allv = torch.arange(M, device=self.device)[None].expand(
                    pi_.shape[0], -1
                )
                A = world(allv)[inside]
                t_q[inside] = (
                    self._ray_segments(
                        Ok[inside][:, None],
                        Dk[inside][:, None],
                        A,
                        torch.roll(A, -1, dims=1),
                        rmax,
                    )
                    .min(-1)
                    .values
                )
            t = torch.full(
                (s.shape[0], K), float("inf"), dtype=self.dtype, device=self.device
            )
            t[pi_, ki] = t_q
            self._fold(best, s, t)

    # --------------------------------------------------------------- helpers
    def numpy(self):
        """Host copies ``(ranges (B, N, K) or None, states (B, N, 3), stopped (B, N))`` of the current step."""
        return (
            None if self.ranges is None else self.ranges.cpu().numpy(),
            self.state.cpu().numpy(),
            self.stopped.cpu().numpy(),
        )
