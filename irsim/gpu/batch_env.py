"""General batched IR-SIM environment on a torch device, built once from a CPU environment.

Workflow::

    import irsim
    env = irsim.make("world.yaml", display=False)        # the scenario is resolved by the CPU IR-SIM as usual
    genv = env.to_gpu(num_envs=1024, device="cuda")      # every object, goal and sensor is copied to tensors
    for _ in range(1000):
        genv.step()                                      # behaviours, or genv.step(actions) for the robots
    genv.sync_to(env, 0)                                  # write world 0 back into the CPU objects (to render)

``BatchEnv`` steps ``B`` copies of the environment as ``(B, O, ...)`` tensors, ``O`` objects per world in the
order of ``env.objects`` (robots first). One step follows :meth:`irsim.env.EnvBase.step`: command (action or
behaviour) clipped to the velocity range, kinematics, sensors, then arrival, collision and stop flags.

Covered (each checked against the CPU path in ``tests/test_gpu_batch_env.py``):

* kinematics ``diff``, ``omni``, ``omni_angular``, ``acker`` (``steer`` and ``angular`` modes) and static
  objects, heterogeneous within one world; velocity limits and acceleration windows (``acce``);
* shapes ``circle``, ``rectangle``, ``polygon`` (convex or not) and ``linestring``, for robots and obstacles;
  bodies are the CPU geometries (a circle is the ``Point.buffer`` polygon) and ``intersects`` is exact;
* ``collision_mode``: ``stop``, ``unobstructed``, ``unobstructed_obstacles``, ``reactive``; ``unobstructed``
  objects;
* goals (one or several way-points), ``arrive_mode`` ``position`` / ``state``, arrive / collision / stop flags,
  ``done``;
* ``lidar2d`` sensors with their own beam number, range, field of view and mounting offset, and with
  ``has_velocity`` (:attr:`BatchEnv.lidar_velocity`); ``fmcw_lidar2d`` sensors with their Doppler velocity per
  beam, motion-compensated or not (:attr:`BatchEnv.radial_velocity`); range and velocity noise are drawn on
  the device (same distribution, not the same numbers as the CPU);
* the ``dash`` behaviour of every kinematics, with ``wander`` (a new random goal on arrival) and ``loop``
  (way-points repeated, or goal and start pose alternated);
* the ``rvo`` behaviour of ``diff`` and ``omni`` objects (:mod:`irsim.gpu.rvo`): modes ``rvo``, ``hrvo`` and
  ``vo``, line-string obstacles, ``target_roles``, all its parameters. ``reactive_update="sequential"`` (default)
  moves the objects one after another as the CPU does, so each one sees the objects before it in the list where
  this step has put them; ``"synchronous"`` lets all of them decide from the state at the start of the step in
  one evaluation (about 1.6 times faster at 1,024 worlds, not the CPU's order). The decisions are the CPU's
  except where its own choice hangs on the last bit (about one decision in a thousand, see the tests);
* the Social Force Model (:mod:`irsim.gpu.sfm`) in both CPU forms: ``behavior: {name: sfm}`` on ``diff`` and
  ``omni`` objects (each object at its turn, like ``rvo``) and ``group_behavior: {name: sfm}`` on a group
  (every member from the state at the start of the step, with the coherence, repulsion and gaze forces of
  ``social_groups``); an action given to a member replaces its group velocity;
* kinematics noise and LiDAR angle noise (drawn on the device like the range noise);
* ``reset``, ``set_state``, ``set_goal``, ``place`` (episode resets: any objects of any worlds, only their
  own sensors cast again); ``status = False`` to skip the flags when a task decides arrival and collision
  itself; per-world states and goals; a different scene in every world
  (:meth:`BatchEnv.from_envs`: the same objects, with their own poses, goals and sizes).

Behaviours without a tensor version - the ``orca`` group behaviour (it runs the ``pyrvo`` library) and behaviours
registered by the user - are refused at transfer unless ``cpu_behaviors=True`` is passed: then every world keeps
its CPU environment, which computes those velocities at each step from the world's current state, while
kinematics, collisions and sensors stay on the device. That is exact and needs no port, but costs a Python pass
per world, so it suits tens of worlds.

* the grid map of the world (``obstacle_map``): LiDAR rays walk the occupancy grid and stop where they cross
  between a free and an occupied cell, which is where the CPU ray meets the map's boundary lines; collisions use
  the CPU rule (an occupied cell centre within half a cell of the body, or the body crossing a boundary line).
  One map per world, the same grid size in every scene; each scene may have its own grid;

* ``collision_mode: contact`` (:mod:`irsim.gpu.contact`): bodies that overlap after the kinematic step are pushed
  apart as rigid bodies by the CPU rules - mass, inertia, traction against ground friction, friction cones at
  immovable bodies, drive lag, restitution - for circles, convex and non-convex polygons and line strings;
  pushable bodies without kinematics coast under ground friction. The readings of the ``contact2d`` sensor
  are kept for every object in :attr:`BatchEnv.contact` (``in_contact``, ``force``, ``contact_time``,
  ``air_time``, ``started``, ``ended``, and the contact pairs of the last step). The pairs of one step are
  resolved in the CPU order except among pairs at the same distance from the immovable bodies, where the CPU
  follows its spatial index (see :mod:`irsim.gpu.contact`).

Not covered yet (``NotImplementedError`` at transfer, never a silent difference): a grid map together with
``collision_mode: contact``.

``dtype=torch.float64`` reproduces the CPU states and scans to about 1e-12; ``torch.float32`` to about 1e-5
(rare hit/miss flips of grazing beams and of contacts closer than that).
"""

from __future__ import annotations

import math
from collections import deque

import numpy as np
import torch

from irsim.gpu._batch import SceneBatch, sensor_groups
from irsim.gpu._geometry import PASSIVE, transform_xy, velocity_xy
from irsim.gpu._geometry import unit_circle_polygon as _unit_circle
from irsim.gpu._geometry import wrap_to_pi as _wrap
from irsim.gpu._scene import KINEMATICS as KINEMATICS
from irsim.gpu._scene import RVO_MODES as RVO_MODES
from irsim.gpu._scene import SFM_PARAMS as SFM_PARAMS
from irsim.gpu._scene import read_sfm_params as read_sfm_params
from irsim.gpu._scene import spec_from_env as spec_from_env
from irsim.gpu._state import current_goal
from irsim.gpu.rvo import ROLES as RVO_ROLES
from irsim.gpu.rvo import STEP as RVO_STEP
from irsim.gpu.rvo import rvo_velocity as rvo_velocity
from irsim.gpu.sfm import sfm_group_velocity as sfm_group_velocity
from irsim.gpu.sfm import sfm_velocity as sfm_velocity
from irsim.lib.algorithm.ray_casting_2d import ORIGIN_EPS as ORIGIN_EPS
from irsim.util.util import cross_2d as _cross
from irsim.world.map.obstacle_map import OCCUPANCY_THRESHOLD as OCCUPANCY_THRESHOLD

from .contact import BatchContact
from .contact import contact_spec as contact_spec


# --------------------------------------------------------------- tensor geometry
def _ray_segments(origin, D, A, Bv, maxr):
    """Rays ``origin``, ``D`` against segments ``A``, ``Bv`` (broadcast together) -> distances, ``inf`` where missed;
    port of ``lidar_batch._pair_segment_distances`` (collinear overlaps as in the caster)."""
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
        hitd = torch.where(
            lo > ORIGIN_EPS,
            lo,
            torch.minimum(hi, torch.as_tensor(maxr, dtype=hi.dtype, device=hi.device)),
        )
        ok = coll & (hi > ORIGIN_EPS) & (lo <= maxr) & (hitd <= maxr)
        t = torch.where(ok, hitd, t)
    return t


_NEIGHBOURS = (-1, 0, 1)


def _segments_touch(a, b, c, d):
    """Closed segments ``ab`` and ``cd`` share a point (broadcast); touching and collinear overlap count."""
    ab, cd = b - a, d - c
    o1, o2 = _cross(ab, c - a), _cross(ab, d - a)
    o3, o4 = _cross(cd, a - c), _cross(cd, b - c)
    general = (o1 * o2 <= 0) & (o3 * o4 <= 0) & ~((o1 == 0) & (o2 == 0))
    # collinear: the projections on the longer axis overlap
    col = (o1 == 0) & (o2 == 0)
    lo1, hi1 = torch.minimum(a, b), torch.maximum(a, b)
    lo2, hi2 = torch.minimum(c, d), torch.maximum(c, d)
    overlap = ((lo1 <= hi2) & (lo2 <= hi1)).all(-1)
    return general | (col & overlap)


def _point_in_polygon(p, V, n):
    """Points ``p (K, 2)`` inside or on the closed polygons ``V (K, m, 2)`` with ``n (K,)`` vertices (even-odd)."""
    m = V.shape[1]
    k = torch.arange(m, device=V.device)[None]
    nxt = torch.gather(V, 1, ((k + 1) % n[:, None])[..., None].expand(-1, -1, 2))
    valid = k < n[:, None]
    a, b = V, nxt
    py, px = p[:, None, 1], p[:, None, 0]
    straddle = (a[..., 1] > py) != (b[..., 1] > py)
    dy = b[..., 1] - a[..., 1]
    xint = a[..., 0] + (py - a[..., 1]) * (b[..., 0] - a[..., 0]) / torch.where(
        dy == 0, torch.ones_like(dy), dy
    )
    crossings = (straddle & (px < xint) & valid).sum(-1)
    return crossings % 2 == 1


def _point_shape_distance(p, V, n, closed, a, b, ok_edge):
    """Distance from the points ``p (K, N, 2)`` to the shapes ``V (K, m, 2)`` (``shapely.distance``): zero inside
    a closed polygon, else the distance to its edges ``a, b (K, 1, m, 2)`` where ``ok_edge (K, 1, m)``."""
    x = p[:, :, None]
    ab = b - a
    t = ((x - a) * ab).sum(-1) / (ab * ab).sum(-1).clamp(min=1e-30)
    q = a + t.clamp(0.0, 1.0)[..., None] * ab
    d = torch.sqrt(((x - q) ** 2).sum(-1))
    d = torch.where(ok_edge, d, torch.full_like(d, float("inf"))).min(-1).values
    K, N = p.shape[:2]
    inside = _point_in_polygon(
        p.reshape(K * N, 2), V.repeat_interleave(N, 0), n.repeat_interleave(N)
    ).view(K, N)
    return torch.where(inside & closed[:, None], torch.zeros_like(d), d)


def _shapes_intersect(Va, na, ca, Vb, nb, cb):
    """``shapely.intersects`` of shapes given as padded vertex lists ``V (K, m, 2)``, vertex counts ``n (K,)``
    and ``closed (K,)`` (polygon) or open (polyline): an edge pair touches, or one lies inside the other."""

    def edges(V, n, closed):
        m = V.shape[1]
        k = torch.arange(m, device=V.device)[None]
        nxt = torch.gather(V, 1, ((k + 1) % n[:, None])[..., None].expand(-1, -1, 2))
        valid = k < (n - (~closed).long())[:, None]
        return V, nxt, valid

    a0, a1, va = edges(Va, na, ca)
    b0, b1, vb = edges(Vb, nb, cb)
    touch = _segments_touch(a0[:, :, None], a1[:, :, None], b0[:, None], b1[:, None])
    hit = (touch & va[:, :, None] & vb[:, None]).flatten(1).any(-1)
    hit |= ca & _point_in_polygon(Vb[:, 0], Va, na)
    hit |= cb & _point_in_polygon(Va[:, 0], Vb, nb)
    return hit


# ------------------------------------------------------------------- environment
class BatchEnv:
    """``B`` IR-SIM worlds on a torch device; see the module docstring."""

    def __init__(
        self,
        spec: dict | list,
        num_envs: int | None = None,
        device: str = "cuda",
        dtype=torch.float32,
        chunk_elements: int = 1 << 26,
        seed: int = 0,
        reactive_update: str = "sequential",
        cpu_envs=None,
    ):
        batch = SceneBatch(spec, num_envs)
        spec = batch.first
        self.B, self.n_obj = batch.size, len(spec["names"])
        self.device, self.dtype = torch.device(device), dtype
        self.dt, self.mode, self.names = spec["dt"], spec["mode"], list(spec["names"])
        self.chunk_elements = chunk_elements
        if reactive_update not in ("sequential", "synchronous"):
            raise ValueError(
                "BatchEnv: reactive_update must be 'sequential' or 'synchronous'"
            )
        self.reactive_update = reactive_update
        #: ``False`` skips the arrive / collision / stop flags of every step (and the body-against-body test
        #: behind them), for a task that decides arrival and collision itself; the flags then keep their values
        self.status = True
        self.generator = torch.Generator(device=self.device).manual_seed(seed)

        self._init_cpu_behaviors(spec, cpu_envs)
        self._init_motion(batch)
        self._init_goals(batch)
        line_owners = self._init_geometry(batch)
        self._init_behaviors(spec, line_owners)
        self._init_sensors(spec["sensors"])
        #: contact solver and contact readings (``collision_mode: contact``), else ``None``
        self.contact = (
            BatchContact(self, batch.specs) if self.mode == "contact" else None
        )
        #: velocity each drive is at (contact mode); it differs from ``velocity`` while a contact holds a body back
        self.drive_velocity = (
            self.contact.drive_velocity0() if self.contact is not None else None
        )
        self._refresh_geometry(static=True)
        self._sensor_step()

    def _t(self, a):
        return torch.as_tensor(
            np.asarray(a, dtype=float), dtype=self.dtype, device=self.device
        )

    def _bool(self, a):
        return torch.as_tensor(np.asarray(a, dtype=bool), device=self.device)

    def _long(self, a):
        return torch.as_tensor(np.asarray(a, dtype=np.int64), device=self.device)

    def _init_cpu_behaviors(self, spec, cpu_envs):
        """Validate stateful fallback environments before expanding per-world arrays."""
        self.cpu_groups = [g for g in spec["groups"] if g["kind"] == "cpu"]
        self._cpu_envs = list(cpu_envs) if cpu_envs is not None else None
        if (np.asarray(spec["cpu_beh"], bool).any() or self.cpu_groups) and (
            self._cpu_envs is None or len(self._cpu_envs) != self.B
        ):
            raise ValueError(
                "BatchEnv: behaviours computed on the CPU need one CPU environment per world (they keep their "
                "own state): use BatchEnv.from_envs(envs, cpu_behaviors=True) with one environment per world"
            )

    def _init_motion(self, batch: SceneBatch):
        spec = batch.first
        robot = np.asarray(spec["robot"], bool)
        static = np.asarray(spec["static"], bool)
        kin = np.asarray(spec["kin"], np.int64)
        self.is_robot = self._bool(robot)
        self.static = self._bool(static)
        self.unobstructed = self._bool(spec["unobstructed"])
        self.kin = self._long(kin)
        self.state_dim = self._long(spec["state_dim"])
        self._any_pushed = bool(np.any(kin == PASSIVE))
        self.vel_min = self._t(spec["vel_min"])
        self.vel_max = self._t(spec["vel_max"])
        self.acce = self._t(spec["acce"])
        self.wheelbase = self._t(spec["wheelbase"])
        self.acker_angular = self._bool(spec["acker_angular"])
        self.kin_noise = self._bool(spec["kin_noise"])
        self.alpha = self._t(spec["alpha"])
        self.robot_index = self._long(np.flatnonzero(robot))
        self.moving_index = self._long(np.flatnonzero(~static))
        self._arange_o = torch.arange(self.n_obj, device=self.device)

        self._state0 = self._t(batch.per_world("state"))
        self.state = self._state0.clone()
        self.velocity = self._t(batch.per_world("velocity"))
        self.arrive = self._bool(batch.per_world("arrive"))
        self.collision = self._bool(batch.per_world("collision"))
        self.stop = self._bool(batch.per_world("stop"))

    def _init_goals(self, batch: SceneBatch):
        spec = batch.first
        self.goal_threshold = self._t(spec["goal_threshold"])
        self.arrive_state = self._bool(spec["arrive_state"])
        self.wander = self._bool(spec["wander"])
        self.loop = self._bool(spec["loop"])
        self.range_low = self._t(spec["rl"])
        self.range_high = self._t(spec["rh"])

        self._goals0 = self._t(batch.per_world("goals"))
        self._n_goals0 = self._long(batch.per_world("n_goals"))
        self._goal_dim0 = self._long(batch.per_world("goal_dim"))
        self.goals = self._goals0.clone()
        self.n_goals = self._n_goals0.clone()
        self.goal_dim = self._goal_dim0.clone()
        self.goal_index = torch.zeros_like(self.n_goals)
        self.init_goals = self._t(batch.per_world("init_goals"))
        self.n_init_goals = self._long(batch.per_world("n_init_goals"))
        self.init_goal_dim = self._long(batch.per_world("init_goal_dim"))
        self.init_state = self._t(batch.per_world("init_state"))

    def _init_geometry(self, batch: SceneBatch):
        """Build local geometry and return the object index of each line segment."""
        spec = batch.first
        self._static_dirty = True
        self._map_static = None
        self.is_map = self._bool(spec["is_map"])
        self.scene_of_world = torch.arange(self.B, device=self.device) % len(
            batch.specs
        )
        self.map = None
        grid_map = spec["map"]
        if grid_map is not None:
            self.map = {
                "obj": int(grid_map["obj"]),
                "grid": self._bool(np.stack([sp["map"]["grid"] for sp in batch.specs])),
                "reso": grid_map["reso"],
                "offset": grid_map["offset"],
                "seen": not bool(spec["unobstructed"][grid_map["obj"]]),
            }
        self.obj_radius = self._t(batch.per_world("obj_radius"))
        self.centroid_local = self._t(batch.per_world("centroid"))
        uv, ua, rin = _unit_circle()
        self.unit_verts, self.unit_angles, self.M = self._t(uv), self._t(ua), len(uv)
        circle = np.asarray(spec["circle"], bool)
        self.is_circle = self._bool(circle)
        self.cir_obj = self._long(np.flatnonzero(circle))
        self.cir_radius = self._t(batch.per_world("radius")[:, circle])
        self.cir_rin = self.cir_radius * rin
        self.cir_center_local = self._t(batch.per_world("center")[:, circle])
        self.C = int(circle.sum())

        pol = np.flatnonzero(~circle)
        self.pol_obj = self._long(pol)
        self.P = len(pol)
        counts, verts, centers, bounds = batch.polygons(pol)
        closed = np.asarray(spec["closed"], bool)[pol]
        self.pol_verts = self._t(verts)
        self.pol_n = self._long(counts)
        self.pol_closed = self._bool(closed)
        self.pol_center_local = self._t(centers)
        self.pol_bound = self._t(bounds)
        slot = np.empty(self.n_obj, int)
        slot[circle] = np.arange(self.C)
        slot[pol] = np.arange(self.P)
        self.slot = self._long(slot)
        return self._init_segments(pol, counts, closed, spec["linestring"])

    def _init_segments(self, pol, counts, closed, linestring):
        # Flatten edges in polygon order. Only closed shapes include the last-to-first edge.
        shape, start, end = [], [], []
        for k, n in enumerate(counts):
            for e in range(n if closed[k] else n - 1):
                shape.append(k)
                start.append(e)
                end.append((e + 1) % n)
        self.seg_pol = self._long(shape)
        self.seg_a_local = self.pol_verts[:, self.seg_pol, self._long(start)]
        self.seg_b_local = self.pol_verts[:, self.seg_pol, self._long(end)]
        self.seg_obj = self.pol_obj[self.seg_pol]
        visible = ~self.unobstructed & ~self.is_map
        self.seg_static = (self.static & visible)[self.seg_obj]
        self.seg_moving = (~self.static & visible)[self.seg_obj]
        self.cir_visible = visible[self.cir_obj]
        owners = pol[np.asarray(shape, dtype=int)]
        idx = np.flatnonzero(np.asarray(linestring, bool)[owners])
        self.line_seg_index = self._long(idx)
        return owners[idx]

    def _init_behaviors(self, spec, line_owners):
        self.dash = self._bool(spec["dash"])
        self.angle_tolerance = self._t(spec["angle_tolerance"])
        is_robot = np.asarray(spec["robot"], bool)
        is_line = np.asarray(spec["linestring"], bool)
        roles = np.asarray(spec["target_roles"])

        def masks(owners, target_roles, *, group=False):
            """Select neighbors once, then split disc objects from individual line segments."""
            role = np.asarray(target_roles)[:, None]
            selected = (
                (role == RVO_ROLES["all"])
                | ((role == RVO_ROLES["robot"]) & is_robot)
                | ((role == RVO_ROLES["obstacle"]) & ~is_robot)
            )
            if group:
                selected[:, owners] = True  # Role filters only apply outside the group.
            selected[np.arange(len(owners)), owners] = False
            return self._bool(selected & ~is_line), self._bool(selected[:, line_owners])

        rvo = np.flatnonzero(np.asarray(spec["rvo"], bool))
        self.rvo_obj = self._long(rvo)
        par = np.asarray(spec["rvo_params"])[rvo]
        (
            self.rvo_vxmax,
            self.rvo_vymax,
            self.rvo_acce,
            self.rvo_factor,
            self.rvo_threshold,
        ) = (self._t(column) for column in par[:, :5].T)
        self.rvo_mode = self._long(np.asarray(spec["rvo_mode"])[rvo])
        self.rvo_n_max = (
            int(np.ceil(2 * par[:, 2].max() / RVO_STEP)) + 1 if len(rvo) else 1
        )
        self.rvo_disc_mask, self.rvo_seg_mask = masks(rvo, roles[rvo])
        sfm = np.flatnonzero(np.asarray(spec["sfm"], bool))
        self.sfm_obj = self._long(sfm)
        self.sfm_par = self._t(np.asarray(spec["sfm_params"])[sfm])
        self.sfm_disc_mask, self.sfm_seg_mask = masks(sfm, roles[sfm])
        on_cpu = np.asarray(spec["cpu_beh"], bool)
        kind = np.full(self.n_obj, -1)
        kind[rvo], kind[sfm], kind[on_cpu] = 0, 1, 2
        self.reactive_kind = self._long(kind)
        self.reactive_obj = self._long(np.flatnonzero(kind >= 0))

        self.sfm_groups = []
        for g in spec["groups"]:
            if g["kind"] != "sfm":
                continue
            members = np.asarray(g["members"])
            m = len(members)
            discs, segments = masks(members, np.full(m, g["target_roles"]), group=True)
            same = np.zeros((m, m), bool)
            for social in g["social_groups"]:
                same[np.ix_(social, social)] = True
            self.sfm_groups.append(
                {
                    "members": self._long(members),
                    "par": self._t(np.tile(np.asarray(g["par"]), (m, 1))),
                    "disc_mask": discs,
                    "same": self._bool(same),
                    "grouped": self._bool(same.any(-1)),
                    "has_social": bool(same.any()),
                    "coherence": g["coherence"],
                    "repulsion": g["repulsion"],
                    "threshold": g["threshold"],
                    "gaze": g["gaze"],
                    "vision": g["vision"],
                    "seg_mask": segments,
                }
            )

    def _init_sensors(self, sensors):
        self.sensor_groups = []
        for settings, objects, positions in sensor_groups(sensors):
            number = settings.pop("number")
            angles = np.linspace(
                settings.pop("angle_min"), settings.pop("angle_max"), num=number
            )
            settings["offset"] = self._t(settings["offset"])
            self.sensor_groups.append(
                {
                    "obj": self._long(objects),
                    "pos": positions,
                    **settings,
                    "K": number,
                    "angles": self._t(angles),
                }
            )
        # The first _sensor_step fills ranges, validity and any velocity readings.

    # ------------------------------------------------------------ constructors
    @classmethod
    def from_envs(
        cls, envs, num_envs: int | None = None, cpu_behaviors: bool = False, **kwargs
    ) -> BatchEnv:
        """One world per CPU environment (repeated when ``num_envs`` is a multiple of their number): the
        environments must contain the same objects, but poses, goals and sizes may differ, e.g. scenes built
        from the same YAML with random obstacle placement, or with different obstacle fields.

        ``cpu_behaviors=True`` accepts behaviours that have no tensor version (``orca``, behaviours registered
        by the user): at every step the world is written into its CPU environment, which computes those
        velocities, and everything else stays on the device. It needs one environment per world and costs a
        Python pass per world, so it is for tens of worlds, not thousands."""
        envs = list(envs)
        return cls(
            [spec_from_env(e, cpu_behaviors) for e in envs],
            num_envs=num_envs,
            cpu_envs=envs if cpu_behaviors else None,
            **kwargs,
        )

    @classmethod
    def from_env(
        cls, env, num_envs: int = 1, cpu_behaviors: bool = False, **kwargs
    ) -> BatchEnv:
        """Copy a CPU :class:`irsim.env.EnvBase` (as built by :func:`irsim.make`) to ``num_envs`` worlds
        (``cpu_behaviors``: see :meth:`from_envs`; with it there is one world, the environment's own)."""
        return cls(
            spec_from_env(env, cpu_behaviors),
            num_envs=num_envs,
            cpu_envs=[env] if cpu_behaviors else None,
            **kwargs,
        )

    # ---------------------------------------------------------------- geometry
    def _transform(self, obj, local):
        """World coordinates of the points ``local (n, 2)`` or ``(B, n, 2)`` attached to the objects ``obj (n,)``
        -> ``(B, n, 2)``."""
        pose = self.state[:, obj, :3]
        th = pose[..., 2]
        return transform_xy(local, torch.cos(th), torch.sin(th), pose[..., :2])

    def _refresh_geometry(self, static: bool = False):
        """World-frame circles, segments and bounding circles; the static part only when asked."""
        if self.C:
            self.cir_center = self._transform(
                self.cir_obj, self.cir_center_local
            )  # (B, C, 2)
            self.cir_theta = self.state[:, self.cir_obj, 2]
        if self.P:
            self.pol_center = self._transform(
                self.pol_obj, self.pol_center_local
            )  # (B, P, 2)
        if self.seg_obj.numel():
            if static or not hasattr(self, "sseg_a"):
                idx = torch.nonzero(self.seg_static).flatten()
                self.sseg_a = self._transform(
                    self.seg_obj[idx], self.seg_a_local[:, idx]
                )
                self.sseg_b = self._transform(
                    self.seg_obj[idx], self.seg_b_local[:, idx]
                )
                self.sseg_box = self._boxes(self.sseg_a, self.sseg_b)
                self.sseg_owner = self.seg_obj[idx]
            idx = torch.nonzero(self.seg_moving).flatten()
            self.mseg_owner = self.seg_obj[idx]
            self.mseg_a = self._transform(self.mseg_owner, self.seg_a_local[:, idx])
            self.mseg_b = self._transform(self.mseg_owner, self.seg_b_local[:, idx])
            self.mseg_box = self._boxes(self.mseg_a, self.mseg_b)

    @staticmethod
    def _boxes(a, b):
        return torch.stack(
            (
                torch.minimum(a[..., 0], b[..., 0]),
                torch.maximum(a[..., 0], b[..., 0]),
                torch.minimum(a[..., 1], b[..., 1]),
                torch.maximum(a[..., 1], b[..., 1]),
            ),
            -1,
        )

    def _shape_vertices(self, bi, obj):
        """Padded world vertices of the objects ``obj (K,)`` in the worlds ``bi (K,)``:
        ``(V (K, m, 2), n (K,), closed (K,))`` with ``m`` = 64 when a circle is involved."""
        K = obj.shape[0]
        circ = self.is_circle[obj]
        m = self.M if bool(circ.any()) else self.pol_verts.shape[2]
        m = max(m, self.pol_verts.shape[2]) if self.P else m
        V = torch.zeros(K, m, 2, dtype=self.dtype, device=self.device)
        n = torch.zeros(K, dtype=torch.long, device=self.device)
        closed = torch.ones(K, dtype=torch.bool, device=self.device)
        st = self.state[bi, obj]
        c, s = torch.cos(st[:, 2])[:, None], torch.sin(st[:, 2])[:, None]
        if bool(circ.any()):
            k = torch.nonzero(circ).flatten()
            sl = self.slot[obj[k]]
            loc = (
                self.unit_verts[None] * self.cir_radius[bi[k], sl][:, None, None]
                + self.cir_center_local[bi[k], sl][:, None]
            )
            V[k, : self.M] = transform_xy(loc, c[k], s[k], st[k, None, :2])
            n[k] = self.M
        if bool((~circ).any()):
            k = torch.nonzero(~circ).flatten()
            sl = self.slot[obj[k]]
            loc = self.pol_verts[bi[k], sl]
            w = transform_xy(loc, c[k], s[k], st[k, None, :2])
            V[k, : w.shape[1]] = w
            if m > w.shape[1]:
                V[k, w.shape[1] :] = w[:, -1:]
            n[k] = self.pol_n[sl]
            closed[k] = self.pol_closed[sl]
        return V, n, closed

    # ------------------------------------------------------------------- step
    @torch.no_grad()
    def step(self, action=None, action_index=None):
        """Advance every world by one step.

        ``action``: ``None`` (every object follows its behaviour; an object without one stays put) or the
        commanded velocities ``(n, d)`` / ``(B, n, d)`` of the objects ``action_index`` (default: the robots, in
        order), in the format of the object's kinematics (``d`` up to 3; missing components are 0). Objects that
        receive no action follow their behaviour.
        """
        B = self.B
        self._renew_goals(~self.static[None] & ~self.stop)
        cmd, commanded = self._behaviour_velocity()
        for g in (
            self.sfm_groups
        ):  # group behaviours: every member from the state at the start of the step
            cmd[:, g["members"]] = sfm_group_velocity(self, g)
            commanded[:, g["members"]] = True
        if self.cpu_groups:
            self._cpu_group_velocity(cmd, commanded)
        reactive = (
            self.reactive_obj
        )  # objects whose behaviour reads the others at their turn
        if action is not None:
            a = torch.as_tensor(
                np.asarray(action) if not torch.is_tensor(action) else action,
                dtype=self.dtype,
                device=self.device,
            )
            if a.dim() == 2:
                a = a[None].expand(B, -1, -1)
            idx = (
                self.robot_index
                if action_index is None
                else torch.as_tensor(action_index, device=self.device)
            )
            full = torch.zeros(B, idx.shape[0], 3, dtype=self.dtype, device=self.device)
            full[..., : a.shape[-1]] = a
            cmd[:, idx] = full
            commanded[:, idx] = True
            reactive = reactive[
                ~torch.isin(reactive, idx)
            ]  # an action replaces the behaviour
        window = self.acce * self.dt
        lo = torch.maximum(self.vel_min, self.velocity - window)
        hi = torch.minimum(self.vel_max, self.velocity + window)
        active = ~self.static[None] & ~self.stop

        def limit(c, obj=slice(None)):
            return torch.minimum(torch.maximum(c, lo[:, obj]), hi[:, obj])

        def drive(c, given, on, obj=slice(None)):
            """Contact mode: the velocity the drive reaches (lag, traction) or a pushed body coasts with."""
            if self.contact is None:
                return c
            c = self.contact.drive_response(c, given, obj)
            self.drive_velocity[:, obj] = torch.where(
                on[..., None], c, self.drive_velocity[:, obj]
            )
            return c

        if not reactive.numel():
            cmd = torch.where(commanded[..., None], limit(cmd), cmd)
            cmd = drive(cmd, commanded, active)
            v = torch.where(active[..., None], cmd, torch.zeros_like(cmd))
            self._integrate(v, active)
            self.velocity = v
        elif self.reactive_update == "synchronous":
            # every reactive object decides from the state at the start of the step
            cmd[:, reactive] = self._reactive_velocity(reactive)
            commanded[:, reactive] = True
            cmd = torch.where(commanded[..., None], limit(cmd), cmd)
            cmd = drive(cmd, commanded, active)
            v = torch.where(active[..., None], cmd, torch.zeros_like(cmd))
            self._integrate(v, active)
            self.velocity = v
        else:
            self._step_sequential(cmd, commanded, reactive, active, limit, drive)
        if self.contact is not None:
            self.contact.step()  # overlapping bodies are pushed apart before the sensors look
        self._refresh_geometry()
        self._sensor_step()
        if self.status:
            self._status_step()

    def _reactive_velocity(self, obj):
        """Commands ``(B, len(obj), 3)`` of the reactive objects ``obj`` from the current state."""
        out = torch.zeros(self.B, obj.shape[0], 3, dtype=self.dtype, device=self.device)
        kind = self.reactive_kind[obj]
        for code, own, fn in (
            (0, self.rvo_obj, rvo_velocity),
            (1, self.sfm_obj, sfm_velocity),
        ):
            m = kind == code
            if bool(m.any()):
                out[:, m] = fn(self, torch.searchsorted(own, obj[m]))
        m = kind == 2
        if bool(m.any()):
            out[:, m] = self._cpu_velocity(obj[m].tolist())
        return out

    # ------------------------------------------------- behaviours computed on the CPU
    def _cpu_sync(self, b):
        """Write world ``b`` into its CPU environment so that a CPU behaviour reads the current state: poses,
        velocities, flags, scans (:meth:`sync_to`) and the goals still ahead."""
        env = self._cpu_envs[b]
        self.sync_to(env, b)
        goals = self.goals[b].double().cpu().numpy()
        first, count, dim = (
            self.goal_index[b].tolist(),
            self.n_goals[b].tolist(),
            self.goal_dim[b].tolist(),
        )
        for i, o in enumerate(env.objects):
            o._goal = (
                deque(goals[i, k, : dim[i]].tolist() for k in range(first[i], count[i]))
                if count[i]
                else None
            )
            o._invalidate_reactive_cache()
        return env

    def _cpu_velocity(self, objects):
        """Commands ``(B, len(objects), 3)`` of objects whose behaviour has no tensor version, computed by
        ``Behavior.gen_vel`` of the CPU object from the current state of its world."""
        out = torch.zeros(self.B, len(objects), 3, dtype=self.dtype, device=self.device)
        for b in range(self.B):
            env = self._cpu_sync(b)
            for k, i in enumerate(objects):
                o = env.objects[i]
                others = o.external_objects if o.obj_behavior.requires_neighbors else []
                v = np.asarray(
                    o.obj_behavior.gen_vel(o.ego_object, others), float
                ).ravel()[:3]
                out[b, k, : len(v)] = torch.as_tensor(v, dtype=self.dtype)
        return out

    def _cpu_group_velocity(self, cmd, commanded):
        """Group behaviours without a tensor version (``orca``): ``ObjectGroup.gen_group_vel`` of every world's
        CPU environment, from the state at the start of the step, as ``EnvBase._assign_group_action``."""
        for b in range(self.B):
            env = self._cpu_sync(b)
            for g in self.cpu_groups:
                actions = env._object_groups[g["group"]].gen_group_vel()
                for i, a in zip(g["members"], actions, strict=False):
                    if a is None:
                        continue
                    v = np.asarray(a, float).ravel()[:3]
                    cmd[b, i] = 0
                    cmd[b, i, : len(v)] = torch.as_tensor(v, dtype=self.dtype)
                    commanded[b, i] = True

    def _step_sequential(self, cmd, commanded, reactive, active, limit, drive):
        """Move the objects one after another, as ``EnvBase._objects_step`` does: a reactive object sees the
        objects before it in the list where this step has put them (with their new velocity) and the objects
        after it where they were. Objects that do not read the others are moved together."""
        is_reactive = torch.zeros(self.n_obj, dtype=torch.bool, device=self.device)
        is_reactive[reactive] = True
        others = active & ~is_reactive[None]
        cmd = torch.where(commanded[..., None], limit(cmd), cmd)
        cmd = drive(cmd, commanded, others)
        new_vel = torch.where(others[..., None], cmd, torch.zeros_like(cmd))
        state, vel = self.state, self.velocity
        self._integrate(new_vel, others)
        new_state = self.state
        state, vel = state.clone(), vel.clone()
        prev = 0
        for k, i in enumerate(reactive.tolist()):
            state[:, prev:i], vel[:, prev:i] = new_state[:, prev:i], new_vel[:, prev:i]
            self.state, self.velocity = state, vel
            c = limit(self._reactive_velocity(reactive[k : k + 1]), slice(i, i + 1))
            on = active[:, i : i + 1]
            c = drive(c, torch.ones_like(on), on, slice(i, i + 1))
            c = torch.where(on[..., None], c, torch.zeros_like(c))
            one = torch.zeros_like(cmd)
            one[:, i : i + 1] = c
            mask = torch.zeros_like(active)
            mask[:, i : i + 1] = on
            self._integrate(one, mask)
            state = self.state
            vel[:, i : i + 1] = c
            prev = i + 1
        state[:, prev:], vel[:, prev:] = new_state[:, prev:], new_vel[:, prev:]
        self.state, self.velocity = state, vel

    def _renew_goals(self, active):
        """``ObjectBase.pre_process``: an object that arrived gets a new random goal (``wander``) or its
        way-points again (``loop``; with one goal it alternates between the goal and its start pose)."""
        w = active & self.arrive & self.wander[None]
        if bool(w.any()):
            u = torch.rand(
                self.B,
                self.n_obj,
                3,
                generator=self.generator,
                dtype=self.dtype,
                device=self.device,
            )
            sample = self.range_low[None] + (self.range_high - self.range_low)[None] * u
            self.goals[:, :, 0] = torch.where(w[..., None], sample, self.goals[:, :, 0])
            self.goal_index = torch.where(
                w, torch.zeros_like(self.goal_index), self.goal_index
            )
            self.n_goals = torch.where(w, torch.ones_like(self.n_goals), self.n_goals)
            self.goal_dim = torch.where(
                w, torch.full_like(self.goal_dim, 3), self.goal_dim
            )
            self.arrive = self.arrive & ~w
        lp = active & self.arrive & self.loop[None]
        if bool(lp.any()):
            multi = lp & (self.n_init_goals > 1)
            single = lp & (self.n_init_goals == 1)
            there_and_back = self.init_goals.clone()
            there_and_back[:, :, 1] = self.init_state
            self.goals = torch.where(
                multi[..., None, None],
                self.init_goals,
                torch.where(single[..., None, None], there_and_back, self.goals),
            )
            two = torch.full_like(self.n_goals, 2)
            self.n_goals = torch.where(
                multi,
                self.n_init_goals,
                torch.where(single, two, self.n_goals),
            )
            keep = torch.where(self.arrive_state, 3, 2)[None].expand_as(two)
            self.goal_dim = torch.where(
                multi,
                self.init_goal_dim,
                torch.where(single, keep, self.goal_dim),
            )
            self.goal_index = torch.where(
                lp, torch.zeros_like(self.goal_index), self.goal_index
            )
            self.arrive = self.arrive & ~lp

    def _behaviour_velocity(self):
        """``(B, n_obj, 3)`` behaviour velocities and the objects that have a behaviour (dash to the current goal)."""
        B, n_obj = self.B, self.n_obj
        cmd = torch.zeros(B, n_obj, 3, dtype=self.dtype, device=self.device)
        commanded = self.dash[None].expand(B, n_obj).clone()
        if not bool(self.dash.any()):
            return cmd, commanded
        goal = torch.gather(
            self.goals, 2, self.goal_index[..., None, None].expand(-1, -1, 1, 3)
        )[:, :, 0]
        has_goal = self.n_goals > 0
        d = goal[..., :2] - self.state[..., :2]
        dist = torch.sqrt(d[..., 0] ** 2 + d[..., 1] ** 2)
        radian = torch.atan2(d[..., 1], d[..., 0])
        theta = self.state[..., 2]
        diff = _wrap(radian - theta)
        thr, tol = self.goal_threshold[None], self.angle_tolerance[None]
        vmax = self.vel_max[None]
        kin = self.kin[None]

        def ramp(
            err, a, limit
        ):  # largest turn rate from which the object still stops inside the tolerance
            finite = torch.isfinite(a) & (a > 0)
            a_safe = torch.where(finite, a, torch.ones_like(a))
            a_dt = a_safe * self.dt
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
            * ramp(diff, self.acce[None, :, 1].expand(B, n_obj), vmax[..., 1]),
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
        goal_theta = torch.where(self.goal_dim > 2, goal[..., 2], theta)
        yaw_err = _wrap(torch.where(out, radian, goal_theta) - theta)
        yaw = torch.where(
            yaw_err.abs() <= tol,
            torch.zeros_like(yaw_err),
            torch.sign(yaw_err)
            * ramp(yaw_err, self.acce[None, :, 2].expand(B, n_obj), vmax[..., 2]),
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
        cmd = torch.where((self.dash[None] & has_goal)[..., None], beh, cmd)
        return cmd, commanded

    def centroids(self):
        """World-frame centroids ``(B, n_obj, 2)`` of the bodies (``ObjectBase.centroid``)."""
        return self._transform(self._arange_o, self.centroid_local)

    def transform_points(self, obj, local):
        """World coordinates of points attached to the objects ``obj``; see :meth:`_transform`."""
        return self._transform(obj, local)

    def _integrate(self, v, active):
        x, y, th, psi = self.state.unbind(-1)
        c, s = torch.cos(th), torch.sin(th)
        kin = self.kin[None].expand_as(th)
        dt = self.dt
        if bool(
            self.kin_noise.any()
        ):  # the executed velocity differs from the command, as in the CPU kinematics
            a = self.alpha[None]
            wheel = (kin == 1) | (kin == 4)
            lin = torch.sqrt(a[..., 0] * v[..., 0] ** 2 + a[..., 1] * v[..., 1] ** 2)
            ang = torch.sqrt(a[..., 2] * v[..., 0] ** 2 + a[..., 3] * v[..., 1] ** 2)
            std = torch.where(
                wheel[..., None],
                torch.stack((lin, ang, torch.zeros_like(lin)), -1),
                torch.sqrt(a[..., :3]).expand(self.B, -1, -1),
            )
            std = torch.where(
                kin[..., None] == 2, std * std.new_tensor([1.0, 1.0, 0.0]), std
            )
            eps = torch.randn(
                v.shape, generator=self.generator, dtype=self.dtype, device=self.device
            )
            v = torch.where(self.kin_noise[None, :, None], v + eps * std, v)
        v0, v1, v2 = v.unbind(-1)
        body = (kin == 2) | (kin == 3)
        dx = torch.where(body, v0 * c - v1 * s, v0 * c)
        dy = torch.where(body, v0 * s + v1 * c, v0 * s)
        dth = torch.where(
            kin == 1,
            v1,
            torch.where(
                kin == 3,
                v2,
                torch.where(
                    kin == 4,
                    v0 * torch.tan(psi) / self.wheelbase[None],
                    torch.zeros_like(v0),
                ),
            ),
        )
        nth = torch.where(kin == 2, th, _wrap(th + dth * dt))
        if self._any_pushed:
            # a body without a drive moves with its world-frame velocity and yaw rate (``PassiveKinematics``)
            pushed = kin == PASSIVE
            dx, dy = torch.where(pushed, v0, dx), torch.where(pushed, v1, dy)
            nth = torch.where(pushed, th + v2 * dt, nth)
        npsi = torch.where(
            kin == 4, torch.where(self.acker_angular[None], psi + v1 * dt, v1), psi
        )
        new = torch.stack((x + dx * dt, y + dy * dt, nth, npsi), -1)
        self.state = torch.where(active[..., None], new, self.state)

    # ------------------------------------------------------------------ status
    def _status_step(self):
        self._check_arrive()
        self.collision = self._collisions()
        if self.mode == "stop":
            self.stop = self.collision.clone()
        elif self.mode == "unobstructed_obstacles":
            self.stop = self.collision & self.is_robot[None]

    def _check_arrive(self):
        goal = current_goal(self)
        d = self.state[..., :2] - goal[..., :2]
        pos2 = d[..., 0] ** 2 + d[..., 1] ** 2
        head = _wrap(self.state[..., 2] - goal[..., 2])
        use_heading = self.arrive_state[None] & (self.goal_dim > 2)
        diff = torch.sqrt(torch.where(use_heading, pos2 + head**2, pos2))
        at = (diff < self.goal_threshold[None]) & (self.n_goals > 0)
        last = self.goal_index >= (self.n_goals - 1)
        self.arrive = at & last
        self.goal_index = torch.where(at & ~last, self.goal_index + 1, self.goal_index)

    def _collisions(self):
        """``(B, n_obj)``: the body intersects another object that takes part in collisions."""
        B, n_obj, dev = self.B, self.n_obj, self.device
        hit = torch.zeros(
            B, n_obj, n_obj, dtype=torch.bool, device=dev
        )  # hit[b, i, j]: bodies i and j intersect
        if n_obj < 2:
            return hit.any(-1)
        # bounding circles of every object
        cen = torch.zeros(B, n_obj, 2, dtype=self.dtype, device=dev)
        rad = torch.zeros(B, n_obj, dtype=self.dtype, device=dev)
        rin = torch.zeros(B, n_obj, dtype=self.dtype, device=dev)
        if self.C:
            cen[:, self.cir_obj] = self.cir_center
            rad[:, self.cir_obj] = self.cir_radius
            rin[:, self.cir_obj] = self.cir_rin
        if self.P:
            cen[:, self.pol_obj] = self.pol_center
            rad[:, self.pol_obj] = self.pol_bound
        mov = self.moving_index
        if self._static_dirty:
            self._map_static = None
            self._static_hit = self._pair_hits(
                cen, rad, rin, torch.nonzero(self.static).flatten()
            )
            self._static_dirty = False
        hit |= self._static_hit
        if mov.numel():
            hit |= self._pair_hits(cen, rad, rin, mov)
        hit = hit | hit.transpose(1, 2)
        partner = (
            ~self.unobstructed & ~self.is_map
        )  # the map is tested through its grid, below
        col = (hit & partner[None, None, :]).any(-1) & ~self.is_map[None]
        if self.map is not None and self.map["seen"]:
            col = col | self._map_collisions()
        return col

    def _map_collisions(self):
        """``(B, n_obj)``: the object collides with the grid map (``ObstacleMap.is_collision``), and the map's own
        flag (an object that takes part in collisions crosses its boundary lines)."""
        if self._map_static is None:
            self._map_static = self._map_hits(
                torch.nonzero(self.static & ~self.is_map).flatten()
            )
        out = torch.zeros(self.B, self.n_obj, dtype=torch.bool, device=self.device)
        on_lines = torch.zeros_like(out)
        for subjects, (hit, lines) in (
            (torch.nonzero(self.static & ~self.is_map).flatten(), self._map_static),
            (self.moving_index, self._map_hits(self.moving_index)),
        ):
            if subjects.numel():
                out[:, subjects] = hit
                on_lines[:, subjects] = lines
        out[:, self.map["obj"]] = (on_lines & ~self.unobstructed[None]).any(-1)
        return out

    def _map_hits(self, subjects):
        """For the objects ``subjects (S,)`` in every world -> ``(hit (B, S), on_lines (B, S))``.

        ``hit`` is ``ObstacleMap.is_collision``: an occupied cell among those the bounding box covers has its
        centre within half a cell of the body (``grid_collision_geometry``), or the body crosses a boundary
        line of the occupied region. ``on_lines`` is the second part alone, with a line lying inside the body
        counted (``shapely.intersects`` of the body with the map's lines)."""
        m = self.map
        B, S, dev, dtype = self.B, subjects.shape[0], self.device, self.dtype
        if S == 0:
            empty = torch.zeros(B, 0, dtype=torch.bool, device=dev)
            return empty, empty
        grid = m["grid"]
        H, W = grid.shape[1:]
        (rx, ry), (ox, oy) = m["reso"], m["offset"]
        bi = torch.arange(B, device=dev).repeat_interleave(S)
        obj = subjects.repeat(B)
        P = bi.shape[0]
        hit = torch.zeros(P, dtype=torch.bool, device=dev)
        lines = torch.zeros(P, dtype=torch.bool, device=dev)
        V, n, closed = self._shape_vertices(bi, obj)
        mm = V.shape[1]
        k = torch.arange(mm, device=dev)[None]
        real = k < n[:, None]
        inf = torch.full((), float("inf"), dtype=dtype, device=dev)
        lo = torch.where(real[..., None], V, inf).min(1).values
        hi = torch.where(real[..., None], V, -inf).max(1).values
        # cells the bounding box covers, as grid_collision_geometry indexes them (int() truncates towards zero)
        i0 = torch.clamp(torch.trunc((lo[:, 0] - ox) / rx), min=0).long()
        i1 = torch.clamp(torch.trunc((hi[:, 0] - ox) / rx), max=H - 1).long()
        j0 = torch.clamp(torch.trunc((lo[:, 1] - oy) / ry), min=0).long()
        j1 = torch.clamp(torch.trunc((hi[:, 1] - oy) / ry), max=W - 1).long()
        w = int(torch.clamp(torch.maximum(i1 - i0, j1 - j0).max() + 1, min=1))
        scene = self.scene_of_world[bi]

        def occupied(sc, i, j):
            inside = (i >= 0) & (i < H) & (j >= 0) & (j < W)
            return inside & grid[sc, i.clamp(0, H - 1), j.clamp(0, W - 1)]

        nxt = torch.gather(V, 1, ((k + 1) % n[:, None])[..., None].expand(-1, -1, 2))
        edge = k < (n - (~closed).long())[:, None]
        radius = max(rx, ry) * 0.5  # COLLISION_RADIUS_FACTOR
        d = torch.arange(w, device=dev)
        e = torch.arange(
            -1, w + 1, device=dev
        )  # one more cell around for the boundary lines
        block = max(1, self.chunk_elements // ((w + 2) * (w + 2) * 2 * mm * 4))
        for p0 in range(0, P, block):
            sl = slice(p0, p0 + block)
            Vp, np_, cp, sc = V[sl], n[sl], closed[sl], scene[sl]
            A, Bn, ok_edge = Vp[:, None], nxt[sl][:, None], edge[sl][:, None]
            # (a) centres of the occupied cells
            ci = (i0[sl, None] + d[None])[:, :, None].expand(-1, w, w)
            cj = (j0[sl, None] + d[None])[:, None, :].expand(-1, w, w)
            inside = (ci <= i1[sl, None, None]) & (cj <= j1[sl, None, None])
            occ = (occupied(sc[:, None, None], ci, cj) & inside).flatten(1)
            pts = torch.stack(
                (ox + (ci.to(dtype) + 0.5) * rx, oy + (cj.to(dtype) + 0.5) * ry), -1
            ).flatten(1, 2)
            near = _point_shape_distance(pts, Vp, np_, cp, A, Bn, ok_edge) <= radius
            hit[sl] = (occ & near).any(-1)
            # (b) boundary lines: the right and the upper side of every cell where the occupancy changes
            ei = (i0[sl, None] + e[None])[:, :, None].expand(-1, w + 2, w + 2)
            ej = (j0[sl, None] + e[None])[:, None, :].expand(-1, w + 2, w + 2)
            here = occupied(sc[:, None, None], ei, ej)
            x0, x1 = ox + ei.to(dtype) * rx, ox + (ei.to(dtype) + 1) * rx
            y0, y1 = oy + ej.to(dtype) * ry, oy + (ej.to(dtype) + 1) * ry
            starts = torch.cat(
                (
                    torch.stack((x1, y0), -1).flatten(1, 2),
                    torch.stack((x0, y1), -1).flatten(1, 2),
                ),
                1,
            )
            ends = torch.stack((x1, y1), -1).flatten(1, 2).repeat(1, 2, 1)
            is_line = torch.cat(
                (
                    (here != occupied(sc[:, None, None], ei + 1, ej)).flatten(1),
                    (here != occupied(sc[:, None, None], ei, ej + 1)).flatten(1),
                ),
                1,
            )
            touch = _segments_touch(A, Bn, starts[:, :, None], ends[:, :, None])
            crossed = ((touch & ok_edge).any(-1) & is_line).any(-1)
            within = (
                is_line
                & (_point_shape_distance(starts, Vp, np_, cp, A, Bn, ok_edge) <= 0)
            ).any(-1)
            hit[sl] |= crossed
            lines[sl] = crossed | within
        return hit.view(B, S), lines.view(B, S)

    def _pair_hits(self, cen, rad, rin, subjects):
        """``hit (B, n_obj, n_obj)`` restricted to the rows ``subjects``: exact ``intersects`` of the subject with every
        other object (static-static pairs are computed once and cached by the caller)."""
        B, n_obj, dev = self.B, self.n_obj, self.device
        out = torch.zeros(B, n_obj, n_obj, dtype=torch.bool, device=dev)
        if subjects.numel() == 0:
            return out
        static_rows = bool(self.static[subjects].all())
        d = cen[:, subjects, None] - cen[:, None]  # (B, S, n_obj, 2)
        dist = torch.sqrt(d[..., 0] ** 2 + d[..., 1] ** 2)
        other = self._arange_o[None, None]
        differ = other != subjects[None, :, None]
        if static_rows:
            differ = (
                differ & self.static[None, None]
            )  # static-static only; moving partners come from their own row
        else:
            # each unordered pair once: a moving subject against statics, and against moving objects of higher index
            differ = differ & (
                self.static[None, None] | (other > subjects[None, :, None])
            )
        near = differ & (dist <= rad[:, subjects, None] + rad[:, None])
        circ_s, circ_o = (
            self.is_circle[subjects][None, :, None],
            self.is_circle[None, None],
        )
        sure = near & circ_s & circ_o & (dist <= rin[:, subjects, None] + rin[:, None])
        maybe = near & ~sure
        bi, si, oi = torch.nonzero(sure, as_tuple=True)
        out[bi, subjects[si], oi] = True
        bi, si, oi = torch.nonzero(maybe, as_tuple=True)
        block = max(1, self.chunk_elements // (self.M * self.M * 4))
        for p0 in range(0, bi.shape[0], block):
            b, a, o = (
                bi[p0 : p0 + block],
                subjects[si[p0 : p0 + block]],
                oi[p0 : p0 + block],
            )
            Va, na, ca = self._shape_vertices(b, a)
            Vb, nb, cb = self._shape_vertices(b, o)
            h = _shapes_intersect(Va, na, ca, Vb, nb, cb)
            out[b[h], a[h], o[h]] = True
        return out

    # ------------------------------------------------------------------- lidar
    def _sensor_step(self, carriers=None):
        """Cast all sensors or just the (world, sensor) pairs on selected carriers."""
        for group in self.sensor_groups:
            pairs = None
            if carriers is not None:
                pairs = torch.nonzero(carriers[:, group["obj"]], as_tuple=True)
                if not pairs[0].numel():
                    continue
            ranges, valid, extra = self._cast(group, pairs)
            readings = {"ranges": ranges, "valid": valid, **extra}
            if pairs is None:
                group.update(readings)
            else:
                for name, value in readings.items():
                    group[name][pairs] = value

    def _cast(self, g, pairs=None):
        """Scan of the sensors of group ``g`` -> ``(ranges (B, S, K), valid (B, S, K))``; with
        ``pairs = (world (Q,), sensor (Q,))`` only those sensors -> ``(Q, K)`` each."""
        K, rmax, dev = g["K"], g["range_max"], self.device
        S = g["obj"].shape[0]
        if pairs is None:
            bi = torch.arange(self.B, device=dev).repeat_interleave(S)
            obj = g["obj"].repeat(self.B)
            shape = (self.B, S, K)
        else:
            bi, obj = pairs[0], g["obj"][pairs[1]]
            shape = (bi.shape[0], K)
        st = self.state[bi, obj]
        c, s = torch.cos(st[:, 2]), torch.sin(st[:, 2])
        off = g["offset"]
        Og = torch.stack(
            (st[:, 0] + off[0] * c - off[1] * s, st[:, 1] + off[0] * s + off[1] * c), -1
        )
        ang = (st[:, 2] + off[2])[:, None] + g["angles"][None]
        if (
            g["angle_std"] > 0
        ):  # every beam is cast along a slightly different direction
            ang = ang + g["angle_std"] * torch.randn(
                ang.shape, generator=self.generator, dtype=self.dtype, device=dev
            )
        D = torch.stack((torch.cos(ang), torch.sin(ang)), -1)  # (Q, K, 2)
        best = torch.full(
            (bi.shape[0] * K,), float("inf"), dtype=self.dtype, device=dev
        )
        # the object every beam ends on, only for sensors that report its velocity
        fmcw = g["kind"] == "fmcw_lidar2d"
        hit_obj = (
            torch.full((bi.shape[0] * K,), -1, dtype=torch.long, device=dev)
            if (g["has_velocity"] or fmcw)
            else None
        )
        if self.seg_obj.numel():
            if self.sseg_a.shape[1]:
                self._cast_segments(
                    bi,
                    Og,
                    D,
                    best,
                    K,
                    rmax,
                    self.sseg_a,
                    self.sseg_b,
                    self.sseg_box,
                    None,
                    obj,
                    hit_obj,
                    self.sseg_owner,
                )
            if self.mseg_a.shape[1]:
                self._cast_segments(
                    bi,
                    Og,
                    D,
                    best,
                    K,
                    rmax,
                    self.mseg_a,
                    self.mseg_b,
                    self.mseg_box,
                    self.mseg_owner,
                    obj,
                    hit_obj,
                    self.mseg_owner,
                )
        if self.C and bool(self.cir_visible.any()):
            self._cast_circles(bi, Og, D, best, K, rmax, obj, hit_obj)
        if self.map is not None and self.map["seen"]:
            self._cast_map(bi, Og, D, best, K, rmax, hit_obj)
        hit = torch.isfinite(best).view(shape)
        ranges = torch.where(
            hit,
            best.view(shape),
            torch.full((), rmax, dtype=self.dtype, device=dev),
        )
        if g["std"] > 0:
            noise = (
                torch.randn(
                    ranges.shape, generator=self.generator, dtype=self.dtype, device=dev
                )
                * g["std"]
            )
            ranges = torch.where(hit, ranges + noise, ranges)
        valid = hit & (ranges >= g["range_min"]) & (ranges <= rmax)
        extra = {}
        if hit_obj is not None:
            target = hit_obj.view(-1, K)
            vxy = velocity_xy(self)  # (B, n_obj, 2)
            tv = vxy[bi[:, None].expand(-1, K), target.clamp(min=0)]
            tv = torch.where((target >= 0)[..., None], tv, torch.zeros_like(tv))
            if g[
                "has_velocity"
            ]:  # Lidar2D._assign_velocities: the velocity of the object a beam ends on
                extra["velocity"] = tv.view(*shape, 2)
            if fmcw:  # FMCWLidar2D: that velocity along the beam, relative to the sensor unless compensated
                rel = tv if g["motion_compensate"] else tv - vxy[bi, obj][:, None]
                radial = (rel * D).sum(-1).view(shape)
                if g["velocity_std"] > 0:
                    radial = radial + g["velocity_std"] * torch.randn(
                        radial.shape,
                        generator=self.generator,
                        dtype=self.dtype,
                        device=dev,
                    )
                extra["radial_velocity"] = torch.where(
                    valid, radial, torch.zeros_like(radial)
                )
        return torch.clamp(ranges, min=g["range_min"], max=rmax), valid, extra

    def _cast_map(self, bi, Og, D, best, K, rmax, hit_obj=None):
        """Rays against the grid map: every ray walks the occupancy grid cell by cell and returns where it crosses
        from a free cell into an occupied one or back, which is where the CPU's ray meets the boundary lines of
        the occupied region (``PointsGeometry``); cells outside the grid are free."""
        m = self.map
        grid = m["grid"]
        H, W = grid.shape[1:]
        (rx, ry), (ox, oy) = m["reso"], m["offset"]
        Q, dtype = bi.shape[0], self.dtype
        scene = self.scene_of_world[bi][:, None].expand(Q, K).reshape(-1)
        o = Og[:, None, :].expand(Q, K, 2).reshape(-1, 2)
        d = D.reshape(-1, 2)
        ix = torch.floor((o[:, 0] - ox) / rx).long()
        iy = torch.floor((o[:, 1] - oy) / ry).long()
        zero = torch.zeros_like(ix)
        sx = torch.where(d[:, 0] >= 0, zero + 1, zero - 1)
        sy = torch.where(d[:, 1] >= 0, zero + 1, zero - 1)
        bx, by = ix + (sx > 0).long(), iy + (sy > 0).long()  # the grid lines ahead
        inf = torch.full_like(o[:, 0], float("inf"))

        def occupied(i, j):
            inside = (i >= 0) & (i < H) & (j >= 0) & (j < W)
            return inside & grid[scene, i.clamp(0, H - 1), j.clamp(0, W - 1)]

        cur = occupied(ix, iy)
        t_hit = inf.clone()
        active = torch.ones_like(cur)
        for _ in range(int(math.ceil(rmax / rx) + math.ceil(rmax / ry)) + 4):
            tx = torch.where(
                d[:, 0] != 0, (bx.to(dtype) * rx + ox - o[:, 0]) / d[:, 0], inf
            )
            ty = torch.where(
                d[:, 1] != 0, (by.to(dtype) * ry + oy - o[:, 1]) / d[:, 1], inf
            )
            along_x = tx <= ty
            t = torch.where(along_x, tx, ty)
            ix, bx = (
                ix + torch.where(along_x, sx, zero),
                bx + torch.where(along_x, sx, zero),
            )
            iy, by = (
                iy + torch.where(along_x, zero, sy),
                by + torch.where(along_x, zero, sy),
            )
            new = occupied(ix, iy)
            crossed = active & (new != cur) & (t <= rmax)
            t_hit = torch.where(crossed, t, t_hit)
            active = active & ~crossed & (t <= rmax)
            cur = new
            if not bool(active.any()):
                break
        closer = t_hit < best
        best[closer] = t_hit[closer]
        if hit_obj is not None:
            hit_obj[closer] = m["obj"]

    def _fold(self, best, qi, t, K, hit_obj=None, owner=None):
        idx = (qi * K)[:, None] + torch.arange(K, device=self.device)[None]
        best.scatter_reduce_(
            0, idx.reshape(-1), t.reshape(-1), reduce="amin", include_self=True
        )
        if (
            hit_obj is not None
        ):  # the candidates that are now the nearest return of their beam
            win = torch.isfinite(t) & (t == best[idx])
            hit_obj[idx[win]] = owner[:, None].expand(-1, K)[win]

    def _cast_segments(
        self,
        bi,
        Og,
        D,
        best,
        K,
        rmax,
        seg_a,
        seg_b,
        box,
        owner,
        obj,
        hit_obj=None,
        seg_owner=None,
    ):
        ox, oy = Og[:, 0:1], Og[:, 1:2]
        bx = box[bi]  # (Q, G, 4)
        near = (
            (bx[..., 0] <= ox + rmax)
            & (bx[..., 1] >= ox - rmax)
            & (bx[..., 2] <= oy + rmax)
            & (bx[..., 3] >= oy - rmax)
        )
        if owner is not None:  # a sensor does not see its own body
            near = near & (owner[None] != obj[:, None])
        qi, gi = torch.nonzero(near, as_tuple=True)
        block = max(1, self.chunk_elements // K)
        for p0 in range(0, qi.shape[0], block):
            q, gseg = qi[p0 : p0 + block], gi[p0 : p0 + block]
            w = bi[q]
            t = _ray_segments(
                Og[q][:, None],
                D[q],
                seg_a[w, gseg][:, None],
                seg_b[w, gseg][:, None],
                rmax,
            )
            self._fold(
                best, q, t, K, hit_obj, None if hit_obj is None else seg_owner[gseg]
            )

    def _cast_circles(self, bi, Og, D, best, K, rmax, obj, hit_obj=None):
        M, dev = self.M, self.device
        cen_s = self.cir_center[bi]  # (Q, C, 2)
        rad = self.cir_radius  # (B, C)
        dx = Og[:, None, 0] - cen_s[..., 0]
        dy = Og[:, None, 1] - cen_s[..., 1]
        near = (dx * dx + dy * dy <= (rmax + rad[bi]) ** 2) & self.cir_visible[None]
        near = near & (self.cir_obj[None] != obj[:, None])  # not the sensor's own body
        qi, ci = torch.nonzero(near, as_tuple=True)
        if qi.shape[0] == 0:
            return
        nb = torch.tensor(_NEIGHBOURS, device=dev)[None]
        block = max(1, self.chunk_elements // K)
        for p0 in range(0, qi.shape[0], block):
            q, c = qi[p0 : p0 + block], ci[p0 : p0 + block]
            w = bi[q]
            Op, Dp, cen, r = Og[q], D[q], self.cir_center[w, c], rad[w, c]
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
            th_c = self.cir_theta[w[pi_], c[pi_]]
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
                (pi_.shape[0],), float("inf"), dtype=self.dtype, device=dev
            )
            inside = tin <= ORIGIN_EPS
            outside = ~inside
            if bool(outside.any()):
                p = Ok[outside] + tin[outside, None] * Dk[outside]
                phi = (
                    torch.atan2(
                        p[:, 1] - cen_q[outside, 1], p[:, 0] - cen_q[outside, 0]
                    )
                    - th_c[outside]
                )
                phi = torch.remainder(phi + math.pi, 2 * math.pi) - math.pi
                j = (
                    torch.searchsorted(self.unit_angles, phi.contiguous(), right=True)
                    - 1
                )
                idx = torch.zeros((pi_.shape[0], 3), dtype=torch.long, device=dev)
                idx[outside] = (j[:, None] + nb) % M
                A, Bv = world(idx)[outside], world((idx + 1) % M)[outside]
                t_q[outside] = (
                    _ray_segments(
                        Ok[outside][:, None], Dk[outside][:, None], A, Bv, rmax
                    )
                    .min(-1)
                    .values
                )
            if bool(inside.any()):
                allv = torch.arange(M, device=dev)[None].expand(pi_.shape[0], -1)
                A = world(allv)[inside]
                t_q[inside] = (
                    _ray_segments(
                        Ok[inside][:, None],
                        Dk[inside][:, None],
                        A,
                        torch.roll(A, -1, dims=1),
                        rmax,
                    )
                    .min(-1)
                    .values
                )
            t = torch.full((q.shape[0], K), float("inf"), dtype=self.dtype, device=dev)
            t[pi_, ki] = t_q
            self._fold(best, q, t, K, hit_obj, self.cir_obj[c])

    # ------------------------------------------------------------- user access
    @property
    def robot_state(self):
        """``(B, n_robots, 4)`` states ``[x, y, theta, steer]`` of the robots."""
        return self.state[:, self.robot_index]

    @property
    def lidar(self):
        """Ranges of the LiDARs: ``(B, S, K)`` when all sensors share one configuration, else a list per
        configuration (``sensor_groups[k]["obj"]`` gives the objects that carry them)."""
        r = [g["ranges"] for g in self.sensor_groups]
        return r[0] if len(r) == 1 else r

    @property
    def lidar_velocity(self):
        """World-frame velocity of the object every beam ends on, ``(B, S, K, 2)`` (zero without a hit), for the
        ``lidar2d`` sensors with ``has_velocity``; a list when they have several configurations."""
        v = [g["velocity"] for g in self.sensor_groups if g["has_velocity"]]
        return v[0] if len(v) == 1 else v

    @property
    def radial_velocity(self):
        """Doppler velocity along every beam of the ``fmcw_lidar2d`` sensors, ``(B, S, K)`` (zero for invalid
        beams); a list when they have several configurations."""
        v = [
            g["radial_velocity"]
            for g in self.sensor_groups
            if g["kind"] == "fmcw_lidar2d"
        ]
        return v[0] if len(v) == 1 else v

    def done(self, mode: str = "all"):
        """``(B,)``: all / any robots of the world arrived or stopped, as :meth:`irsim.env.EnvBase.done`."""
        d = (self.stop | self.arrive)[:, self.robot_index]
        if d.shape[1] == 0:
            return torch.zeros(self.B, dtype=torch.bool, device=self.device)
        return d.all(-1) if mode == "all" else d.any(-1)

    @torch.no_grad()
    def reset(self, env_index=None):
        """Back to the transferred initial states and goals (all worlds, or the worlds ``env_index``)."""
        e = (
            slice(None)
            if env_index is None
            else torch.as_tensor(env_index, device=self.device)
        )
        self.state[e] = self._state0[e]
        self.goals[e] = self._goals0[e]
        self.n_goals[e] = self._n_goals0[e]
        self.goal_dim[e] = self._goal_dim0[e]
        self.velocity[e] = 0
        self.goal_index[e] = 0
        self.stop[e] = False
        self.arrive[e] = False
        self.collision[e] = False
        if self.contact is not None:
            self.drive_velocity[e] = 0
            self.contact.reset(e if env_index is not None else None)
        self._after_manual_change()

    @torch.no_grad()
    def set_state(self, obj_index, state, env_index=None, init: bool = False):
        """Place the objects ``obj_index (n,)`` at ``state (n, d)`` / ``(E, n, d)`` in the worlds ``env_index``."""
        o = torch.as_tensor(obj_index, device=self.device).reshape(-1)
        e = (
            torch.arange(self.B, device=self.device)
            if env_index is None
            else torch.as_tensor(env_index, device=self.device).reshape(-1)
        )
        s = torch.as_tensor(state, dtype=self.dtype, device=self.device)
        s = s[None].expand(e.shape[0], -1, -1) if s.dim() == 2 else s
        self.state[e[:, None], o[None], : s.shape[-1]] = s
        if init:
            self._state0[e[:, None], o[None], : s.shape[-1]] = s
        self._after_manual_change()

    @torch.no_grad()
    def set_goal(self, obj_index, goal, env_index=None, init: bool = False):
        """Give the objects ``obj_index (n,)`` the single goal ``goal (n, d)`` / ``(E, n, d)``."""
        o = torch.as_tensor(obj_index, device=self.device).reshape(-1)
        e = (
            torch.arange(self.B, device=self.device)
            if env_index is None
            else torch.as_tensor(env_index, device=self.device).reshape(-1)
        )
        g = torch.as_tensor(goal, dtype=self.dtype, device=self.device)
        g = g[None].expand(e.shape[0], -1, -1) if g.dim() == 2 else g
        self.goals[e[:, None], o[None], 0, : g.shape[-1]] = g
        self.goal_index[e[:, None], o[None]] = 0
        self.n_goals[e[:, None], o[None]] = 1
        self.goal_dim[e[:, None], o[None]] = min(3, g.shape[-1])
        if init:
            self._goals0[e[:, None], o[None], 0, : g.shape[-1]] = g
            self._n_goals0[e[:, None], o[None]] = 1
            self._goal_dim0[e[:, None], o[None]] = min(3, g.shape[-1])

    @torch.no_grad()
    def place(self, mask, state, goal=None):
        """Put the objects that ``mask (B, n_obj)`` selects at ``state (B, n_obj, d)``, at rest and with their
        flags cleared, and give them the single goal ``goal (B, n_obj, d)`` if one is passed.

        Unlike :meth:`set_state` the selection is free in every world, which is what the episode resets of a
        learning task need. The sensors mounted on the placed objects are cast again; if other sensors can see a
        placed object (it is not ``unobstructed``), all of them are.
        """
        mask = torch.as_tensor(mask, dtype=torch.bool, device=self.device)
        s = torch.as_tensor(state, dtype=self.dtype, device=self.device)
        d = s.shape[-1]
        self.state[..., :d] = torch.where(mask[..., None], s, self.state[..., :d])
        self.velocity = torch.where(
            mask[..., None], torch.zeros_like(self.velocity), self.velocity
        )
        if self.contact is not None:
            self.drive_velocity = torch.where(
                mask[..., None], torch.zeros_like(self.velocity), self.drive_velocity
            )
            self.contact.reset(mask=mask)
        self.stop, self.arrive, self.collision = (
            self.stop & ~mask,
            self.arrive & ~mask,
            self.collision & ~mask,
        )
        if goal is not None:
            g = torch.as_tensor(goal, dtype=self.dtype, device=self.device)
            gd = g.shape[-1]
            self.goals[:, :, 0, :gd] = torch.where(
                mask[..., None], g, self.goals[:, :, 0, :gd]
            )
            self.goal_index = torch.where(
                mask, torch.zeros_like(self.goal_index), self.goal_index
            )
            self.n_goals = torch.where(
                mask, torch.ones_like(self.n_goals), self.n_goals
            )
            self.goal_dim = torch.where(
                mask, torch.full_like(self.goal_dim, min(3, gd)), self.goal_dim
            )
        self._after_manual_change(mask)

    def _after_manual_change(self, mask=None):
        """Refresh geometry before scans. Only invisible placements allow a partial cast."""
        static_moved = mask is None or bool((mask & self.static[None]).any())
        self._static_dirty = self._static_dirty or static_moved
        self._refresh_geometry(static=static_moved)
        if mask is None or bool((mask & ~self.unobstructed[None]).any()):
            self._sensor_step()
        else:
            self._sensor_step(mask)

    def sync_to(self, env, b: int = 0):
        """Write world ``b`` into the objects of the CPU environment (states, velocities, flags, scans), e.g. to
        render it with ``env.render()`` or to continue on the CPU."""
        st, vel = (
            self.state[b].double().cpu().numpy(),
            self.velocity[b].double().cpu().numpy(),
        )
        for i, o in enumerate(env.objects):
            o.set_state(st[i, : o.state_dim].reshape(-1, 1))
            o._velocity = vel[i, : o.vel_shape[0]].reshape(-1, 1)
            o.arrive_flag, o.collision_flag, o.stop_flag = (
                bool(self.arrive[b, i]),
                bool(self.collision[b, i]),
                bool(self.stop[b, i]),
            )
        if self.contact is not None:
            drive = self.drive_velocity[b].double().cpu().numpy()
            for i, o in enumerate(env.objects):
                o._drive_velocity = drive[i, : o.vel_shape[0]].reshape(-1, 1)
            self.contact.sync_to(env, b)
        for g in self.sensor_groups:
            r, v = g["ranges"][b].double().cpu().numpy(), g["valid"][b].cpu().numpy()
            for k, (i, pos) in enumerate(zip(g["obj"].tolist(), g["pos"], strict=True)):
                sensor = env.objects[i].sensors[pos]
                sensor.range_data[:] = r[k]
                sensor.valid[:] = v[k]
                if g["has_velocity"]:
                    sensor.velocity[:] = g["velocity"][b, k].double().cpu().numpy().T
                if g["kind"] == "fmcw_lidar2d":
                    sensor.radial_velocity[:] = (
                        g["radial_velocity"][b, k].double().cpu().numpy()
                    )
