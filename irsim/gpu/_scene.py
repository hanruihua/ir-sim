"""Export a resolved IR-SIM environment to the public, single-scene spec.

Object, behavior and sensor factories have already interpreted the YAML.
Only batch-specific encodings and capability checks belong here.
"""

from __future__ import annotations

import math

import numpy as np

from irsim.gpu._geometry import PASSIVE
from irsim.gpu.contact import contact_spec
from irsim.gpu.rvo import MODES as RVO_MODES
from irsim.gpu.rvo import ROLES as RVO_ROLES
from irsim.gpu.sfm import PARAMS as SFM_PARAMS
from irsim.gpu.sfm import read_params as read_sfm_params
from irsim.lib.algorithm.contact import _exterior_vertices
from irsim.lib.behavior.parameters import DASH_ANGLE_TOLERANCE, rvo_params
from irsim.world.map.obstacle_map import OCCUPANCY_THRESHOLD

KINEMATICS = {"diff": 1, "omni": 2, "omni_angular": 3, "acker": 4}
_MODES = ("stop", "unobstructed", "unobstructed_obstacles", "reactive", "contact")
_ON_CPU = (
    "it has no tensor version; pass cpu_behaviors=True (env.to_gpu, BatchEnv.from_envs) "
    "to let the CPU environment compute it every step"
)


def spec_from_env(env, cpu_behaviors: bool = False) -> dict:
    """Export one CPU world in ``env.objects`` order.

    With ``cpu_behaviors=True``, mark behaviours without a tensor implementation
    for CPU fallback. Otherwise reject them at transfer.
    """
    wp = env.world_param
    mode = wp.collision_mode
    if mode not in _MODES:
        raise NotImplementedError(
            f"BatchEnv: collision_mode '{mode}' is not supported (supported: {_MODES})"
        )
    objs = list(env.objects)
    groups = _groups_from_env(env, objs, cpu_behaviors)
    grouped = {i for group in groups for i in group["members"]}
    spec = _empty_spec(objs, wp, groups)
    if mode == "contact":
        spec["contact"] = contact_spec(env, objs)
    for i, obj in enumerate(objs):
        _read_motion(spec, i, obj)
        if not spec["static"][i] and i not in grouped:
            _read_behavior(spec, i, obj, cpu_behaviors)
        _read_goals(spec, i, obj)
        _read_shape(spec, i, obj)
        _read_sensors(spec, i, obj.sensors)
    return spec


def _empty_spec(objs, wp, groups):
    """Allocate the single-scene arrays accepted by BatchEnv."""
    n_obj = len(objs)
    # A single-goal loop needs a second waypoint for the return to the start.
    G = max(
        [len(o._goal) if o._goal is not None else 0 for o in objs]
        + [len(o._init_goal) if o._init_goal else 0 for o in objs]
        + [2]
    )
    return {
        "dt": float(wp.step_time),
        "mode": wp.collision_mode,
        "names": [o.name for o in objs],
        "robot": np.array([o.role == "robot" for o in objs]),
        "static": np.zeros(n_obj, bool),
        "unobstructed": np.array([bool(o.unobstructed) for o in objs]),
        "kin": np.zeros(n_obj, int),
        "state": np.zeros((n_obj, 4)),
        "state_dim": np.zeros(n_obj, int),
        "vel_min": np.zeros((n_obj, 3)),
        "vel_max": np.zeros((n_obj, 3)),
        "acce": np.full((n_obj, 3), np.inf),
        "wheelbase": np.ones(n_obj),
        "acker_angular": np.zeros(n_obj, bool),
        "goals": np.zeros((n_obj, G, 3)),
        "goal_dim": np.full(n_obj, 3, int),
        "n_goals": np.zeros(n_obj, int),
        "goal_threshold": np.zeros(n_obj),
        "arrive_state": np.zeros(n_obj, bool),
        "dash": np.zeros(n_obj, bool),
        "angle_tolerance": np.full(n_obj, DASH_ANGLE_TOLERANCE),
        "circle": np.zeros(n_obj, bool),
        "is_map": np.zeros(n_obj, bool),
        "map": None,
        "radius": np.zeros(n_obj),
        "center": np.zeros((n_obj, 2)),
        "verts": [None] * n_obj,
        "closed": np.ones(n_obj, bool),
        "sensors": [],
        "kin_noise": np.zeros(n_obj, bool),
        "alpha": np.zeros((n_obj, 4)),
        "wander": np.zeros(n_obj, bool),
        "loop": np.zeros(n_obj, bool),
        "rl": np.zeros((n_obj, 3)),
        "rh": np.zeros((n_obj, 3)),
        "init_goals": np.zeros((n_obj, G, 3)),
        "init_goal_dim": np.full(n_obj, 3, int),
        "n_init_goals": np.zeros(n_obj, int),
        "init_state": np.zeros((n_obj, 3)),
        "cpu_beh": np.zeros(n_obj, bool),
        "sfm": np.zeros(n_obj, bool),
        "sfm_params": np.zeros((n_obj, len(SFM_PARAMS))),
        "groups": groups,
        "rvo": np.zeros(n_obj, bool),
        "rvo_params": np.zeros((n_obj, 5)),
        "rvo_mode": np.zeros(n_obj, int),
        "target_roles": np.zeros(n_obj, int),
        "obj_radius": np.array([float(o.radius) for o in objs]),
        "centroid": np.zeros((n_obj, 2)),
        "linestring": np.array([o.shape == "linestring" for o in objs]),
        "velocity": np.zeros((n_obj, 3)),
        "arrive": np.array([bool(o.arrive_flag) for o in objs]),
        "collision": np.array([bool(o.collision_flag) for o in objs]),
        "stop": np.array([bool(o.stop_flag) for o in objs]),
    }


def _read_motion(s, i, obj):
    """Pack the handler's resolved limits and the motion supported in this mode."""
    state = np.asarray(obj.state, float).ravel()
    s["state_dim"][i] = len(state)
    s["state"][i, : min(4, len(state))] = state[:4]
    kf = obj.kf
    name = obj.kinematics
    pushed = s["mode"] == "contact" and obj.passive and not obj.static
    s["static"][i] = obj.static or (name is None and not pushed)
    if s["static"][i]:
        return
    if name not in KINEMATICS and not pushed:
        raise NotImplementedError(
            f"BatchEnv: kinematics '{name}' of {obj.name} is not supported"
        )
    if not pushed and getattr(kf, "noise", False):
        alpha = [float(x) for x in kf.alpha][:4]
        s["kin_noise"][i] = True
        s["alpha"][i, : len(alpha)] = alpha
    s["kin"][i] = PASSIVE if pushed else KINEMATICS[name]
    width = kf.action_dim
    for key, value in (
        ("velocity", obj.velocity),
        ("vel_min", obj.vel_min),
        ("vel_max", obj.vel_max),
        ("acce", obj.info.acce),
    ):
        s[key][i, :width] = np.asarray(value, float).ravel()[:width]
    if name == "acker":
        s["wheelbase"][i] = float(kf.wheelbase)
        if kf.mode not in ("steer", "angular"):
            raise NotImplementedError(
                f"BatchEnv: ackermann mode '{kf.mode}' is not supported"
            )
        s["acker_angular"][i] = kf.mode == "angular"
    ar = np.asarray(obj.info.angle_range, float).ravel()
    if not (abs(ar[0] + math.pi) < 1e-9 and abs(ar[1] - math.pi) < 1e-9):
        raise NotImplementedError(
            f"BatchEnv: angle_range {ar.tolist()} of {obj.name} is not supported"
        )


def _pack_goals(queue, dest):
    """Pack one waypoint queue. The spec records the last waypoint's width."""
    if queue is None or len(queue) == 0:
        return 0, 3
    for k, goal in enumerate(queue):
        values = np.asarray(goal, float).ravel()[:3]
        dest[k, : len(values)] = values
    return len(queue), len(values)


def _read_goals(s, i, obj):
    # The public goal is only the next waypoint. Keep both the remaining
    # queue at transfer and the initial route used for subsequent loops.
    if not s["static"][i]:
        s["wander"][i] = obj.wander
        s["loop"][i] = bool(obj.loop) and bool(obj._init_goal)
        s["rl"][i] = np.asarray(obj.rl, float).ravel()[:3]
        s["rh"][i] = np.asarray(obj.rh, float).ravel()[:3]
        if s["loop"][i]:
            s["n_init_goals"][i], s["init_goal_dim"][i] = _pack_goals(
                obj._init_goal, s["init_goals"][i]
            )
            s["init_state"][i] = np.asarray(obj.init_state, float).ravel()[:3]
    s["n_goals"][i], s["goal_dim"][i] = _pack_goals(obj._goal, s["goals"][i])
    s["goal_threshold"][i] = float(obj.goal_threshold)
    if obj.arrive_mode not in ("position", "state"):
        raise NotImplementedError(
            f"BatchEnv: arrive_mode '{obj.arrive_mode}' is not supported"
        )
    s["arrive_state"][i] = obj.arrive_mode == "state"


def _read_behavior(s, i, obj, cpu_behaviors):
    behavior = obj.obj_behavior
    cfg = behavior.behavior_dict or {}
    name = cfg.get("name")
    if name is None:
        return
    kin = obj.kinematics
    if s["kin"][i] == PASSIVE:
        raise NotImplementedError(
            f"BatchEnv: behaviour '{name}' on {obj.name}, a body without kinematics, is not supported"
        )
    if name == "dash":
        s["dash"][i] = True
        s["angle_tolerance"][i] = float(
            cfg.get("angle_tolerance", DASH_ANGLE_TOLERANCE)
        )
    elif name in ("sfm", "rvo") and kin in ("diff", "omni"):
        s[name][i] = True
        if name == "sfm":
            s["sfm_params"][i] = read_sfm_params(cfg, obj.name)
        else:
            vx, vy, acce, factor, mode, threshold = rvo_params(cfg)
            s["rvo_params"][i] = [float(x) for x in (vx, vy, acce, factor, threshold)]
            if mode not in RVO_MODES:
                raise NotImplementedError(
                    f"BatchEnv: rvo mode '{mode}' of {obj.name} is not supported"
                )
            s["rvo_mode"][i] = RVO_MODES[mode]
        s["target_roles"][i] = RVO_ROLES.get(behavior.target_roles, RVO_ROLES["all"])
    elif cpu_behaviors:
        s["cpu_beh"][i] = True
    else:
        raise NotImplementedError(
            f"BatchEnv: behaviour '{name}' of {obj.name} ({kin}): {_ON_CPU}"
        )


def _groups_from_env(env, objs, cpu_behaviors=False) -> list:
    """The groups that run a ``group_behavior`` (``EnvBase._assign_group_action``), as plain data."""
    index = {id(o): i for i, o in enumerate(objs)}
    groups = []
    for number, group in enumerate(getattr(env, "_object_groups", [])):
        gb = getattr(group, "group_behavior", None)
        if gb is None or not gb.behavior_dict or gb.name is None:
            continue
        members = [index[id(m)] for m in group.members if id(m) in index]
        if not members:
            continue
        solver = getattr(gb._invoke_func, "sfm", None)
        if gb.name != "sfm" or gb.kinematics not in ("diff", "omni") or solver is None:
            if not cpu_behaviors:
                raise NotImplementedError(
                    f"BatchEnv: group behaviour '{gb.name}' ({gb.kinematics}) of "
                    f"{objs[members[0]].name}: {_ON_CPU}"
                )
            groups.append({"kind": "cpu", "members": members, "group": number})
            continue
        cfg = {
            key: solver.neighbor_range
            if key == "neighbor_threshold"
            else getattr(solver, key)
            for key in SFM_PARAMS
        }
        groups.append(
            {
                "kind": "sfm",
                "members": members,
                "target_roles": RVO_ROLES.get(gb.target_roles, RVO_ROLES["all"]),
                "par": read_sfm_params(cfg, objs[members[0]].name),
                "social_groups": [[int(k) for k in g] for g in solver.social_groups],
                "coherence": float(solver.force_factor_coherence),
                "repulsion": float(solver.force_factor_group_repulsion),
                "threshold": None
                if solver.group_repulsion_threshold is None
                else float(solver.group_repulsion_threshold),
                "gaze": float(solver.force_factor_gaze),
                "vision": float(solver.gaze_vision_angle),
            }
        )
    return groups


def _read_shape(s, i, obj):
    geom = obj.original_geometry
    s["centroid"][i] = obj.original_centroid.ravel()
    if obj.shape == "map":
        # the grid map (world ``obstacle_map``): cast and tested through its occupancy grid
        if s["map"] is not None or obj.grid_map is None:
            raise NotImplementedError(
                "BatchEnv: one grid map with an occupancy grid is supported"
            )
        if not obj.static or np.abs(np.asarray(obj.state, float)).max() > 0:
            raise NotImplementedError(
                "BatchEnv: a grid map that moves is not supported"
            )
        reso = np.asarray(obj.grid_reso, float).ravel()
        offset = np.asarray(obj.world_offset, float).ravel()
        s["is_map"][i] = True
        s["verts"][i] = np.full((2, 2), 1.0e6)  # placeholder body, never used
        s["closed"][i] = False
        s["map"] = {
            "obj": i,
            "grid": np.asarray(obj.grid_map) > OCCUPANCY_THRESHOLD,
            "reso": (float(reso[0]), float(reso[-1])),
            "offset": (float(offset[0]), float(offset[1])),
        }
    elif obj.shape == "circle":
        c = _exterior_vertices(geom)
        s["circle"][i] = True
        s["center"][i] = c.mean(axis=0)
        s["radius"][i] = float(np.hypot(*(c - s["center"][i]).T).max())
    elif geom.geom_type == "Polygon":
        if len(geom.interiors):
            raise NotImplementedError(
                f"BatchEnv: polygon with holes ({obj.name}) is not supported"
            )
        s["verts"][i] = _exterior_vertices(geom)
    elif geom.geom_type == "LineString":
        s["verts"][i] = np.asarray(geom.coords, float)
        s["closed"][i] = False
    else:
        raise NotImplementedError(
            f"BatchEnv: shape '{obj.shape}' ({geom.geom_type}) of {obj.name} is not supported"
        )


def _read_sensors(s, i, sensors):
    for pos, sensor in enumerate(sensors):
        kind = getattr(sensor, "sensor_type", None)
        if kind == "contact2d" and s["mode"] == "contact":
            continue  # read for every object from BatchEnv.contact
        if kind not in ("lidar2d", "fmcw_lidar2d"):
            raise NotImplementedError(
                f"BatchEnv: sensor '{kind or type(sensor).__name__}' is not supported"
            )
        s["sensors"].append(
            {
                "obj": i,
                "pos": pos,
                "kind": kind,
                "has_velocity": bool(sensor.has_velocity),
                "motion_compensate": bool(getattr(sensor, "motion_compensate", False)),
                "velocity_std": float(getattr(sensor, "velocity_noise_std", 0.0)),
                "number": int(sensor.number),
                "range_min": float(sensor.range_min),
                "range_max": float(sensor.range_max),
                "angle_min": float(sensor.angle_min),
                "angle_max": float(sensor.angle_max),
                "offset": np.asarray(sensor.offset, float).ravel()[:3],
                "std": float(sensor.std) if sensor.noise else 0.0,
                "angle_std": float(sensor.angle_std) if sensor.noise else 0.0,
            }
        )
