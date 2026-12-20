"""Validate compatible scene specs and lay out their arrays before device transfer."""

from __future__ import annotations

import numpy as np


def tile_worlds(array, repeats):
    """Repeat the leading scene axis in order, so world b uses scene b % n_scene."""
    if repeats == 1:
        return array
    return np.tile(array, (repeats,) + (1,) * (array.ndim - 1))


class SceneBatch:
    """Construction-time view of the public specs. Never modify the caller's arrays."""

    def __init__(self, spec, num_envs):
        self.specs = [spec] if isinstance(spec, dict) else list(spec)
        self.first = self.specs[0]
        n_scene = len(self.specs)
        self.size = n_scene if num_envs is None else int(num_envs)
        if self.size % n_scene:
            raise ValueError(
                f"BatchEnv: num_envs ({self.size}) must be a multiple of the number of scenes ({n_scene})"
            )
        _check_same_structure(self.specs)
        self.repeats = self.size // n_scene
        self.slots = max(sp["goals"].shape[1] for sp in self.specs)

    def per_world(self, key):
        """Stack one field, padding both the remaining and loop queues to the same width."""
        parts = []
        for spec in self.specs:
            a = np.asarray(spec[key])
            if key in ("goals", "init_goals") and a.shape[1] < self.slots:
                padding = np.zeros((a.shape[0], self.slots - a.shape[1], 3))
                a = np.concatenate((a, padding), axis=1)
            parts.append(a)
        return tile_worlds(np.stack(parts), self.repeats)

    def polygons(self, indices):
        """Vertex counts, padded vertices, centers and bounding radii for each polygon or line."""
        counts = np.array([len(self.first["verts"][i]) for i in indices], dtype=int)
        width = counts.max(initial=2)
        verts = np.zeros((len(self.specs), len(indices), width, 2))
        for w, spec in enumerate(self.specs):
            for k, i in enumerate(indices):
                v = spec["verts"][i]
                verts[w, k, : len(v)] = v
                verts[w, k, len(v) :] = v[-1]
        valid = np.arange(width) < counts[:, None]
        centers = (verts * valid[..., None]).sum(2) / np.maximum(counts, 1)[:, None]
        distances = np.hypot(*np.moveaxis(verts - centers[:, :, None], -1, 0))
        bounds = (distances * valid).max(2)
        return (
            counts,
            tile_worlds(verts, self.repeats),
            tile_worlds(centers, self.repeats),
            tile_worlds(bounds, self.repeats),
        )


def _normalized_sensor(sensor):
    """Use the same 12-decimal mount precision for scene matching and scan grouping."""
    return {**sensor, "offset": tuple(np.round(sensor["offset"], 12))}


# Only scan parameters determine grouping. A caller may attach other metadata
# to a spec, including unhashable values such as calibration notes.
_SCAN_FIELDS = (
    "kind",
    "has_velocity",
    "motion_compensate",
    "velocity_std",
    "number",
    "range_min",
    "range_max",
    "std",
    "angle_std",
    "offset",
    "angle_min",
    "angle_max",
)


def sensor_groups(sensors):
    """Group identical scan configurations in first-seen order, keeping the carrier and slot."""
    groups = {}
    for sensor in sensors:
        normalized = _normalized_sensor(sensor)
        settings = {field: normalized[field] for field in _SCAN_FIELDS}
        key = tuple(settings.values())
        _, objects, positions = groups.setdefault(key, (settings, [], []))
        objects.append(sensor["obj"])
        positions.append(sensor["pos"])
    return groups.values()


# BatchEnv reads shared arrays from the first scene. Check them here or
# explicitly in _check_same_structure. Use per_world for arrays that can vary.
_SAME = (
    "robot", "static", "unobstructed", "kin", "state_dim", "vel_min", "vel_max", "acce", "wheelbase",
    "acker_angular", "goal_threshold", "arrive_state", "dash", "angle_tolerance", "circle", "closed",
    "kin_noise", "alpha", "wander", "loop", "rl", "rh", "rvo", "rvo_params", "rvo_mode", "target_roles",
    "linestring", "sfm", "sfm_params", "cpu_beh", "is_map",
)  # fmt: skip


def _check_same_structure(specs):
    """Scenes batched together must have the same objects (kinematics, limits, shape kind and vertex count,
    sensors, behaviour); poses, goals, radii and vertex positions may differ."""
    first = specs[0]
    for k, sp in enumerate(specs[1:], start=1):
        if (
            len(sp["names"]) != len(first["names"])
            or sp["dt"] != first["dt"]
            or sp["mode"] != first["mode"]
        ):
            raise ValueError(
                f"BatchEnv: scene {k} differs from scene 0 in object count, step time or collision mode"
            )
        for key in _SAME:
            if not np.array_equal(np.asarray(sp[key]), np.asarray(first[key])):
                raise ValueError(f"BatchEnv: scene {k} differs from scene 0 in '{key}'")
        ma, mb = sp["map"], first["map"]
        if (ma is None) != (mb is None) or (
            ma is not None
            and (ma["grid"].shape, ma["reso"], ma["offset"])
            != (mb["grid"].shape, mb["reso"], mb["offset"])
        ):
            raise ValueError(
                f"BatchEnv: scene {k} differs from scene 0 in the size or placing of its grid map"
            )
        if "contact" in first and not np.array_equal(
            sp["contact"]["passive"], first["contact"]["passive"]
        ):
            raise ValueError(
                f"BatchEnv: scene {k} differs from scene 0 in the bodies that have no kinematics"
            )
        if sp["groups"] != first["groups"]:
            raise ValueError(
                f"BatchEnv: scene {k} differs from scene 0 in its group behaviours"
            )
        for i, (a, b) in enumerate(zip(sp["verts"], first["verts"], strict=True)):
            if (a is None) != (b is None) or (a is not None and len(a) != len(b)):
                raise ValueError(
                    f"BatchEnv: scene {k} differs from scene 0 in the shape of object {i}"
                )
        if [_normalized_sensor(d) for d in sp["sensors"]] != [
            _normalized_sensor(d) for d in first["sensors"]
        ]:
            raise ValueError(f"BatchEnv: scene {k} differs from scene 0 in its sensors")
