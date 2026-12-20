"""Write one batch world back to native IR-SIM without advancing the simulation.

Copy device data per field or sensor group, before iterating over CPU objects.
The CPU behavior bridge also needs remaining routes at each decision point.
"""

from __future__ import annotations

from collections import deque
from typing import TYPE_CHECKING

import torch

from irsim.world.object_base import _store_velocity
from irsim.world.sensors.lidar2d import _store_readings

if TYPE_CHECKING:
    from irsim.gpu.batch_env import BatchEnv


def write_objects(batch: BatchEnv, env, b: int):
    """Restore poses, body velocities, optional drive velocities and status flags."""
    states = batch.state[b].double().cpu().numpy()
    velocities = batch.velocity[b].double().cpu().numpy()
    drives = (
        batch.drive_velocity[b].double().cpu().numpy()
        if batch.contact is not None
        else None
    )
    flags = torch.stack(
        (batch.arrive[b], batch.collision[b], batch.stop[b]), dim=-1
    ).tolist()
    for i, obj in enumerate(env.objects):
        obj.set_state(states[i, : obj.state_dim].reshape(-1, 1))
        width = obj.vel_shape[0]
        _store_velocity(
            obj,
            velocities[i, :width].reshape(-1, 1),
            drives[i, :width].reshape(-1, 1) if drives is not None else None,
        )
        obj.arrive_flag, obj.collision_flag, obj.stop_flag = flags[i]


def write_scans(batch: BatchEnv, env, b: int):
    """Copy resolved measurements into existing buffers without sampling noise again."""
    for group in batch.sensor_groups:
        ranges = group["ranges"][b].double().cpu().numpy()
        valid = group["valid"][b].cpu().numpy()
        velocity = None
        if group["has_velocity"]:
            velocity = group["velocity"][b].double().cpu().numpy().swapaxes(-1, -2)
        radial = None
        if group["kind"] == "fmcw_lidar2d":
            radial = group["radial_velocity"][b].double().cpu().numpy()

        mounts = zip(group["obj"].tolist(), group["pos"], strict=True)
        for k, (i, pos) in enumerate(mounts):
            sensor = env.objects[i].sensors[pos]
            _store_readings(sensor, ranges[k], valid[k])
            if velocity is not None:
                sensor.velocity[:] = velocity[k]
            if radial is not None:
                sensor.radial_velocity[:] = radial[k]


def write_remaining_goals(batch: BatchEnv, env, b: int):
    """Expose the unconsumed waypoint queue to CPU handlers, keeping the initial route."""
    goals = batch.goals[b].double().cpu().numpy()
    routes = torch.stack(
        (batch.goal_index[b], batch.n_goals[b], batch.goal_dim[b]), dim=-1
    ).tolist()
    for i, obj in enumerate(env.objects):
        first, count, width = routes[i]
        remaining = None
        if count:
            remaining = deque(goals[i, k, :width].tolist() for k in range(first, count))
        obj.set_goal(remaining)
        obj._invalidate_reactive_cache()
