"""Bridge one device world to its stateful native behavior handlers."""

from __future__ import annotations

from typing import TYPE_CHECKING

import numpy as np

from irsim.gpu._sync import write_remaining_goals
from irsim.lib.behavior.dispatch import group_commands, individual_command

if TYPE_CHECKING:
    from irsim.gpu.batch_env import BatchEnv


def _sync_world(batch: BatchEnv, b: int):
    """Include the remaining route for handlers that inspect upcoming waypoints."""
    env = batch._cpu_envs[b]
    batch.sync_to(env, b)
    write_remaining_goals(batch, env, b)
    return env


def _write_command(row, command):
    """Convert a native column or flat velocity to the three component batch layout."""
    values = np.asarray(command, float).ravel()[:3]
    row[: len(values)] = values
    row[len(values) :] = 0


def cpu_velocity(batch: BatchEnv, objects):
    """Evaluate all selected objects at the same point in each world's step."""
    indices = objects.tolist()
    out = np.empty((batch.B, len(indices), 3))
    for b in range(batch.B):
        env = _sync_world(batch, b)
        for k, i in enumerate(indices):
            _write_command(out[b, k], individual_command(env.objects[i]))
    return batch._t(out)


def assign_cpu_groups(batch: BatchEnv, cmd, commanded):
    """Evaluate only unported groups and transfer their commands together."""
    capacity = batch.B * sum(len(g["members"]) for g in batch.cpu_groups)
    out = np.empty((capacity, 3))
    indices = np.empty(capacity, dtype=np.int64)
    objects = range(batch.n_obj)
    used = 0
    for b in range(batch.B):
        env = _sync_world(batch, b)
        offset = b * batch.n_obj
        for spec in batch.cpu_groups:
            group = env._object_groups[spec["group"]]
            for i, action in group_commands(group, spec["members"]):
                indices[used] = offset + objects[i]
                _write_command(out[used], action)
                used += 1
    if not used:
        return
    keys, values = indices[:used], out[:used]
    # Ordered, disjoint groups already have unique destinations. For overlaps,
    # keep the last valid command before writing to the device.
    if (keys[1:] <= keys[:-1]).any():
        keys, last = np.unique(keys[::-1], return_index=True)
        values = values[::-1][last]
    index = batch._long(np.stack(np.divmod(keys, batch.n_obj))).unbind()
    cmd[index] = batch._t(values)
    commanded[index] = True
