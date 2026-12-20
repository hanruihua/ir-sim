"""Write one batch world back to native IR-SIM without advancing the simulation.

Copy device data per field or sensor group, before iterating over CPU objects.
The CPU behavior bridge also needs remaining routes at each decision point.
"""

from __future__ import annotations

from collections import deque
from typing import TYPE_CHECKING

import torch

if TYPE_CHECKING:
    from irsim.gpu.batch_env import BatchEnv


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
