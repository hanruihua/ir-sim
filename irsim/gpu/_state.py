"""Batch waypoint reads and state edits for whole worlds or selected objects."""

from __future__ import annotations

import torch


def current_goal(batch, objects=None):
    """Read active waypoints without gathering the whole scene for one turn."""
    if objects is None:
        cursor = batch.goal_index[..., None, None].expand(-1, -1, 1, 3)
        return batch.goals.gather(2, cursor)[:, :, 0]
    worlds = torch.arange(batch.B, device=batch.device)[:, None]
    return batch.goals[worlds, objects, batch.goal_index[:, objects]]
