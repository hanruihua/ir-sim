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


class StateSelection:
    """Select rows of tensors whose leading dimensions are (world, object).

    A dense placement mask avoids building an index for each selected object.
    """

    def __init__(self, index=slice(None), *, mask=None):
        self.index = index
        self.mask = mask

    @classmethod
    def cartesian(cls, batch, obj_index, env_index):
        """Select every object in every requested world, in the supplied order."""
        objects = torch.as_tensor(obj_index, device=batch.device).reshape(-1)
        worlds = (
            torch.arange(batch.B, device=batch.device)
            if env_index is None
            else torch.as_tensor(env_index, device=batch.device).reshape(-1)
        )
        return cls((worlds[:, None], objects[None]))

    def write(self, target, values):
        """Write only the supplied vector components, preserving trailing coordinates."""
        dst = target[..., : values.shape[-1]]
        if self.mask is not None:
            dst[:] = torch.where(self.mask[..., None], values, dst)
            return
        if values.ndim == 2 and isinstance(self.index, tuple):
            # Preserve explicit broadcasting when the source is another world
            # in the same storage. Implicit index_put broadcasting can reject it.
            worlds, _ = self.index
            values = values[None].expand(worlds.shape[0], -1, -1)
        dst[self.index] = values

    def fill(self, target, value):
        """Return the filled tensor. Only indexed fills update ``target`` in place."""
        if self.mask is None:
            target[self.index] = value
            return target
        mask = self.mask[..., None] if target.ndim == 3 else self.mask
        return target.masked_fill(mask, value)
