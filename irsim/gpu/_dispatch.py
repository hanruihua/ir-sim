"""Choose batched commands separately from motion limits and integration.

Group handlers see the start of the step, even for members with an explicit
action. Individual reactive handlers run only for the remaining objects.
"""

from __future__ import annotations

from typing import TYPE_CHECKING

import numpy as np
import torch

from irsim.gpu._cpu_fallback import assign_cpu_groups, cpu_velocity
from irsim.gpu.dash import dash_velocity
from irsim.gpu.rvo import rvo_velocity
from irsim.gpu.sfm import sfm_group_velocity, sfm_velocity

if TYPE_CHECKING:
    from irsim.gpu.batch_env import BatchEnv


def _assign_action(batch: BatchEnv, cmd, commanded, action, action_index):
    """Write the explicit action last, zero-padding unused velocity components."""
    values = torch.as_tensor(
        action if torch.is_tensor(action) else np.asarray(action),
        dtype=batch.dtype,
        device=batch.device,
    )
    if values.dim() == 2:
        values = values[None].expand(batch.B, -1, -1)
    idx = (
        batch.robot_index
        if action_index is None
        else torch.as_tensor(action_index, device=batch.device)
    )
    full = cmd.new_zeros((batch.B, idx.shape[0], 3))
    full[..., : values.shape[-1]] = values
    cmd[:, idx] = full
    commanded[:, idx] = True
    return idx


def prepare_commands(batch: BatchEnv, action, action_index):
    """Return commands, a ``(B, n_obj)`` mask and the remaining reactive objects.

    Keep ``commanded`` separate from velocity. An explicit zero still goes
    through the acceleration limits. A missing command bypasses them and
    lets a passive body coast in contact mode.
    """
    cmd = dash_velocity(batch)
    commanded = batch.dash[None].expand(batch.B, -1).clone()
    for group in batch.sfm_groups:
        cmd[:, group["members"]] = sfm_group_velocity(batch, group)
        commanded[:, group["members"]] = True
    if batch.cpu_groups:
        assign_cpu_groups(batch, cmd, commanded)
    reactive = batch.reactive_obj
    if action is not None:
        idx = _assign_action(batch, cmd, commanded, action, action_index)
        reactive = reactive[~torch.isin(reactive, idx)]
    return cmd, commanded, reactive


# Stable values in BatchEnv.reactive_kind. Each handler consumes object
# indices. Only the tensor solvers need positions within their parameter rows.
RVO, SFM, CPU = range(3)


def _rvo(batch, objects):
    return rvo_velocity(batch, torch.searchsorted(batch.rvo_obj, objects))


def _sfm(batch, objects):
    return sfm_velocity(batch, torch.searchsorted(batch.sfm_obj, objects))


_HANDLERS = {RVO: _rvo, SFM: _sfm, CPU: cpu_velocity}


def assign_synchronous(batch: BatchEnv, cmd, commanded, reactive):
    """Each handler sees the same snapshot and evaluates its objects together."""
    kinds = batch.reactive_kind[reactive]
    for code, handler in _HANDLERS.items():
        objects = reactive[kinds == code]
        if objects.numel():
            cmd[:, objects] = handler(batch, objects)
    commanded[:, reactive] = True


def reactive_turns(batch: BatchEnv, reactive):
    """Select handlers in object order. The caller publishes the prefix before each call."""
    # Read the order and handler codes together instead of testing every
    # handler on the device for each turn.
    turns = torch.stack((reactive, batch.reactive_kind[reactive]), dim=1).tolist()
    for k, (index, code) in enumerate(turns):
        yield index, _HANDLERS[code], reactive[k : k + 1]
