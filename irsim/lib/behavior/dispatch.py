"""Raw commands shared by the native step and callers of native behavior handlers.

The behavior facades own handler lookup, persistent instances and role filtering.
The caller owns action priority, motion limits and integration.
"""

from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from irsim.world.object_base import ObjectBase
    from irsim.world.object_group import ObjectGroup


def individual_command(obj: ObjectBase):
    """Evaluate the configured handler without applying the object's motion limits."""
    behavior = obj.obj_behavior
    neighbors = obj.external_objects if behavior.requires_neighbors else []
    return behavior.gen_vel(obj.ego_object, neighbors)


def group_commands(group: ObjectGroup, members=None):
    """Pair each command with its member or the caller's aligned member indices.

    A short result leaves the tail uncommanded. A None entry consumes its
    slot, while a zero velocity is a command.
    """
    # Invoke outside the generator so exceptions from the handler, including
    # StopIteration from a playback controller, reach the caller unchanged.
    actions = group.gen_group_vel()
    if members is None:
        members = group.members
    return (
        (member, action)
        for member, action in zip(members, actions, strict=False)
        if action is not None
    )
