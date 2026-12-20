"""Behavior parameters shared by CPU dispatch and batch scene conversion.

Importing this module does not register handlers or import PyTorch.
"""

from typing import Any

DASH_ANGLE_TOLERANCE = 0.1


def rvo_params(kwargs: dict[str, Any]) -> tuple[Any, ...]:
    """
    Read the shared RVO tuning parameters, in the order the solvers take them.

    Args:
        kwargs (dict): Behavior keyword arguments.

    Returns:
        tuple: ``(vxmax, vymax, acce, factor, mode, neighbor_threshold)``.
    """

    return (
        kwargs.get("vxmax", 1.5),
        kwargs.get("vymax", 1.5),
        kwargs.get("acce", 1.0),
        kwargs.get("factor", 1.0),
        kwargs.get("mode", "rvo"),
        kwargs.get("neighbor_threshold", 3.0),
    )
