"""Planar transforms and circle geometry shared by the tensor backends."""

from __future__ import annotations

import math

import numpy as np
import torch

PASSIVE = 5  # PassiveKinematics stores velocity in the world frame.


def wrap_to_pi(theta):
    """Wrap a tensor of angles to [-pi, pi), preserving non-finite results."""
    return torch.remainder(theta + math.pi, 2 * math.pi) - math.pi


def transform_xy(local, cos, sin, translation=None):
    """Rotate xy vectors, optionally translating points after rotation.

    The rotation components broadcast over the leading axes of ``local``.
    Callers can reuse one rotation for a body's vertices and normals.
    """
    x = local[..., 0] * cos - local[..., 1] * sin
    y = local[..., 0] * sin + local[..., 1] * cos
    if translation is not None:
        x = x + translation[..., 0]
        y = y + translation[..., 1]
    return torch.stack((x, y), -1)


def world_velocity_xy(kin, st, vel):
    """Batched KinematicsHandler.velocity_to_xy for body or drive velocities.

    Kinematics codes broadcast over (world, object). Only omni models use
    the second component as lateral speed. Passive and static rows pass
    through in world coordinates.
    """
    c, s = torch.cos(st[..., 2]), torch.sin(st[..., 2])
    body = (kin == 2) | (kin == 3)
    vx = torch.where(body, vel[..., 0] * c - vel[..., 1] * s, vel[..., 0] * c)
    vy = torch.where(body, vel[..., 0] * s + vel[..., 1] * c, vel[..., 0] * s)
    driven = ((kin > 0) & (kin != PASSIVE))[..., None]
    return torch.where(driven, torch.stack((vx, vy), -1), vel[..., :2])


def velocity_xy(env):
    """World-frame xy velocity of each object in the current batch."""
    return world_velocity_xy(env.kin[None], env.state, env.velocity)


def circle_polygon(radius: float):
    """IR-SIM's circle boundary sorted by angle, and its inscribed radius."""
    from shapely.geometry import Point

    coords = np.asarray(Point(0.0, 0.0).buffer(radius).exterior.coords, dtype=float)[
        :-1
    ]
    coords = coords - coords.mean(axis=0)
    angles = np.arctan2(coords[:, 1], coords[:, 0])
    order = np.argsort(angles)
    verts, angles = coords[order], angles[order]
    mid = 0.5 * (verts + np.roll(verts, -1, axis=0))
    return verts, angles, float(np.hypot(mid[:, 0], mid[:, 1]).min())


def unit_circle_polygon():
    """Template for casting against circles with per-object radii."""
    return circle_polygon(1.0)
