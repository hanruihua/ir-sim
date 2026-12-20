"""Device-side intersections for one block of sensor and shape pairs.

Callers select visible pairs and keep the nearest hit per beam. Misses
have infinite distance within a block.
"""

import torch

from irsim.gpu._geometry import transform_xy, wrap_to_pi
from irsim.lib.algorithm._blocks import blocks
from irsim.lib.algorithm.ray_cast2d_batch import MAX_BLOCK_ELEMENTS
from irsim.lib.algorithm.ray_casting_2d import ORIGIN_EPS
from irsim.util.util import cross_2d


def ray_segments(origin, direction, start, end, max_range, *, promote_range=False):
    """Intersect rays with segments, broadcasting over all but the xy axis.

    As in ray_casting_2d.cast_ray_segments, an overlap spanning the origin
    returns its positive endpoint clipped to the sensor range.
    """
    edge = end - start
    offset = start - origin
    denom = cross_2d(direction, edge)
    num_t = cross_2d(offset, edge)
    num_u = cross_2d(offset, direction)
    crossing = denom != 0
    safe = torch.where(crossing, denom, torch.ones_like(denom))
    t, u = num_t / safe, num_u / safe
    valid = crossing & (u >= 0) & (u <= 1) & (t > ORIGIN_EPS) & (t <= max_range)
    t = torch.where(valid, t, torch.full_like(t, float("inf")))
    collinear = ~crossing & (num_t.abs() <= ORIGIN_EPS)
    if bool(collinear.any()):
        a = torch.sum(offset * direction, -1)
        b = torch.sum((end - origin) * direction, -1)
        lo, hi = torch.minimum(a, b), torch.maximum(a, b)
        # TorchBatchWorld historically promotes a higher-precision limit
        # here. BatchEnv clips in the ray dtype before comparing to the limit.
        if promote_range:
            clipped = torch.clamp(hi, max=max_range)
        else:
            limit = torch.as_tensor(max_range, dtype=hi.dtype, device=hi.device)
            clipped = torch.minimum(hi, limit)
        distance = torch.where(lo > ORIGIN_EPS, lo, clipped)
        valid = (
            collinear & (hi > ORIGIN_EPS) & (lo <= max_range) & (distance <= max_range)
        )
        t = torch.where(valid, distance, t)
    return t


def ray_circle_polygons(
    origin,
    direction,
    center,
    radius,
    heading,
    max_range,
    unit_verts,
    unit_angles,
    *,
    intersect=ray_segments,
):
    """Cast (pairs, beams, 2) rays against the rotated Point.buffer polygons.

    Each pair has one origin, center and radius. A missing heading means
    zero rotation. If all rays miss the bounding circles, return ``None``
    so the caller can skip the reduction.
    """
    offset = origin - center
    b = offset[:, 0:1] * direction[..., 0] + offset[:, 1:2] * direction[..., 1]
    c = (offset[:, 0] ** 2 + offset[:, 1] ** 2 - radius * radius)[:, None]
    disc = b * b - c
    root = torch.sqrt(torch.clamp(disc, min=0.0))
    entry, exit_ = -b - root, -b + root
    touches = (disc >= 0) & (exit_ > ORIGIN_EPS) & (entry <= max_range)
    pair, beam = torch.nonzero(touches, as_tuple=True)
    if pair.numel() == 0:
        return None

    origins, directions = origin[pair], direction[pair, beam]
    entry = entry[pair, beam]
    centers, radii = center[pair], radius[pair]
    angles = torch.zeros_like(radii) if heading is None else heading[pair]
    cos, sin = torch.cos(angles)[:, None], torch.sin(angles)[:, None]
    count = len(unit_verts)

    def vertices(rows, indices):
        local = unit_verts[indices] * radii[rows, None, None]
        return transform_xy(local, cos[rows], sin[rows], centers[rows, None])

    # As in ray_cast2d_batch._polygon_distances, entry from outside needs
    # only the three edges around the entry angle. Inside, test every edge.
    distance = torch.full_like(entry, float("inf"))
    inside = entry <= ORIGIN_EPS
    outside = torch.nonzero(~inside).flatten()
    if outside.numel():
        point = origins[outside] + entry[outside, None] * directions[outside]
        delta = point - centers[outside]
        phi = wrap_to_pi(torch.atan2(delta[:, 1], delta[:, 0]) - angles[outside])
        j = torch.searchsorted(unit_angles, phi.contiguous(), right=True) - 1
        edges = torch.stack((j - 1, j, j + 1), -1) % count
        start = vertices(outside, edges)
        end = vertices(outside, (edges + 1) % count)
        distance[outside] = (
            intersect(
                origins[outside, None], directions[outside, None], start, end, max_range
            )
            .min(-1)
            .values
        )
    if outside.numel() < entry.numel():
        # A single inside origin should not expand every other hit to 64 edges.
        inside_rows = torch.nonzero(inside).flatten()
        indices = torch.arange(count, device=pair.device)
        for part in blocks(inside_rows.numel(), count, MAX_BLOCK_ELEMENTS):
            rows = inside_rows[part]
            start = vertices(rows, indices)
            distance[rows] = (
                intersect(
                    origins[rows, None],
                    directions[rows, None],
                    start,
                    torch.roll(start, -1, dims=1),
                    max_range,
                )
                .min(-1)
                .values
            )
    result = torch.full_like(disc, float("inf"))
    result[pair, beam] = distance
    return result
