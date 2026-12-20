"""Batched LiDAR candidates and nearest hits shared by the tensor environments."""

import torch

from irsim.gpu._ray_casting import ray_circle_polygons, ray_segments
from irsim.lib.algorithm._blocks import blocks
from irsim.lib.algorithm.ray_cast2d_batch import (
    MAX_BLOCK_ELEMENTS,
    circle_in_range,
    segment_in_range,
)


class LidarScan:
    """One group of rays with a common range and beam count.

    Update the caller's ``best`` distances in place. Rows follow world order
    for full scans and input order for partial scans, including repeats.

    ``owners`` maps primitives to object IDs. Supply it when tracking the
    hit object for velocity or FMCW readings. ``exclude`` gives the sensor's
    own object per row, or its primitive index when there is no owner map.
    """

    def __init__(
        self,
        env,
        origin,
        direction,
        limit,
        best,
        *,
        worlds=None,
        track=False,
        intersect=ray_segments,
    ):
        self.env = env
        self.origin = origin
        self.direction = direction
        self.limit = limit
        # State indexing in the caller already checked bounds. BVH roots
        # require explicit, non-negative IDs on the same device as the rays.
        self.worlds = (
            None
            if worlds is None
            else torch.as_tensor(worlds, device=origin.device, dtype=torch.long) % env.B
        )
        self.intersect = intersect
        self.beams = direction.shape[1]
        self.best = best.view(origin.shape[0], self.beams)
        self.target = torch.full_like(best, -1, dtype=torch.long) if track else None
        self.offset = 0

    def _candidates(
        self, centers, radii, *, box=None, owners=None, exclude=None, visible=None
    ):
        """Filter conservative tiles before expanding any pair across beams."""
        env = self.env
        origin = self.origin
        if not origin.numel():
            return
        if self.worlds is None:
            origin = origin.view(env.B, -1, 2)
        reach = origin.new_full(origin.shape[:-1], self.limit)
        limit = min(env.chunk_elements, MAX_BLOCK_ELEMENTS)
        for w, row, j in env._spatial.query(
            centers, radii, origin, reach, env.chunk_elements, worlds=self.worlds
        ):
            q = w * origin.shape[1] + row if self.worlds is None else row
            x, y = self.origin[q].unbind(-1)
            if box is None:
                cx, cy = centers[w, j].unbind(-1)
                near = circle_in_range(x - cx, y - cy, self.limit + radii[w, j])
            else:
                near = segment_in_range(x, y, self.limit, box[w, j])
            if visible is not None:
                near &= visible[j]
            if exclude is not None:
                near &= (j if owners is None else owners[j]) != exclude[q]
            idx = torch.nonzero(near, as_tuple=True)
            # Bound the ray work separately from the spatial query budget.
            for part in blocks(idx[0].numel(), self.beams, limit):
                key = tuple(i[part] for i in idx)
                yield tuple(t[key] for t in torch.broadcast_tensors(w, q, j))

    def _keep_nearest(self, q, distances, owners, j):
        """Preserve primitive order on exact ties, independently of BVH traversal."""
        rows = q[:, None].expand_as(distances)
        previous = self.best[q] if self.target is not None else None
        self.best.scatter_reduce_(0, rows, distances, reduce="amin")
        if self.target is None:
            return
        pair, beam = torch.nonzero(
            torch.isfinite(distances) & (distances == self.best[q]), as_tuple=True
        )
        slot = q[pair] * self.beams + beam
        # The old scan visited static edges, moving edges, then circles, each
        # in object order. A later equal return wins, even across tiles.
        rank = owners[j[pair]] + self.offset
        tied = distances[pair, beam] == previous[pair, beam]
        rank = torch.where(tied, torch.maximum(rank, self.target[slot]), rank)
        self.target.scatter_reduce_(0, slot, rank, reduce="amax", include_self=False)

    def segments(self, start, end, box, owners=None, *, exclude=None):
        """Index enclosing squares and keep the original per-edge AABB check."""
        center = start * 0.5 + end * 0.5
        extent = torch.maximum((start - center).abs(), (end - center).abs()).amax(-1)
        for w, q, j in self._candidates(
            center, extent, box=box, owners=owners, exclude=exclude
        ):
            distances = self.intersect(
                self.origin[q, None],
                self.direction[q],
                start[w, j, None],
                end[w, j, None],
                self.limit,
            )
            self._keep_nearest(q, distances, owners, j)
        if self.target is not None:
            self.offset += self.env.n_obj

    def circles(
        self, centers, radii, headings, owners=None, *, exclude=None, visible=None
    ):
        """Use IR-SIM's rotated circle polygons, including exits from inside."""
        for w, q, j in self._candidates(
            centers,
            radii,
            owners=owners,
            exclude=exclude,
            visible=visible,
        ):
            distances = ray_circle_polygons(
                self.origin[q],
                self.direction[q],
                centers[w, j],
                radii[w, j],
                None if headings is None else headings[w, j],
                self.limit,
                self.env.unit_verts,
                self.env.unit_angles,
                intersect=self.intersect,
            )
            if distances is not None:
                self._keep_nearest(q, distances, owners, j)

    def hit_objects(self):
        """Decode the winning object ID before the optional grid-map pass."""
        if self.target is not None and self.offset:
            return torch.where(self.target < 0, -1, self.target % self.env.n_obj)
        return self.target
