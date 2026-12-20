"""Optional grouped Warp BVH. Imported only on explicit backend selection."""

from contextlib import nullcontext

import torch
import warp as wp

from irsim.gpu._spatial import _MAX_PAIRS, TorchQuery


@wp.func
def _extent(point: wp.vec2, radius: float):
    # Bounds are float32 even for double-precision inputs. Expand for conversion,
    # addition, distance rounding and squared-distance underflow. Use the
    # Torch fallback for invalid data and coordinates outside the safe BVH range.
    scale = wp.max(wp.abs(point[0]), wp.max(wp.abs(point[1]), radius))
    if (
        not wp.isfinite(point[0])
        or not wp.isfinite(point[1])
        or not wp.isfinite(radius)
        or radius < 0.0
        or scale > 1.0e15
    ):
        return -1.0
    return radius + scale * 2.0e-6 + 2.0e-19


@wp.kernel
def _bounds(
    centers: wp.array[wp.vec2],
    radii: wp.array[float],
    lower: wp.array[wp.vec3],
    upper: wp.array[wp.vec3],
    count: wp.array[int],
    capacity: int,
):
    k = wp.tid()
    p = centers[k]
    r = _extent(p, radii[k])
    if r < 0.0:
        wp.atomic_max(count, 0, capacity + 1)
        p = wp.vec2(0.0, 0.0)
        r = 0.0
    lower[k] = wp.vec3(p[0] - r, p[1] - r, -0.5)
    upper[k] = wp.vec3(p[0] + r, p[1] + r, 0.5)


@wp.kernel
def _collect(
    tree: wp.uint64,
    n: int,
    q: int,
    worlds: wp.array[wp.int32],
    origins: wp.array[wp.vec2],
    ranges: wp.array[float],
    result: wp.array[wp.vec3i],
    count: wp.array[int],
):
    k = wp.tid()
    row = k
    world = 0
    if q == 0:
        world = worlds[k]
    else:
        world = k // q
        row = k % q
    p = origins[k]
    r = _extent(p, ranges[k])
    if r < 0.0:
        wp.atomic_max(count, 0, result.shape[0] + 1)
        return
    root = wp.bvh_get_group_root(tree, world)
    lower = wp.vec3(p[0] - r, p[1] - r, -0.5)
    upper = wp.vec3(p[0] + r, p[1] + r, 0.5)
    query = wp.bvh_query_aabb(tree, lower, upper, root)
    j = wp.int32(0)
    while wp.bvh_query_next(query, j):
        slot = wp.atomic_add(count, 0, 1)
        if slot >= result.shape[0]:
            break
        result[slot] = wp.vec3i(world, row, j - world * n)


class WarpQuery(TorchQuery):
    """Refit a grouped tree per target layout, with a root for every world."""

    name = "warp"

    def __init__(self):
        wp.init()
        self._trees = {}

    def invalidate(self):
        # A placement can completely change the ordering of the leaves.
        self._trees.clear()

    def query(self, centers, radii, origins, ranges, chunk_elements, *, worlds=None):
        if not radii.numel() or not ranges.numel():
            return
        # All rows share this buffer. A single row can have more than 16 hits.
        capacity = min(_MAX_PAIRS, chunk_elements // 8, 16 * ranges.numel())
        # The BVH padding covers float32/64 arithmetic. Lower precision
        # distance checks can round a separated pair into a collision.
        if capacity > 0 and centers.dtype in (torch.float32, torch.float64):
            stream = (
                wp.ScopedStream(wp.stream_from_torch(centers.device))
                if centers.is_cuda
                else nullcontext()
            )
            with stream:
                indices = self._query(centers, radii, origins, ranges, capacity, worlds)
            if indices is not None:
                if indices.numel():
                    yield indices.unbind(1)
                return
        yield from super().query(
            centers, radii, origins, ranges, chunk_elements, worlds=worlds
        )

    def _query(self, centers, radii, origins, ranges, capacity, worlds):
        """Return all candidate triples, including an empty tensor for no hits.

        Unsafe bounds or buffer overflow return ``None`` so PyTorch repeats
        the entire query without using any partial results.
        """
        B, N = radii.shape
        device = wp.device_from_torch(centers.device)
        layout = (B, N, centers.device)
        # Body, circle and edge counts are fixed for the life of a scene.
        # Always rewrite the bounds, even for different sets of equal length.
        tree = self._trees.get(layout)
        if tree is None:
            lower = wp.empty(B * N, dtype=wp.vec3, device=device)
            upper = wp.empty_like(lower)
        else:
            lower, upper = tree.lowers, tree.uppers

        def points(x):
            return wp.from_torch(x.reshape(-1, 2).float().contiguous(), dtype=wp.vec2)

        count = torch.zeros(1, dtype=torch.int32, device=centers.device)
        counter = wp.from_torch(count)
        wp.launch(
            _bounds,
            B * N,
            inputs=[
                points(centers),
                wp.from_torch(radii.flatten().float()),
                lower,
                upper,
                counter,
                capacity,
            ],
            device=device,
        )
        if tree is None:
            groups = torch.arange(
                B, device=centers.device, dtype=torch.int32
            ).repeat_interleave(N)
            tree = wp.Bvh(lower, upper, groups=wp.from_torch(groups))
            self._trees[layout] = tree
        else:
            tree.refit()
        result = torch.empty((capacity, 3), dtype=torch.int32, device=centers.device)
        wp.launch(
            _collect,
            ranges.numel(),
            inputs=[
                tree.id,
                N,
                ranges.shape[1] if worlds is None else 0,
                None if worlds is None else wp.from_torch(worlds.int().contiguous()),
                points(origins),
                wp.from_torch(ranges.flatten().float()),
                wp.from_torch(result, dtype=wp.vec3i),
                counter,
            ],
            device=device,
        )
        # One host read checks both kernels before any candidates are used.
        size = count.item()
        return result[:size].long() if size <= capacity else None
