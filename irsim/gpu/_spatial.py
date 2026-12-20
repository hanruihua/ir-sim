"""Device-local broad phase for batches of independent 2-D worlds.

Query origins (B, Q, 2) against centers (B, N, 2). Ranges (B, Q) and
radii (B, N) are half-widths of closed axis-aligned squares. Include every
overlap, even at a corner: a segment need not fit in the corresponding disc.
Callers handle exact geometry, visibility and self exclusion.

Yield (world, query, target) as flat triples or rectangular tiles. Full
tiles cover all worlds in order (B, 1, 1), with common rows (1, R, 1)
and targets shared (1, 1, C) or per row (B, R, C).

For compact scans supply origins (Q, 2), ranges (Q,) and worlds (Q,).
Rows address the input selection, including repeats. Compact tiles have
world and row indices (R, 1) and targets (1, C) or (R, C).
"""

import torch

from irsim.lib.algorithm._blocks import blocks, pair_blocks

_MAX_PAIRS = 1 << 20
_DIRECT_ROWS = 128
_MIN_INDEX_OBJECTS = 192
_MIN_INDEX_ROWS = 32


def _windows(centers, radii, origins, ranges, worlds=None, budget=_MAX_PAIRS):
    """Sweep along each world's wider axis and conservatively pad the bounds."""
    # Only sanitize the index. Consumers test the original geometry.
    xy = torch.nan_to_num(centers)
    span = xy.amax(1) - xy.amin(1)
    use_y = (span[:, 1] > span[:, 0])[:, None]
    axis = torch.where(use_y, xy[..., 1], xy[..., 0])
    x, order = axis.sort(dim=1)
    info = torch.finfo(x.dtype)
    largest = torch.nan_to_num(radii, nan=0.0, posinf=float("inf")).amax(
        1, keepdim=True
    )

    def bounds(points, limits):
        q = torch.where(use_y, points[..., 1], points[..., 0])
        reach = (limits + largest) * (1 + 8 * info.eps) + info.tiny**0.5
        return torch.searchsorted(x, q - reach), torch.searchsorted(
            x, q + reach, right=True
        )

    if worlds is None:
        left, right = bounds(origins, ranges)
    elif x.shape[0] == 1:
        lo, hi = bounds(origins, ranges)
        left, right = lo[0], hi[0]
    else:
        # searchsorted pairs batches. Bound its B x rows scratch space and
        # retain only each row's own world, without gathering Q copies of x.
        left = torch.empty_like(worlds, dtype=torch.long)
        right = torch.empty_like(left)
        for part in blocks(worlds.numel(), x.shape[0], budget):
            lo, hi = bounds(origins[part], ranges[part])
            key = worlds[part], torch.arange(lo.shape[1], device=x.device)
            left[part], right[part] = lo[key], hi[key]
    width = int((right - left).amax())
    # Use the widest row for every window. Shifting shorter rows inwards
    # can add candidates, which the caller filters, without repeating an ID.
    return order, left.clamp_max_(x.shape[1] - width), width


class TorchQuery:
    """Bounded rectangular tiles, optionally narrowed by a per-world sorted index."""

    name = "torch"

    def invalidate(self):
        """No persistent index. Each query reads current coordinates."""

    def query(self, centers, radii, origins, ranges, chunk_elements, *, worlds=None):
        """Yield candidate (world, row, target) indices for the caller's exact test.

        With ``worlds``, row IDs refer to the input selection. Otherwise
        they are local to each world. Every overlapping square must appear.
        """
        B, N = radii.shape
        Q = ranges.shape[-1]
        if not B or not N or not Q:
            return
        dev = centers.device
        budget = min(_MAX_PAIRS, chunk_elements // 8)
        compact = worlds is not None
        # Amortize sorting across the queries in each world.
        width = N
        min_rows = _MIN_INDEX_ROWS * (B if compact else 1)
        if N >= _MIN_INDEX_OBJECTS and min_rows <= Q:
            order, left, span = _windows(
                centers, radii, origins, ranges, worlds, budget
            )
            # Gathering copies coordinates. Use it only when the widest
            # window cuts the number of pairs by at least a factor of four.
            if span * 4 <= N:
                width = span
        subjects = torch.arange(Q, device=dev)
        partners = torch.arange(width, device=dev)
        if compact:
            for rows, cols in pair_blocks(Q, width, budget):
                w = worlds[rows, None]
                other = partners[None, cols]
                if width != N:
                    other = order[w, left[rows, None] + other]
                yield w, subjects[rows, None], other
            return
        budget //= B
        # Limit all-body collision tiles, not thousands of sensors querying
        # just a couple of edges.
        if width == N and N > 1 and Q <= N:
            budget = min(budget, min(_DIRECT_ROWS, N - 1) * N)
        worlds = torch.arange(B, device=dev)[:, None, None]
        for rows, cols in pair_blocks(Q, width, budget):
            other = partners[None, None, cols]
            if width != N:
                ranks = left[:, rows, None] + other
                other = order.gather(1, ranks.flatten(1)).view_as(ranks)
            yield worlds, subjects[None, rows, None], other


def make_query(backend):
    """Construct an index without importing Warp on the default path."""
    if backend == "torch":
        return TorchQuery()
    if backend == "warp":
        try:
            from irsim.gpu._warp_spatial import WarpQuery
        except ImportError as exc:
            raise ImportError(
                "The 'warp' spatial backend requires warp-lang>=1.20.1 and Python >=3.11. "
                "Install it with pip install 'warp-lang>=1.20.1'."
            ) from exc
        return WarpQuery()
    raise ValueError("spatial backend must be 'torch' or 'warp'")
