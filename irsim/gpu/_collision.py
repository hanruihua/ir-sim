"""IR-SIM collision rules applied to conservative spatial query results."""

import torch

from irsim.util.util import cross_2d as _cross


def _segments_touch(a, b, c, d):
    """Closed segments ``ab`` and ``cd`` share a point (broadcast); touching and collinear overlap count."""
    ab, cd = b - a, d - c
    o1, o2 = _cross(ab, c - a), _cross(ab, d - a)
    o3, o4 = _cross(cd, a - c), _cross(cd, b - c)
    general = (o1 * o2 <= 0) & (o3 * o4 <= 0) & ~((o1 == 0) & (o2 == 0))
    # Collinear segments must overlap on both coordinate axes.
    col = (o1 == 0) & (o2 == 0)
    lo1, hi1 = torch.minimum(a, b), torch.maximum(a, b)
    lo2, hi2 = torch.minimum(c, d), torch.maximum(c, d)
    overlap = ((lo1 <= hi2) & (lo2 <= hi1)).all(-1)
    return general | (col & overlap)


def edge_ends(V, n, closed=None):
    """Next vertices and valid edges, excluding padded rows and open ends."""
    k = torch.arange(V.shape[1], device=V.device)[None]
    nxt = torch.gather(V, 1, ((k + 1) % n[:, None])[..., None].expand(-1, -1, 2))
    count = n if closed is None else n - (~closed).long()
    return nxt, k < count[:, None]


def _point_in_polygon(p, V, n):
    """Test ``p (K, 2)`` against polygons ``V (K, m, 2)`` by the even-odd rule.

    Callers handle boundary points separately by testing edge intersections
    or measuring the distance to the edges.
    """
    a = V
    b, valid = edge_ends(V, n)
    py, px = p[:, None, 1], p[:, None, 0]
    straddle = (a[..., 1] > py) != (b[..., 1] > py)
    dy = b[..., 1] - a[..., 1]
    xint = a[..., 0] + (py - a[..., 1]) * (b[..., 0] - a[..., 0]) / torch.where(
        dy == 0, torch.ones_like(dy), dy
    )
    crossings = (straddle & (px < xint) & valid).sum(-1)
    return crossings % 2 == 1


def _point_shape_distance(p, V, n, closed, a, b, ok_edge):
    """Distance from the points ``p (K, N, 2)`` to the shapes ``V (K, m, 2)`` (``shapely.distance``): zero inside
    a closed polygon, else the distance to its edges ``a, b (K, 1, m, 2)`` where ``ok_edge (K, 1, m)``."""
    x = p[:, :, None]
    ab = b - a
    t = ((x - a) * ab).sum(-1) / (ab * ab).sum(-1).clamp(min=1e-30)
    q = a + t.clamp(0.0, 1.0)[..., None] * ab
    d = torch.sqrt(((x - q) ** 2).sum(-1))
    d = torch.where(ok_edge, d, torch.full_like(d, float("inf"))).min(-1).values
    K, N = p.shape[:2]
    inside = _point_in_polygon(
        p.reshape(K * N, 2), V.repeat_interleave(N, 0), n.repeat_interleave(N)
    ).view(K, N)
    return torch.where(inside & closed[:, None], torch.zeros_like(d), d)


def _shapes_intersect(Va, na, ca, Vb, nb, cb):
    """``shapely.intersects`` of shapes given as padded vertex lists ``V (K, m, 2)``, vertex counts ``n (K,)``
    and ``closed (K,)`` (polygon) or open (polyline): an edge pair touches, or one lies inside the other."""

    a1, va = edge_ends(Va, na, ca)
    b1, vb = edge_ends(Vb, nb, cb)
    touch = _segments_touch(Va[:, :, None], a1[:, :, None], Vb[:, None], b1[:, None])
    hit = (touch & va[:, :, None] & vb[:, None]).flatten(1).any(-1)
    hit |= ca & _point_in_polygon(Vb[:, 0], Va, na)
    hit |= cb & _point_in_polygon(Va[:, 0], Vb, nb)
    return hit


def _record(out, world, a, other, hit, partner):
    """Only the partner's unobstructed flag determines each endpoint."""
    forward, reverse = hit & partner[other], hit & partner[a]
    # A sparse list or overlapping windows can name a body more than once.
    # CUDA supports scatter amax on byte, not bool.
    flags = out.view(torch.uint8)
    # Only a full world-major tile can reduce straight into every row.
    # Sparse triples and world subsets must use their explicit world IDs.
    if hit.ndim != 3 or world.shape != (out.shape[0], 1, 1):
        offset = world * out.shape[1]
        for ids, values in ((a, forward), (other, reverse)):
            index = (offset + ids).expand_as(hit)
            flags.view(-1).scatter_reduce_(
                0,
                index.reshape(-1),
                values.view(torch.uint8).reshape(-1),
                reduce="amax",
            )
    else:
        out[:, a.flatten()] |= forward.any(-1)
        if other.shape[:2] == (1, 1):
            out[:, other.flatten()] |= reverse.any(1)
        else:
            flags.scatter_reduce_(
                1, other.flatten(1), reverse.flatten(1).view(torch.uint8), reduce="amax"
            )


def pair_hits(env, centers, radii, inner, subjects, static_rows):
    """Resolve the candidate pairs and reduce them immediately to per-body flags."""
    out = torch.zeros_like(env.collision)
    if not subjects.numel() or (static_rows and subjects.numel() < 2):
        return out
    if not static_rows and subjects.numel() == env.n_obj:
        subjects = subjects[:-1]  # Last moving row has no higher-index partner.
    partner = ~env.unobstructed & ~env.is_map
    vertices = max(env.M, env.pol_verts.shape[2])
    block = max(1, env.chunk_elements // (vertices * vertices * 4))
    origins, ranges = centers[:, subjects], radii[:, subjects]
    for world, row, other in env._spatial.query(
        centers, radii, origins, ranges, env.chunk_elements
    ):
        a = subjects[row]
        x, y = centers[world, other].unbind(-1)
        dx = origins[world, row, 0] - x
        dy = origins[world, row, 1] - y
        dist = torch.sqrt(dx**2 + dy**2)
        near = dist <= ranges[world, row] + radii[world, other]
        # Keep the original argument order, including both static directions.
        if static_rows:
            near &= env.static[other] & (a != other)
        else:
            near &= env.static[other] | (a < other)
        if env.map is not None:
            near &= ~env.is_map[other]
        hit = near & (dist <= inner[world, a] + inner[world, other])
        if env.P:
            hit &= env.is_circle[a] & env.is_circle[other]
        idx = torch.nonzero(near & ~hit, as_tuple=True)
        for k in range(0, idx[0].numel(), block):
            sl = tuple(t[k : k + block] for t in idx)
            b, i, j = (t[sl] for t in torch.broadcast_tensors(world, a, other))
            hit[sl] = _shapes_intersect(
                *env._shape_vertices(b, i), *env._shape_vertices(b, j)
            )
        _record(out, world, a, other, hit, partner)
    return out
