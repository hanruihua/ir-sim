"""Spatial candidate contracts and optional backend selection."""

import sys
from importlib.util import find_spec
from unittest.mock import patch

import pytest

torch = pytest.importorskip("torch")
from irsim.gpu._spatial import TorchQuery, make_query  # noqa: E402

pytestmark = pytest.mark.parametrize(
    "device", ["cpu"] + (["cuda"] if torch.cuda.is_available() else [])
)
BACKENDS = ["torch"] + (["warp"] if find_spec("warp") else [])


@pytest.fixture
def torch_query():
    """Observe fallback without replacing the Torch implementation."""
    with patch.object(
        TorchQuery, "query", autospec=True, side_effect=TorchQuery.query
    ) as query:
        yield query


@pytest.mark.parametrize("backend", BACKENDS)
@pytest.mark.parametrize("dtype", [torch.float32, torch.float64])
def test_independent_origins_and_worlds(backend, device, dtype, torch_query):
    """Queries can be sensors or neighbors with a radius unrelated to body size."""
    index = make_query(backend)
    opts = {"dtype": dtype, "device": device}
    # Coordinates may be a transposed view of a sensor or behavior tensor.
    centers = torch.zeros(2, 2, 256, **opts).transpose(1, 2)
    centers[0, :, 0] = centers[1, :, 1] = torch.arange(256, **opts) * 2
    radii = torch.full((2, 256), 0.25, **opts)
    origins = centers[:, 1::4].clone()
    # A diagonal segment endpoint can lie outside the disc of the same radius.
    origins[0] += 0.5
    origins[1] -= 0.5
    ranges = torch.full((2, 64), 0.25, **opts)
    ranges[:, 1::2] = 1.5
    trees = []

    def check():
        # A dense oracle is deliberately restricted to this small scene.
        distance = (origins[:, :, None] - centers[:, None]).abs().amax(-1)
        required = distance <= ranges[:, :, None] + radii[:, None]
        seen = torch.zeros_like(required)
        for w, q, j in index.query(centers, radii, origins, ranges, 1 << 20):
            assert (j >= 0).all()
            assert (j < centers.shape[1]).all()
            seen[w, q, j] = True
        assert required.any()
        assert seen[required].all()
        assert not seen.all()  # each world must narrow its own search
        if backend == "warp":
            torch_query.assert_not_called()
            (tree,) = index._trees.values()
            trees.append(tree)

    check()
    # Move new targets into range so stale bounds cannot pass the coverage check.
    centers[0, :, 0] += 32
    centers[1, :, 1] -= 32
    check()  # refit after motion
    centers = centers.flip(1)
    index.invalidate()
    check()  # rebuild after placement
    if backend == "warp":
        assert trees[0] is trees[1]
        assert trees[1] is not trees[2]


@pytest.mark.parametrize("backend", BACKENDS)
def test_compact_windows_keep_query_order(device, backend, torch_query):
    """Mixed axes, repeats and arbitrary world order use compact row numbers."""
    centers = torch.zeros(2, 256, 2, device=device)
    centers[0, :, 0] = centers[1, :, 1] = torch.arange(256, device=device) * 4
    radii = torch.full((2, 256), 0.25, device=device)
    rows = torch.arange(129, device=device)
    worlds, expected = rows % 2, (rows * 17) % 64
    origins = centers[worlds, expected] + 0.5
    seen = torch.zeros(129, 256, dtype=torch.bool, device=device)
    count = 0
    for w, q, j in make_query(backend).query(
        centers, radii, origins, radii[worlds, expected], 1536, worlds=worlds
    ):
        w, q, j = torch.broadcast_tensors(w, q, j)
        assert torch.equal(w, worlds[q])
        seen[q, j] = True
        count += j.numel()
    assert seen[rows, expected].all()
    assert count < seen.numel() // 4
    if backend == "warp":
        torch_query.assert_not_called()


@pytest.mark.parametrize("backend", BACKENDS)
def test_dense_queries_exceed_capacity(backend, device, torch_query):
    """Exceed the sparse buffer without losing any pairs in the fallback."""
    index = make_query(backend)
    centers = torch.zeros(2, 23, 2, device=device)
    radii = torch.ones(2, 23, device=device)
    seen = torch.zeros(2, 7, 23, dtype=torch.bool, device=device)
    for w, q, j in index.query(centers, radii, centers[:, :7], radii[:, :7], 64):
        seen[w, q, j] = True
    assert seen.all()
    if backend == "warp":
        assert index._trees
        torch_query.assert_called_once()


@pytest.mark.parametrize("backend", BACKENDS)
def test_switch_keeps_geometry_and_visibility(tmp_path, env_factory, device, backend):
    path = tmp_path / "spatial.yaml"
    path.write_text("""
world: {collision_mode: stop}
robot:
  - kinematics: {name: omni}
    shape: {name: circle, radius: 0.25}
    state: [1, 1, 0]
    unobstructed: true
obstacle:
  - shape: {name: rectangle, length: 2, width: 0.5}
    state: [1, 1, 0]
  - shape: {name: linestring, vertices: [[0, 0], [2, 0]]}
    state: [0, 4, 0]
""")
    batch = env_factory(str(path), headless=True).to_gpu(
        device=device, num_envs=2, dtype=torch.float64
    )
    batch.set_state([0], [[1, 1.75]], env_index=[1])
    flags = batch._collisions()
    assert flags.tolist() == [[True, False, False], [False, False, False]]
    batch.set_spatial_backend(backend)
    assert batch.spatial_backend == backend
    assert torch.equal(batch._collisions(), flags)
    if backend == "warp":
        trees = batch._spatial._trees.copy()
        assert trees
        batch.place(torch.zeros_like(batch.stop), batch.state.clone())
        assert batch._spatial._trees == trees
        # Moving only an invisible carrier still refits its collision bounds.
        moved = batch.state.clone()
        moved[1, 0, 1] = 1
        batch.place(batch.unobstructed[None], moved)
        assert batch._collisions()[:, 0].all()
        assert batch._spatial._trees == trees
        batch.set_state([0], [[1, 1.75]], env_index=[1])
    batch.set_state([2], [[0, 1]], env_index=[0])
    changed = batch._collisions()
    assert changed.tolist() == [[True, True, True], [False, False, False]]
    batch.set_spatial_backend("torch")
    assert torch.equal(batch._collisions(), changed)


@pytest.mark.parametrize("backend", BACKENDS)
@pytest.mark.parametrize(
    ("dtype", "x"), [(torch.float16, 0.499755859375), (torch.bfloat16, 0.498046875)]
)
def test_low_precision_tangency(tmp_path, env_factory, device, backend, dtype, x):
    path = tmp_path / "tangent.yaml"
    path.write_text("""
world: {collision_mode: stop}
robot:
  number: 2
  kinematics: {name: omni}
  shape: {name: circle, radius: 0.5}
""")
    batch = env_factory(str(path), headless=True).to_gpu(device=device, dtype=dtype)
    batch.set_state([0, 1], [[x, 1], [1.5, 1]])
    expected = batch._collisions()
    batch.set_spatial_backend(backend)
    assert torch.equal(batch._collisions(), expected)


def test_warp_is_optional(monkeypatch, device):
    monkeypatch.setitem(sys.modules, "irsim.gpu._warp_spatial", None)
    assert make_query("torch").name == "torch"
    with pytest.raises(ImportError, match="warp-lang"):
        make_query("warp")
    with pytest.raises(ValueError, match="spatial backend"):
        make_query("unknown")


def test_many_queries_few_targets(device):
    """A small target set should fit thousands of sensor rows in one tile."""
    index = make_query("torch")
    centers = torch.zeros(1, 2, 2, device=device)
    origins = torch.zeros(1, 10000, 2, device=device)
    tiles = index.query(centers, centers[..., 0], origins, origins[..., 0], 1 << 20)
    assert sum(1 for _ in tiles) == 1
