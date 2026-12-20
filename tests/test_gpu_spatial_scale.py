"""Spatial queries in two worlds with 10,000 robots and 10,000 obstacles each."""

from importlib.util import find_spec

import pytest

torch = pytest.importorskip("torch")

import irsim  # noqa: E402
from irsim.gpu import BatchEnv, spec_from_env  # noqa: E402


@pytest.fixture(scope="module")
def large_spec(tmp_path_factory):
    """Resolve the large YAML scene just once across devices and backends."""
    path = tmp_path_factory.mktemp("spatial") / "queues.yaml"
    path.write_text("""
world: {width: 40002, height: 40002, step_time: 0.1, collision_mode: stop}
robot:
  number: 10000
  kinematics: {name: omni}
  shape: {name: circle, radius: 0.25}
obstacle:
  number: 10000
  shape: {name: circle, radius: 0.25}
""")
    env = irsim.make(str(path), headless=True)
    try:
        return spec_from_env(env)
    finally:
        env.close(ending_time=0)


@pytest.mark.parametrize(
    "device", ["cpu"] + (["cuda"] if torch.cuda.is_available() else [])
)
@pytest.mark.parametrize("backend", ["torch"] + (["warp"] if find_spec("warp") else []))
def test_horizontal_and_vertical_queues(large_spec, device, backend):
    # Limit the query budget so even the sparse queues span multiple blocks.
    batch = BatchEnv(large_spec, num_envs=2, device=device, chunk_elements=1 << 18)
    if backend == "warp":
        batch.set_spatial_backend(backend)
    n = batch.robot_index.numel()
    assert n == 10_000
    assert batch.n_obj == 2 * n

    # Same IDs and overlapping coordinates in different worlds must stay isolated.
    xy = torch.full((2, batch.n_obj, 2), 2.0, device=device)
    xy[0, :, 0] = xy[1, :, 1] = 2 * torch.arange(batch.n_obj, device=device) + 2
    # The last obstacle touches the first and last robot, which are mutually clear.
    xy[0, -1, 0] = 2.375
    xy[0, n - 1, 0] = 2.75
    # The vertical queue starts with one static pair and a small gap between robots.
    xy[1, -2, 1] = xy[1, n, 1] + 0.25
    xy[1, n - 2, 1] = 4.5625
    batch.set_state(torch.arange(batch.n_obj, device=device), xy, init=True)
    initial = torch.zeros_like(batch.collision)
    initial[0, [0, n - 1, -1]] = True
    initial[1, [n, -2]] = True
    assert torch.equal(batch._collisions(), initial)

    batch.step([[0, -1]], action_index=[n - 2])
    expected = initial.clone()
    expected[1, [1, n - 2]] = True
    assert torch.equal(batch.collision, expected)
    assert torch.equal(batch.stop, expected)

    # Separate only the static pair, then restore this world's original layout.
    mask = torch.zeros_like(batch.stop)
    mask[1, -2] = True
    xy[1, -2, 1] = 40001
    batch.place(mask, xy)
    expected[1, [n, -2]] = False
    assert torch.equal(batch._collisions(), expected)
    batch.reset([1])
    assert torch.equal(batch._collisions(), initial)
