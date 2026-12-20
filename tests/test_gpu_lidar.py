"""Check scan ordering, compact selections and index reuse on both backends."""

from importlib.util import find_spec

import numpy as np
import pytest

torch = pytest.importorskip("torch")

from irsim.gpu import TorchBatchWorld  # noqa: E402

pytestmark = [
    pytest.mark.parametrize(
        "device", ["cpu"] + (["cuda"] if torch.cuda.is_available() else [])
    ),
    pytest.mark.parametrize(
        "backend", ["torch"] + (["warp"] if find_spec("warp") else [])
    ),
]


@pytest.mark.parametrize("worlds", [0, 3])
def test_partial_cast_indices(device, backend, worlds):
    world = TorchBatchWorld(
        {
            "state": [[0, 0, 0], [2, 0, 0]],
            "radius": 0.25,
            "vel_min": [-1, -1],
            "vel_max": [1, 1],
        },
        np.empty((0, 4, 2)),
        0.1,
        {"number": 3, "range_max": 5, "angle_range": 2},
        device=device,
        num_envs=worlds,
    )
    world.set_spatial_backend(backend)
    if not worlds:
        assert world.cast().shape == (0, 2, 3)
        return
    world.state[2, 1, 0] = 3
    full = world.cast()
    assert full[:, 0, 1].tolist() == [1.75, 1.75, 2.75]
    # Repeated, out-of-order rows and omitted worlds are legal. Negative
    # indices still identify the same world and the same excluded body.
    for array in (np.array, torch.tensor):
        index = array([-1, 0, 2, 2]), array([-2, 0, 1, 0])
        assert torch.equal(world.cast(index), full[index])
        for robot in (0, array([0])):
            assert torch.equal(world.cast((index[0], robot)), full[index[0], 0])
        masks = array([True, False, True]), array([True, False])
        assert torch.equal(world.cast(masks), full[[0, 2], 0])
    empty = torch.empty(0, dtype=torch.long, device=device)
    assert world.cast((empty, empty)).shape == (0, 3)


@pytest.mark.parametrize("shape", ["circle", "rectangle"])
def test_velocity_on_exact_ties(tmp_path, env_factory, device, backend, shape):
    path = tmp_path / "ties.yaml"
    body = (
        "circle, radius: 0.5" if shape == "circle" else "rectangle, length: 1, width: 1"
    )
    path.write_text(f"""
robot:
  kinematics: {{name: omni}}
  shape: {{name: circle, radius: 0.2}}
  state: [0, 0, 0]
  sensors:
    - {{name: lidar2d, number: 9, range_max: 3, angle_range: 1, has_velocity: true}}
    - {{name: fmcw_lidar2d, number: 9, range_max: 3, angle_range: 1}}
obstacle:
  - kinematics: {{name: omni}}
    shape: {{name: {body}}}
    state: [2, 0, 0]
  - kinematics: {{name: omni}}
    shape: {{name: {body}}}
    state: [2, 0, 0]
  - shape: {{name: rectangle, length: 1, width: 1}}
    state: [2, 0, 0]
""")
    batch = env_factory(str(path), headless=True).to_gpu(device=device, num_envs=2)
    batch.set_spatial_backend(backend)
    batch.velocity[:, 1, 0] = 0.25
    batch.velocity[:, 2, 0] = -0.75
    # Static edges come first, then moving edges, then circles. The last
    # equal return wins, even if every candidate is in a separate tile.
    for budget in (1 << 20, 9):
        batch.chunk_elements = budget
        batch._sensor_step()
        assert batch.lidar_velocity[:, 0, 4, 0].tolist() == [-0.75, -0.75]
        assert batch.radial_velocity[:, 0, 4].tolist() == [-0.75, -0.75]
    # The nearer object now has a lower ID and a different velocity.
    batch.set_state([2], [[2.5, 0, 0]], env_index=[0])
    assert batch.lidar_velocity[:, 0, 4, 0].tolist() == [0.25, -0.75]


def test_all_circles_invisible(tmp_path, env_factory, device, backend, monkeypatch):
    path = tmp_path / "invisible.yaml"
    path.write_text("""
robot:
  kinematics: {name: omni}
  shape: {name: circle, radius: 0.2}
  unobstructed: true
  sensors:
    - {name: lidar2d, number: 3, range_max: 4}
""")
    batch = env_factory(str(path), headless=True).to_gpu(device=device)
    batch.set_spatial_backend(backend)

    def unexpected(*args, **kwargs):
        pytest.fail("An invisible scene should not query an index")

    monkeypatch.setattr(batch._spatial, "query", unexpected)
    batch._sensor_step()
    assert (batch.lidar == 4).all()
