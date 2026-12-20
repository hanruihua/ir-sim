"""Spatially sparse scans of 10,000 moving obstacles by 10,000 robots."""

from importlib.util import find_spec

import numpy as np
import pytest

torch = pytest.importorskip("torch")

from irsim.gpu import BatchEnv, spec_from_env  # noqa: E402

N = 10_000


@pytest.fixture
def lidar_grid(tmp_path, env_factory):
    """Tile one resolved pair rather than constructing 10,000 CPU sensors."""
    path = tmp_path / "pair.yaml"
    path.write_text("""
world: {width: 600, height: 600, step_time: 0.25, collision_mode: stop}
robot:
  kinematics: {name: omni}
  shape: {name: circle, radius: 0.25}
  state: [1, 1, 0]
  sensors:
    - {name: lidar2d, number: 3, range_max: 2, angle_range: 1.5, has_velocity: true, offset: [0.125, 0, 0]}
obstacle:
  kinematics: {name: omni}
  shape: {name: circle, radius: 0.25}
  state: [2.5, 1, 0]
""")
    spec = spec_from_env(env_factory(str(path), headless=True))
    for key, value in spec.items():
        if isinstance(value, np.ndarray):
            spec[key] = np.repeat(value, N, axis=0)
    spec["names"] = [f"{name}-{i}" for name in spec["names"] for i in range(N)]
    spec["verts"] *= N  # both shapes are circles
    spec["sensors"] = [dict(spec["sensors"][0], obj=i) for i in range(N)]
    i = np.arange(N)
    spec["state"].reshape(2, N, 4)[..., :2] += 6 * np.column_stack((i % 100, i // 100))
    spec["unobstructed"][[0, N // 2, N - 1]] = True
    return spec


@pytest.mark.parametrize(
    "device", ["cpu"] + (["cuda"] if torch.cuda.is_available() else [])
)
@pytest.mark.parametrize("backend", ["torch"] + (["warp"] if find_spec("warp") else []))
def test_lidar_grid(lidar_grid, device, backend):
    batch = BatchEnv(lidar_grid, device=device, chunk_elements=1 << 20)
    batch.set_spatial_backend(backend)
    speeds = torch.zeros(N, 2, device=device)
    speeds[::2, 0], speeds[1::2, 0] = 0.5, -0.5
    batch.step(speeds, action_index=torch.arange(N, 2 * N, device=device))

    # Only the central beam hits. Subtract the mount offset and target radius.
    ranges = torch.full((1, N, 3), 2.0, device=device)
    ranges[0, :, 1] = 1.5 - 0.125 - 0.25 + speeds[:, 0] * batch.dt
    velocity = torch.zeros(1, N, 3, 2, device=device)
    velocity[0, :, 1] = speeds

    def check():
        torch.testing.assert_close(batch.lidar, ranges)
        assert torch.equal(batch.sensor_groups[0]["valid"], ranges < 2)
        assert torch.equal(batch.lidar_velocity, velocity)

    check()
    # Only the three invisible carriers should have their scans replaced.
    mask = batch.unobstructed[None]
    poses = batch.state.clone()
    poses[..., 1] += 2.5
    batch.place(mask, poses)
    ranges[mask[:, :N]] = 2.0
    velocity[mask[:, :N]] = 0
    check()


@pytest.mark.parametrize(
    "device", ["cpu"] + (["cuda"] if torch.cuda.is_available() else [])
)
def test_place_large_invisible_subset(lidar_grid, device, monkeypatch):
    """Selecting almost every carrier must not turn a sparse scan into Q x N."""
    lidar_grid["unobstructed"][:N] = True
    batch = BatchEnv(lidar_grid, device=device)
    original = batch.lidar.clone()
    query = batch._spatial.query
    count = 0

    def counted(*args, **kwargs):
        nonlocal count
        for block in query(*args, **kwargs):
            count += torch.broadcast_tensors(*block)[0].numel()
            assert count < N * N // 4
            yield block

    monkeypatch.setattr(batch._spatial, "query", counted)
    mask = batch.unobstructed[None].clone()
    initial = batch.state.clone()
    poses = initial.clone()
    poses[..., 1] += 2.5
    for last in (True, False):
        count = 0
        mask[0, N - 1] = last
        batch.place(mask, poses if last else initial)
        assert count > 0
        if last:
            assert (batch.lidar == 2).all()
        else:
            assert torch.equal(batch.lidar[:, :-1], original[:, :-1])
            assert (batch.lidar[:, -1] == 2).all()
