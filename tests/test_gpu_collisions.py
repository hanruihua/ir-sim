"""Collision flags must survive tiling, spatial sorting and static cache reuse."""

import numpy as np
import pytest

torch = pytest.importorskip("torch")
pytestmark = pytest.mark.parametrize(
    "device", ["cpu"] + (["cuda"] if torch.cuda.is_available() else [])
)


def test_partner_visibility_and_static_cache(tmp_path, env_factory, device):
    path = tmp_path / "partners.yaml"
    path.write_text("""
world: {collision_mode: stop}
robot:
  - kinematics: {name: omni}
    shape: {name: circle, radius: 0.5}
    state: [1, 1, 0]
  - kinematics: {name: omni}
    shape: {name: circle, radius: 0.5}
    state: [1, 1, 0]
    unobstructed: true
obstacle:
  - shape: {name: rectangle, length: 1, width: 1}
    state: [4, 1, 0]
  - shape: {name: circle, radius: 0.5}
    state: [4, 1, 0]
    unobstructed: true
""")
    env = env_factory(str(path), headless=True)
    # Force the block budget below one row so that partners span multiple tiles.
    batch = env.to_gpu(device=device, num_envs=2, chunk_elements=32)
    original = batch.state.clone()
    initial = [False, True, False, True]
    assert batch._collisions().tolist() == [initial, initial]
    assert batch._static_hit.shape == (2, 4)
    batch.unobstructed[3] = False
    assert batch._collisions().tolist() == [[False, True, True, True]] * 2
    batch.unobstructed[3] = True
    assert batch._collisions().tolist() == [initial, initial]

    batch.set_state([0], [[4, 1]], env_index=[0])
    assert batch._collisions().tolist() == [[True, False, True, True], initial]
    # Move only a robot. Its earlier collision must not leak into the static cache.
    mask = torch.zeros_like(batch.stop)
    mask[0, 0] = True
    batch.place(mask, original)
    assert batch._collisions().tolist() == [initial, initial]
    batch.set_state([2], [[7, 1]], env_index=[1])
    assert batch._collisions().tolist() == [initial, [False, True, False, False]]


@pytest.mark.parametrize("dtype", [torch.float32, torch.float64])
def test_spatial_windows_match_native_geometry_tree(
    tmp_path, env_factory, device, dtype
):
    path = tmp_path / "windows.yaml"
    path.write_text("""
world: {width: 600, collision_mode: stop}
robot:
  - number: 200
    kinematics: {name: omni}
    shape: {name: circle, radius: 0.25}
obstacle:
  - shape: {name: rectangle, length: 2, width: 0.5}
    state: [4, 3, 0]
  - shape: {name: circle, radius: 0.25}
    state: [4, 3, 0]
    unobstructed: true
""")
    env = env_factory(str(path), headless=True)
    batch = env.to_gpu(device=device, num_envs=2, dtype=dtype)
    rng = np.random.default_rng(31)
    poses = np.zeros((2, 200, 3))
    for b in range(2):
        poses[b, :, 0] = 2 * rng.permutation(200) + 10
        poses[b, :, 1] = 3
    # Repeated partners, different spatial order per world and a rectangle
    # whose bounding circle overlaps a robot without the actual shapes touching.
    poses[0, :3, 0] = [4.0, 4.125, 4.25]
    poses[1, 0, :2] = [4, 4]
    poses[1, -2:, 0] = [500, 500.25]
    batch.set_state(list(range(200)), poses)
    flags = batch._collisions()
    for b in range(batch.B):
        batch.sync_to(env, b)
        hits = env._colliding_objects()
        assert flags[b].tolist() == [bool(hits[obj.id]) for obj in env.objects]
    assert batch._static_hit.shape == (2, batch.n_obj)


def test_dense_circles_across_blocks(tmp_path, env_factory, device):
    path = tmp_path / "dense.yaml"
    path.write_text("""
world: {collision_mode: stop}
robot:
  - number: 257
    kinematics: {name: omni}
    shape: {name: circle, radius: 0.5}
""")
    env = env_factory(str(path), headless=True)
    batch = env.to_gpu(device=device, num_envs=2)
    poses = np.zeros((2, 257, 3))
    poses[1, :, 0] = np.arange(257) * 2
    batch.set_state(list(range(257)), poses)
    flags = batch._collisions()
    assert flags[0].all()
    assert not flags[1].any()

    # Invalid geometry must not suppress collisions between unrelated objects.
    batch.cir_radius[0, -1] = torch.nan
    flags = batch._collisions()
    assert flags[0, :-1].all()
    assert not flags[0, -1]
    assert not flags[1].any()


def test_collision_block_updates_only_its_world(device):
    """A backend may tile across worlds as well as across bodies."""
    from irsim.gpu._collision import _record

    flags = torch.zeros(2, 3, dtype=torch.bool, device=device)
    world = torch.tensor([[[1]]], device=device)
    first = torch.tensor([[[0]]], device=device)
    others = torch.tensor([[[1, 2]]], device=device)
    hit = torch.tensor([[[True, False]]], device=device)
    partner = torch.ones(3, dtype=torch.bool, device=device)
    _record(flags, world, first, others, hit, partner)
    assert flags.tolist() == [[False, False, False], [True, True, False]]
