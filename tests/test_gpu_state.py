"""Public state edits, partial resets and native-world snapshots of BatchEnv."""

import pytest

torch = pytest.importorskip("torch")


def test_masked_full_scan_preserves_noise_order_and_buffers(worlds):
    _, batch = worlds
    all_rows = torch.ones_like(batch.stop)
    buffers = [g["ranges"] for g in batch.sensor_groups]
    for g in batch.sensor_groups:
        g["std"] = g["angle_std"] = 0.02
        g["velocity_std"] = 0.05
    start = batch.generator.get_state()
    expected = [
        batch._cast(g, torch.nonzero(all_rows[:, g["obj"]], as_tuple=True))
        for g in batch.sensor_groups
    ]
    end = batch.generator.get_state()
    batch.generator.set_state(start)
    batch._sensor_step(all_rows)
    assert torch.equal(end, batch.generator.get_state())
    for g, buf, (ranges, valid, extra) in zip(
        batch.sensor_groups, buffers, expected, strict=True
    ):
        assert g["ranges"] is buf
        for key, value in {"ranges": ranges, "valid": valid, **extra}.items():
            assert torch.equal(g[key], value.view_as(g[key]))


@pytest.fixture(params=["cpu"] + (["cuda"] if torch.cuda.is_available() else []))
def worlds(tmp_path, env_factory, request):
    path = tmp_path / "world.yaml"
    path.write_text("""
world: {step_time: 0.1, collision_mode: unobstructed}
robot:
  number: 3
  kinematics: {name: omni}
  shape: {name: circle, radius: 0.25}
  state: [[1, 2, 0], [4, 2, 0], [7, 2, 0]]
  sensors:
    - {name: lidar2d, number: 9, angle_range: 1.0, has_velocity: true}
    - {name: fmcw_lidar2d, number: 5, angle_range: 1.0}
""")
    env = env_factory(str(path), headless=True, log_level="CRITICAL")
    for obj in env.objects:
        obj.set_goal([obj.state.ravel().tolist(), [8, 8, 0]])
    return env, env.to_gpu(num_envs=4, device=request.param, dtype=torch.float64)


def test_place_without_goal_keeps_remaining_waypoints(worlds):
    _, batch = worlds
    batch.step([[0.25, 0.0]] * 3)
    assert (batch.goal_index == 1).all()
    original = batch.state.clone()
    queue = batch.goals.clone()
    mask = torch.zeros_like(batch.arrive)
    mask[0, 1] = mask[2, 0] = True
    poses = batch.state[..., :3].clone()
    poses[..., 1] = 6
    batch.place(mask, poses)

    assert torch.equal(batch.goals, queue)
    assert (batch.n_goals == 2).all()
    assert (batch.goal_index == 1).all()
    assert torch.equal(batch.state[~mask], original[~mask])
    assert torch.equal(batch.state[..., :3][mask], poses[mask])
    assert (batch.velocity[..., 0][~mask] == 0.25).all()
    assert not batch.velocity[mask].any()

    # Replacing a route must also rewind its cursor, only for that object.
    batch.set_goal([1], [[5, 5]], env_index=[0])
    assert batch.goal_index[0].tolist() == [1, 0, 1]
    assert batch.goal_index[2].tolist() == [1, 1, 1]
    assert batch.n_goals[0].tolist() == [2, 1, 2]
