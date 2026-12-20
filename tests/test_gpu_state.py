"""Public state edits, partial resets and native-world snapshots of BatchEnv."""

from types import SimpleNamespace

import numpy as np
import pytest

torch = pytest.importorskip("torch")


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


def test_cartesian_edits_and_selective_reset(worlds):
    _, batch = worlds
    # Poses vary by world, while the two goals are shared across worlds.
    envs, objects = [3, 1], [2, 0]
    poses = [[[6, 3, 0], [2, 3, 0]], [[6, 4, 0], [2, 4, 0]]]
    goals = [[7, 7], [1, 7]]
    batch.set_state(objects, poses, env_index=envs, init=True)
    batch.set_goal(objects, goals, env_index=envs, init=True)
    assert batch.state[:, :, 1].tolist() == [[2, 2, 2], [4, 2, 4], [2, 2, 2], [3, 2, 3]]
    assert batch.goals[envs][:, objects, 0, :2].tolist() == [goals, goals]
    assert batch.n_goals[:, 0].tolist() == [2, 1, 2, 1]

    batch.set_state(objects, [[8, 5, 0], [3, 5, 0]], env_index=envs)
    batch.set_goal(objects, poses, env_index=envs)
    batch.reset(env_index=[1])
    assert batch.state[1, objects, :3].tolist() == poses[1]
    assert batch.goals[1, objects, 0, :2].tolist() == goals
    assert batch.goal_dim[1].tolist() == [2, 3, 2]
    assert batch.state[3, objects, 1].tolist() == [5, 5]
    assert batch.goals[3, objects, 0].tolist() == poses[0]


def test_world_selection_broadcasts_only_supplied_components(worlds):
    from irsim.gpu._state import StateSelection

    _, batch = worlds
    target = torch.zeros_like(batch.state)
    values = target.new_ones((batch.n_obj, 2))
    StateSelection().write(target, values)
    StateSelection(torch.tensor([3, 1], device=batch.device)).write(target, 2 * values)
    assert target[:, 0, 0].tolist() == [1, 2, 1, 2]
    assert not target[..., 2:].any()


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


def test_sync_to_writes_selected_world_and_sensor_slots(worlds):
    env, batch = worlds
    actions = torch.zeros_like(batch.velocity)
    actions[2, 1, 0] = 0.5
    batch.step(actions)
    lidar, fmcw = env.objects[0].sensors
    ranges, valid = lidar.range_data, lidar.valid
    radial = fmcw.radial_velocity
    ticks = env.world_param.count
    batch.sync_to(env, b=2)
    assert env.world_param.count == ticks
    assert lidar.range_data is ranges
    assert lidar.valid is valid
    assert fmcw.radial_velocity is radial

    # The moving robot is visible straight ahead of both sensors on robot 0.
    assert env.objects[1].state[0, 0] == pytest.approx(4.05)
    assert env.objects[1].velocity[0, 0] == 0.5
    assert lidar.valid[4]
    assert fmcw.valid[2]
    assert lidar.velocity[0, 4] == pytest.approx(0.5)
    assert fmcw.radial_velocity[2] == pytest.approx(0.5)
    for sensor, scans in zip((lidar, fmcw), batch.lidar, strict=True):
        np.testing.assert_allclose(sensor.range_data, scans[2, 0].cpu().numpy())


def test_sync_to_accepts_compatible_objects_and_sensor_buffers(worlds):
    env, batch = worlds

    class Mirror:
        state_dim = 3
        vel_shape = (2, 1)

        def __init__(self, sensors):
            self.sensors = [SimpleNamespace(**vars(s)) for s in sensors]

        def set_state(self, state):
            self.state = state

    # A compatible mirror need not inherit IR-SIM's object or sensor classes.
    target = SimpleNamespace(objects=[Mirror(obj.sensors) for obj in env.objects])
    batch.step([[0.25, 0.0]] * 3)
    batch.sync_to(target, 1)
    obj = target.objects[0]
    np.testing.assert_allclose(obj.state[:, 0], batch.state[1, 0, :3].cpu())
    np.testing.assert_allclose(obj._velocity[:, 0], [0.25, 0.0])
    np.testing.assert_allclose(obj.sensors[0].range_data, batch.lidar[0][1, 0].cpu())
    np.testing.assert_allclose(
        obj.sensors[1].radial_velocity, batch.radial_velocity[1, 0].cpu()
    )


@pytest.mark.parametrize("field", ["state", "goal"])
def test_broadcast_from_another_world_in_the_same_batch(worlds, field):
    _, batch = worlds
    if field == "state":
        update = batch.set_state
        values = batch.state
    else:
        update = batch.set_goal
        values = batch.goals[:, :, 0]
    values[0, :, 0] += 0.5
    expected = values[0].clone()
    update([0, 1, 2], values[0], env_index=[1, 2, 3])
    assert torch.equal(values, expected[None].expand_as(values))
