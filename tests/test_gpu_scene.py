"""Compatibility of the plain scene dictionaries exchanged with BatchEnv."""

from copy import deepcopy

import numpy as np
import pytest

torch = pytest.importorskip("torch")

from irsim.gpu import BatchEnv, spec_from_env  # noqa: E402

DEVICES = ["cpu"] + (["cuda"] if torch.cuda.is_available() else [])


@pytest.fixture
def scene(tmp_path, env_factory):
    path = tmp_path / "scene.yaml"
    path.write_text("""
world: {collision_mode: unobstructed}
robot:
  - kinematics: {name: omni}
    state: [1, 1, 0]
    goal: [2, 1, 0]
    behavior: {name: rvo, loop: true}
    sensors:
      - {name: lidar2d, number: 8}
  - kinematics: {name: diff}
    state: [1, 4, 0]
    goal: [5, 4, 0]
    behavior: {name: sfm}
    sensors:
      - {name: fmcw_lidar2d, number: 8}
      - {name: lidar2d, number: 8}
obstacle:
  - number: 2
    kinematics: {name: omni}
    state: [[4, 2, 0], [4, 3, 0]]
    group_behavior: {name: sfm}
""")
    return env_factory(str(path), headless=True, log_level="CRITICAL")


@pytest.mark.parametrize("device", DEVICES)
def test_spec_batch_pads_remaining_and_loop_goals_without_mutating_input(scene, device):
    short = spec_from_env(scene)
    route = [[3, 1, 0], [4, 1, 0], [5, 1, 0]]
    scene.robot.set_goal(route, init=True)
    scene.robot.set_goal(route[1:])
    specs = [short, spec_from_env(scene)]
    original = deepcopy(specs)

    batch = BatchEnv(specs, num_envs=4, device=device, dtype=torch.float64)
    assert batch.n_goals[:, 0].tolist() == [1, 2, 1, 2]
    assert batch.n_init_goals[:, 0].tolist() == [1, 3, 1, 3]
    assert batch.goals[:, 0, :, 0].tolist() == [[2, 0, 0], [4, 5, 0]] * 2
    assert batch.init_goals[:, 0, :, 0].tolist() == [[2, 0, 0], [3, 4, 5]] * 2
    np.testing.assert_equal(specs, original)
    with pytest.raises(ValueError, match="must be a multiple"):
        BatchEnv(specs, num_envs=3, device=device)


@pytest.mark.parametrize("device", DEVICES)
def test_sensor_grouping_preserves_mounts_and_checks_scene_layout(scene, device):
    spec = spec_from_env(scene)
    other = deepcopy(spec)
    spec["sensors"][-1]["offset"][0] += 1e-13
    batch = BatchEnv([spec, other], device=device)
    lidar, fmcw = batch.sensor_groups
    assert lidar["obj"].tolist() == [0, 1]
    assert lidar["pos"] == [0, 1]
    assert lidar["ranges"].shape == (2, 2, 8)
    assert fmcw["kind"] == "fmcw_lidar2d"
    assert fmcw["obj"].tolist() == [1]
    assert fmcw["pos"] == [0]

    other["sensors"][-1]["offset"][0] += 1e-9
    with pytest.raises(ValueError, match="scene 1 differs from scene 0 in its sensors"):
        BatchEnv([spec, other], device=device)
    other = deepcopy(spec)
    other["sensors"][-1]["pos"] = 2
    with pytest.raises(ValueError, match="scene 1 differs from scene 0 in its sensors"):
        BatchEnv([spec, other], device=device)


def test_spec_uses_individual_defaults_and_resolved_group_parameters(scene):
    group = next(
        g.group_behavior for g in scene._object_groups if g.group_behavior.name == "sfm"
    )
    group._invoke_func.sfm.neighbor_range = 7.5
    spec = spec_from_env(scene)
    np.testing.assert_array_equal(spec["rvo_params"][0], [1.5, 1.5, 1, 1, 3])
    assert spec["rvo_mode"][0] == 0
    assert spec["target_roles"][:2].tolist() == [0, 0]
    defaults = [1.5, 10, 0.5, 1, 2.1, 10, 0.8, 2, 0.35, 2, 3, 0]
    np.testing.assert_array_equal(spec["sfm_params"][1], defaults)
    assert spec["groups"][0]["target_roles"] == 2
    assert spec["groups"][0]["par"] == [1.5, 7.5, *defaults[2:]]


@pytest.mark.parametrize("key", ["relaxation_time", "gamma", "sigma_obstacle"])
def test_sfm_error_identifies_object_and_bad_parameter(scene, key):
    robot = scene.objects[1]
    robot.obj_behavior.behavior_dict[key] = 0
    with pytest.raises(ValueError, match=key) as exc:
        spec_from_env(scene)
    assert str(exc.value) == f"{key} must be > 0, got 0.0 ({robot.name})"


def test_missing_cpu_fallback_rejected_before_geometry(scene, monkeypatch):
    spec = spec_from_env(scene, cpu_behaviors=True)
    spec["cpu_beh"][0] = True
    spec["rvo"][0] = False

    def unexpected_geometry(*args):
        pytest.fail("Invalid CPU fallback should fail before expanding geometry")

    monkeypatch.setattr(BatchEnv, "_init_geometry", unexpected_geometry)
    with pytest.raises(ValueError, match="one CPU environment per world"):
        BatchEnv(spec, num_envs=2, cpu_envs=[scene], device="cpu")


@pytest.mark.parametrize("device", DEVICES)
def test_converted_kinematics_codes_keep_passive_motion(tmp_path, env_factory, device):
    path = tmp_path / "passive.yaml"
    path.write_text("""
world: {collision_mode: contact, step_time: 0.1}
robot: {kinematics: {name: diff}, state: [1, 1, 0]}
obstacle:
  - state: [3, 2, 0]
    mass: 1.0
    shape: {name: rectangle, length: 0.8, width: 0.8}
""")
    spec = spec_from_env(env_factory(str(path), headless=True, log_level="CRITICAL"))
    # Direct callers may supply integer-convertible codes, e.g. after a text round trip.
    spec["kin"] = spec["kin"].astype(str)
    batch = BatchEnv(spec, device=device, dtype=torch.float64)
    batch.step([[0.0, 1.0, 1.0]], action_index=[1])
    np.testing.assert_allclose(batch.state[0, 1, :3].cpu(), [3, 2.1, 0.1])
