"""BatchEnv (``env.to_gpu``): every world stepped on a torch device must follow the CPU environment it was built from.

Each case builds a scenario with the CPU IR-SIM, copies it with ``env.to_gpu`` and steps both side by side,
comparing states, velocities, LiDAR scans and the arrive / collision / stop flags of every object at every step.
"""

import numpy as np
import pytest

torch = pytest.importorskip("torch")

import irsim  # noqa: E402
from irsim.gpu import BatchEnv  # noqa: E402

MIXED = """
world: {height: 20, width: 20, step_time: 0.1, collision_mode: stop}
robot:
  - kinematics: {name: diff}
    shape: {name: circle, radius: 0.3}
    state: [2, 2, 0]
    goal: [8, 8, 0]
    vel_max: [1.5, 1.0]
    acce: [2.0, 3.0]
    behavior: {name: dash}
    sensors:
      - {name: lidar2d, range_min: 0.1, range_max: 6, angle_range: 3.14, number: 30, offset: [0.1, 0, 0.2]}
  - kinematics: {name: acker}
    shape: {name: rectangle, length: 1.6, width: 0.8, wheelbase: 1.0}
    state: [5, 2, 1.57, 0]
    goal: [5, 15, 0]
    vel_max: [2, 0.7]
    behavior: {name: dash}
  - kinematics: {name: omni}
    shape: {name: polygon, vertices: [[0.4, 0], [-0.3, 0.3], [-0.3, -0.3]]}
    state: [8, 2, 0.5]
    goal: [15, 15, 0]
    behavior: {name: dash}
obstacle:
  - shape: {name: circle, radius: 1.0}
    state: [10, 10, 0]
  - shape: {name: rectangle, length: 2, width: 1}
    state: [6, 9, 0.6]
  - shape: {name: linestring, vertices: [[1, 12], [4, 14], [7, 13]]}
    state: [0, 0, 0]
  - kinematics: {name: omni}
    shape: {name: circle, radius: 0.4}
    state: [14, 5, 0]
    goal: [3, 5, 0]
    behavior: {name: dash}
    vel_max: [0.8, 0.8]
"""

CROWD = """
world: {height: 20, width: 20, step_time: 0.1, collision_mode: stop}
robot:
  - number: 12
    distribution: {name: circle, radius: 7.0, center: [10, 10]}
    kinematics: {name: diff}
    shape: {name: circle, radius: 0.25}
    vel_max: [1.2, 1.5]
    behavior: {name: dash}
    sensors:
      - {name: lidar2d, range_min: 0.0, range_max: 5, angle_range: 6.28, number: 48}
obstacle:
  - number: 8
    distribution: {name: manual}
    state: [[5, 5, 0.3], [14, 6, 1.0], [7, 13, -0.4], [12, 12, 2.0], [10, 4, 0], [4, 10, 0.7], [15, 10, -1.2], [10, 16, 0.1]]
    shape:
      - {name: circle, radius: 0.6}
      - {name: rectangle, length: 1.5, width: 0.8}
      - {name: polygon, vertices: [[0, 0], [1.2, 0], [1.2, 0.4], [0.4, 0.4], [0.4, 1.2], [0, 1.2]]}
      - {name: circle, radius: 0.3}
"""

MODES = """
world: {height: 20, width: 20, step_time: 0.05, collision_mode: %s}
robot:
  - kinematics: {name: omni_angular}
    shape: {name: rectangle, length: 0.8, width: 0.5}
    state: [2, 3, 0.3]
    goal: [16, 15, 1.0]
    vel_max: [1.0, 1.0, 1.5]
    acce: [3, 3, 4]
    arrive_mode: state
    goal_threshold: 0.2
    behavior: {name: dash, angle_tolerance: 0.05}
    sensors:
      - {name: lidar2d, range_min: 0.2, range_max: 8, angle_range: 4.0, number: 25, offset: [0.2, 0.1, -0.3]}
  - kinematics: {name: acker, mode: angular}
    shape: {name: rectangle, length: 1.8, width: 0.9, wheelbase: 1.2}
    state: [3, 16, -0.5, 0]
    goal: [16, 4, 0]
    vel_max: [1.5, 1.0]
    behavior: {name: dash}
    sensors:
      - {name: lidar2d, range_max: 10, angle_range: 3.14, number: 60}
  - kinematics: {name: omni}
    shape: {name: circle, radius: 0.3}
    state: [10, 2, 0]
    goal: [10, 18, 0]
    behavior: {name: dash}
    unobstructed: true
  - kinematics: {name: diff}
    shape: {name: circle, radius: 0.35}
    state: [18, 10, 3.14]
    goal: [2, 10, 0]
    vel_max: [1.0, 1.2]
    behavior: {name: dash}
obstacle:
  - number: 5
    distribution: {name: manual}
    kinematics: {name: omni}
    shape: {name: circle, radius: 0.4}
    state: [[6, 6, 0], [9, 9, 0], [12, 12, 0], [14, 7, 0], [7, 13, 0]]
    goal: [[14, 14, 0], [3, 9, 0], [12, 3, 0], [5, 7, 0], [15, 13, 0]]
    vel_max: [0.7, 0.7]
    behavior: {name: dash}
  - shape: {name: linestring, vertices: [[5, 1], [8, 1.5], [12, 1], [15, 2.5]]}
    state: [0, 0, 0]
  - shape: {name: rectangle, length: 3, width: 0.3}
    state: [10, 10, 0.8]
"""

ARRIVE = """
world: {height: 20, width: 20, step_time: 0.1, collision_mode: unobstructed}
robot:
  - kinematics: {name: omni_angular}
    shape: {name: circle, radius: 0.2}
    state: [2, 2, 0]
    goal: [6, 5, 1.2]
    vel_max: [1.0, 1.0, 1.0]
    acce: [5, 5, 2]
    arrive_mode: state
    goal_threshold: 0.15
    behavior: {name: dash}
  - kinematics: {name: diff}
    shape: {name: circle, radius: 0.2}
    state: [15, 3, 1.57]
    goal: [15, 9, 0]
    behavior: {name: dash}
  - kinematics: {name: acker}
    shape: {name: rectangle, length: 1.0, width: 0.5, wheelbase: 0.7}
    state: [3, 12, 0, 0]
    goal: [12, 15, 0]
    goal_threshold: 0.3
    vel_max: [1.5, 0.8]
    behavior: {name: dash}
  - kinematics: {name: omni}
    shape: {name: circle, radius: 0.2}
    state: [18, 18, 0]
    goal: [12, 12, 0]
    behavior: {name: dash}
"""


def _make(tmp_path, text, name="world.yaml"):
    path = tmp_path / name
    path.write_text(text)
    return irsim.make(str(path), display=False, save_ani=False, log_level="CRITICAL")


def _devices():
    return ["cpu"] + (["cuda"] if torch.cuda.is_available() else [])


def _compare(
    env, genv, steps, actions=False, tol_state=1e-9, tol_scan=1e-7, flags=True, seed=0
):
    objs = list(env.objects)
    robots = [o for o in objs if o.role == "robot"]
    rng = np.random.default_rng(seed)
    seen = {"arrive": False, "collision": False}
    for _ in range(steps):
        if actions:
            acts = [
                rng.uniform(o.vel_min.ravel(), o.vel_max.ravel()) * 1.3 for o in robots
            ]
            env.step([a.reshape(-1, 1) for a in acts], action_id=[o.id for o in robots])
            padded = np.zeros((len(robots), 3))
            for k, a in enumerate(acts):
                padded[k, : len(a)] = a
            genv.step(padded)
        else:
            env.step()
            genv.step()
        for b in (0, genv.B - 1):
            st = genv.state[b].double().cpu().numpy()
            vel = genv.velocity[b].double().cpu().numpy()
            for i, o in enumerate(objs):
                d = np.abs(st[i, : o.state_dim] - o.state.ravel())
                if o.state_dim > 2:
                    d[2] = abs((d[2] + np.pi) % (2 * np.pi) - np.pi)
                assert d.max() <= tol_state, (o.name, d)
                if not o.static:
                    assert (
                        np.abs(vel[i, : o.vel_shape[0]] - o._velocity.ravel()).max()
                        <= tol_state
                    ), o.name
                if flags:
                    assert bool(genv.arrive[b, i]) == bool(o.arrive_flag), (
                        o.name,
                        "arrive",
                    )
                    assert bool(genv.collision[b, i]) == bool(o.collision_flag), (
                        o.name,
                        "collision",
                    )
                    assert bool(genv.stop[b, i]) == bool(o.stop_flag), (o.name, "stop")
                seen["arrive"] |= bool(o.arrive_flag)
                seen["collision"] |= bool(o.collision_flag)
            for g in genv.sensor_groups:
                r = g["ranges"][b].double().cpu().numpy()
                for k, i in enumerate(g["obj"].tolist()):
                    for sensor in objs[i].sensors:
                        if sensor.number == g["K"]:
                            assert np.abs(r[k] - sensor.range_data).max() <= tol_scan, (
                                objs[i].name
                            )
        assert bool(genv.done()[0]) == bool(env.done())
    return seen


@pytest.mark.parametrize("device", _devices())
@pytest.mark.parametrize("actions", [False, True])
def test_mixed_scene_matches_cpu(tmp_path, device, actions):
    env = _make(tmp_path, MIXED)
    genv = env.to_gpu(num_envs=3, device=device, dtype=torch.float64)
    assert isinstance(genv, BatchEnv)
    seen = _compare(env, genv, 300, actions=actions)
    assert seen["collision"]
    assert actions or seen["arrive"]


@pytest.mark.parametrize("device", _devices())
@pytest.mark.parametrize("actions", [False, True])
def test_crowd_with_lidar_matches_cpu(tmp_path, device, actions):
    env = _make(tmp_path, CROWD)
    genv = env.to_gpu(num_envs=2, device=device, dtype=torch.float64)
    seen = _compare(env, genv, 200, actions=actions)
    assert seen["collision"]


@pytest.mark.parametrize(
    "mode", ["stop", "unobstructed", "unobstructed_obstacles", "reactive"]
)
def test_collision_modes_match_cpu(tmp_path, mode):
    # In the modes without stopping the Ackermann robot keeps turning its steering angle, and tan(steer)
    # amplifies rounding differences; the tolerance allows for that.
    env = _make(tmp_path, MODES % mode)
    genv = env.to_gpu(num_envs=2, device="cpu", dtype=torch.float64)
    _compare(env, genv, 300, tol_state=1e-6, tol_scan=1e-5)
    env = _make(tmp_path, MODES % mode, name="world_actions.yaml")
    genv = env.to_gpu(num_envs=2, device="cpu", dtype=torch.float64)
    _compare(env, genv, 150, actions=True)


def test_arrival_of_every_kinematics(tmp_path):
    env = _make(tmp_path, ARRIVE)
    genv = env.to_gpu(num_envs=2, device="cpu", dtype=torch.float64)
    _compare(env, genv, 400)
    assert all(o.arrive_flag for o in env.objects)
    assert bool(genv.arrive.all())
    assert bool(genv.done().all())


def test_float32_stays_close(tmp_path):
    env = _make(tmp_path, MIXED)
    genv = env.to_gpu(num_envs=2, device="cpu", dtype=torch.float32)
    _compare(env, genv, 150, actions=True, tol_state=5e-4, tol_scan=5e-3, flags=False)


def test_reset_set_state_and_sync(tmp_path):
    env = _make(tmp_path, MIXED)
    genv = env.to_gpu(num_envs=4, device="cpu", dtype=torch.float64)
    start = genv.state.clone()
    for _ in range(40):
        genv.step()
    assert not torch.allclose(genv.state, start)
    genv.reset(env_index=[1, 3])
    assert torch.equal(genv.state[1], start[1])
    assert torch.equal(genv.state[3], start[3])
    assert not torch.allclose(genv.state[0], start[0])
    # a different pose and goal in one world only
    genv.set_state([0], [[3.0, 3.0, 0.0]], env_index=[2])
    genv.set_goal([0], [[6.0, 3.0, 0.0]], env_index=[2])
    assert torch.allclose(
        genv.state[2, 0, :3], torch.tensor([3.0, 3.0, 0.0], dtype=torch.float64)
    )
    other = genv.state[0, 0].clone()
    arrived = False
    for _ in range(40):
        genv.step()
        if bool(genv.arrive[2, 0]):  # world 2 drives along y = 3 to its new goal
            arrived = True
            break
    assert arrived
    assert abs(float(genv.state[2, 0, 0]) - 6.0) < 0.1
    assert abs(float(genv.state[2, 0, 1]) - 3.0) < 0.1
    assert not torch.allclose(genv.state[0, 0], other)
    assert abs(float(genv.state[0, 0, 1]) - 3.0) > 1.0
    # world 2 written back into the CPU objects
    genv.sync_to(env, 2)
    assert np.allclose(env.objects[0].state.ravel(), genv.state[2, 0, :3].numpy())
    assert np.allclose(
        env.objects[0]._velocity.ravel(), genv.velocity[2, 0, :2].numpy()
    )
    assert env.objects[0].arrive_flag == bool(genv.arrive[2, 0])


def test_scan_noise_is_drawn_on_the_device(tmp_path):
    text = MIXED.replace("number: 30,", "number: 30, noise: true, std: 0.05,")
    env = _make(tmp_path, text)
    clean = _make(tmp_path, MIXED, name="clean.yaml").to_gpu(
        num_envs=1, device="cpu", dtype=torch.float64
    )
    noisy = env.to_gpu(num_envs=1, device="cpu", dtype=torch.float64)
    clean.step()
    noisy.step()
    hit = clean.lidar < 6.0
    assert bool(hit.any())
    diff = (noisy.lidar - clean.lidar)[hit]
    assert 0.0 < float(diff.abs().mean()) < 0.2
    assert torch.equal(noisy.lidar[~hit], clean.lidar[~hit])


@pytest.mark.parametrize(
    ("old", "new"),
    [
        ("collision_mode: stop", "collision_mode: contact"),
        (
            "goal: [8, 8, 0]\n    vel_max: [1.5, 1.0]\n    acce: [2.0, 3.0]\n    behavior: {name: dash}",
            "goal: [8, 8, 0]\n    vel_max: [1.5, 1.0]\n    acce: [2.0, 3.0]\n    behavior: {name: rvo}",
        ),
    ],
)
def test_unsupported_features_raise(tmp_path, old, new):
    assert old in MIXED
    env = _make(tmp_path, MIXED.replace(old, new))
    with pytest.raises(NotImplementedError):
        env.to_gpu(num_envs=1, device="cpu")


LOOP = """
world: {height: 20, width: 20, step_time: 0.1, collision_mode: unobstructed}
robot:
  - kinematics: {name: omni}
    shape: {name: circle, radius: 0.2}
    state: [2, 2, 0]
    goal: [[6, 2, 0], [6, 6, 0], [2, 6, 0]]
    behavior: {name: dash, loop: true}
  - kinematics: {name: diff}
    shape: {name: circle, radius: 0.2}
    state: [12, 3, 0]
    goal: [16, 3, 0]
    vel_max: [1.0, 2.0]
    behavior: {name: dash, loop: true}
  - kinematics: {name: omni_angular}
    shape: {name: circle, radius: 0.2}
    state: [3, 12, 0.5]
    goal: [8, 14, -1.0]
    vel_max: [1.0, 1.0, 1.5]
    arrive_mode: state
    goal_threshold: 0.15
    behavior: {name: dash, loop: true}
"""

WANDER = """
world: {height: 20, width: 20, step_time: 0.1, collision_mode: unobstructed}
robot:
  - number: 4
    distribution: {name: manual}
    kinematics: {name: omni}
    shape: {name: circle, radius: 0.2}
    state: [[5, 5, 0], [6, 5, 0], [5, 6, 0], [6, 6, 0]]
    vel_max: [2, 2]
    behavior: {name: dash, wander: true, range_low: [4, 4, -3.14], range_high: [8, 9, 3.14]}
"""

NOISE = """
world: {height: 40, width: 40, step_time: 0.1, collision_mode: unobstructed}
robot:
  - kinematics: {name: diff, noise: true, alpha: [0.04, 0, 0, 0.09]}
    shape: {name: circle, radius: 0.2}
    state: [5, 5, 0]
    vel_max: [1, 1]
  - kinematics: {name: omni, noise: true, alpha: [0.01, 0.0025]}
    shape: {name: circle, radius: 0.2}
    state: [5, 15, 0]
    vel_max: [1, 1]
    sensors:
      - {name: lidar2d, range_max: 10, angle_range: 1.0, number: 9, noise: true, std: 0.0, angle_std: 0.05}
obstacle:
  - shape: {name: rectangle, length: 0.5, width: 12}
    state: [11, 15, 0.6]
"""


def test_loop_goals_match_cpu(tmp_path):
    env = _make(tmp_path, LOOP)
    genv = env.to_gpu(num_envs=2, device="cpu", dtype=torch.float64)
    seen = _compare(env, genv, 500)
    assert seen["arrive"]
    # every robot has been through its goal list more than once
    assert all(len(o.trajectory) > 400 for o in env.objects)


def test_wander_draws_new_goals_in_range(tmp_path):
    env = _make(tmp_path, WANDER)
    genv = env.to_gpu(num_envs=8, device="cpu", dtype=torch.float64, seed=3)
    first = genv.goals[:, :, 0].clone()
    renewed = torch.zeros(8, 4, dtype=torch.bool)
    for _ in range(300):
        genv.step()
        renewed |= (genv.goals[:, :, 0] != first).any(-1)
        g = genv.goals[:, :, 0]
        assert bool(
            (
                (g[..., 0] >= 4)
                & (g[..., 0] <= 8)
                & (g[..., 1] >= 4)
                & (g[..., 1] <= 9)
            ).all()
        )
    assert bool(renewed.all())  # each robot arrived and was given a new goal
    assert (
        len({tuple(x) for x in genv.goals[:, 0, 0, :2].round(decimals=6).tolist()}) > 1
    )  # worlds differ


def test_motion_and_angle_noise_have_the_cpu_statistics(tmp_path):
    env = _make(tmp_path, NOISE)
    genv = env.to_gpu(num_envs=4000, device="cpu", dtype=torch.float64, seed=1)
    start = genv.state.clone()
    genv.step([[1.0, 0.5, 0.0], [1.0, 0.0, 0.0]])
    moved = genv.state - start
    dt = 0.1
    # diff: sd of the linear speed = sqrt(0.04 * 1 + 0) = 0.2, of the turn rate = sqrt(0.09 * 0.25) = 0.15
    assert abs(float(moved[:, 0, 0].std()) - 0.2 * dt) < 0.1 * 0.2 * dt
    assert abs(float(moved[:, 0, 2].std()) - 0.15 * dt) < 0.1 * 0.15 * dt
    assert abs(float(moved[:, 0, 0].mean()) - 1.0 * dt) < 0.002
    # omni: sd of forward / lateral speed = sqrt(alpha) = 0.1 / 0.05
    assert abs(float(moved[:, 1, 0].std()) - 0.1 * dt) < 0.1 * 0.1 * dt
    assert abs(float(moved[:, 1, 1].std()) - 0.05 * dt) < 0.1 * 0.05 * dt
    # the commanded velocity is what the object reports, as on the CPU
    assert torch.allclose(
        genv.velocity[:, 0, :2],
        torch.tensor([1.0, 0.5], dtype=torch.float64).expand(4000, 2),
    )
    # angle noise: the scans of identical worlds differ where the wall is seen obliquely
    spread = genv.lidar[:, 0].std(0)
    assert float(spread.max()) > 1e-3


SCENE = """
world: {height: 20, width: 20, step_time: 0.1, collision_mode: stop}
robot:
  - number: 3
    distribution: {name: manual}
    kinematics: {name: diff}
    shape: {name: circle, radius: %(r)s}
    state: %(starts)s
    goal: %(goals)s
    vel_max: [1.2, 1.5]
    behavior: {name: dash}
    sensors:
      - {name: lidar2d, range_max: 6, angle_range: 6.28, number: 40}
obstacle:
  - number: 4
    distribution: {name: manual}
    state: %(obs)s
    shape:
      - {name: circle, radius: %(c)s}
      - {name: rectangle, length: %(l)s, width: 0.7}
      - {name: polygon, vertices: %(poly)s}
      - {name: linestring, vertices: %(line)s}
"""


def test_a_different_scene_in_every_world(tmp_path):
    variants = [
        {
            "r": 0.25,
            "starts": "[[2, 2, 0], [2, 10, 0], [2, 17, 0]]",
            "goals": "[[17, 17, 0], [17, 10, 0], [17, 3, 0]]",
            "obs": "[[9, 9, 0], [12, 5, 0.4], [6, 13, 0], [0, 0, 0]]",
            "c": 0.8,
            "l": 2.0,
            "poly": "[[0, 0], [1.5, 0], [1.5, 0.5], [0.5, 0.5], [0.5, 1.5], [0, 1.5]]",
            "line": "[[13, 12], [15, 15], [17, 13]]",
        },
        {
            "r": 0.35,
            "starts": "[[17, 3, 3.1], [3, 3, 1.0], [10, 2, 1.5]]",
            "goals": "[[3, 16, 0], [16, 16, 0], [10, 18, 0]]",
            "obs": "[[10, 10, 0], [5, 9, -0.7], [13, 7, 1.1], [0, 0, 0]]",
            "c": 1.4,
            "l": 3.0,
            "poly": "[[0, 0], [2.0, 0], [2.0, 0.4], [0.4, 0.4], [0.4, 2.0], [0, 2.0]]",
            "line": "[[4, 13], [8, 15], [12, 14]]",
        },
        {
            "r": 0.2,
            "starts": "[[4, 16, -1.0], [10, 17, -1.5], [16, 16, -2.0]]",
            "goals": "[[15, 2, 0], [10, 2, 0], [4, 3, 0]]",
            "obs": "[[7, 8, 0], [13, 11, 1.5], [9, 12, 2.0], [0, 0, 0]]",
            "c": 0.5,
            "l": 1.2,
            "poly": "[[0, 0], [1.0, 0], [1.0, 0.3], [0.3, 0.3], [0.3, 1.0], [0, 1.0]]",
            "line": "[[2, 6], [6, 5], [9, 6.5]]",
        },
    ]
    envs = [
        _make(tmp_path, SCENE % v, name=f"scene{k}.yaml")
        for k, v in enumerate(variants)
    ]
    genv = BatchEnv.from_envs(envs, num_envs=6, device="cpu", dtype=torch.float64)
    assert genv.B == 6
    for _ in range(250):
        genv.step()
        for env in envs:
            env.step()
        for b in range(6):
            env = envs[b % 3]
            for i, o in enumerate(env.objects):
                assert (
                    np.abs(
                        genv.state[b, i, : o.state_dim].numpy() - o.state.ravel()
                    ).max()
                    < 1e-9
                )
                assert bool(genv.collision[b, i]) == bool(o.collision_flag)
                assert bool(genv.arrive[b, i]) == bool(o.arrive_flag)
            for k, i in enumerate(genv.sensor_groups[0]["obj"].tolist()):
                assert (
                    np.abs(
                        genv.lidar[b, k].numpy() - env.objects[i].sensors[0].range_data
                    ).max()
                    < 1e-7
                )
    # the scenes really differ
    assert not torch.allclose(genv.state[0], genv.state[1])
    assert not torch.allclose(genv.lidar[0], genv.lidar[2])


def test_scenes_with_different_objects_are_refused(tmp_path):
    a = _make(tmp_path, MIXED, name="a.yaml")
    b = _make(tmp_path, CROWD, name="b.yaml")
    with pytest.raises(ValueError, match="differs from scene 0"):
        BatchEnv.from_envs([a, b], device="cpu")
