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
            "goal: [8, 8, 0]\n    vel_max: [1.5, 1.0]\n    acce: [2.0, 3.0]\n    behavior: {name: orca}",
        ),
        (  # sfm is defined for diff and omni only
            "goal: [5, 15, 0]\n    vel_max: [2, 0.7]\n    behavior: {name: dash}",
            "goal: [5, 15, 0]\n    vel_max: [2, 0.7]\n    behavior: {name: sfm}",
        ),
        (  # group behaviours other than sfm
            "    state: [14, 5, 0]\n    goal: [3, 5, 0]\n    behavior: {name: dash}",
            "    state: [14, 5, 0]\n    goal: [3, 5, 0]\n    group_behavior: {name: orca}",
        ),
        (  # rvo is defined for diff and omni only
            "goal: [5, 15, 0]\n    vel_max: [2, 0.7]\n    behavior: {name: dash}",
            "goal: [5, 15, 0]\n    vel_max: [2, 0.7]\n    behavior: {name: rvo}",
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


RVO = """
world: {height: 20, width: 20, step_time: 0.1, collision_mode: stop}
robot:
  - number: 6
    distribution: {name: manual}
    kinematics: {name: diff}
    shape: {name: circle, radius: 0.25}
    state: [[3, 3.2, 0.3], [16.5, 3.4, 2.0], [3.4, 16.2, -0.5], [16.1, 16.8, -2.4], [10.3, 2.1, 1.5], [9.6, 17.7, -1.6]]
    goal: [[16, 17, 0], [3.2, 16.6, 0], [16.4, 3.1, 0], [3.3, 3.5, 0], [9.8, 17.5, 0], [10.4, 2.6, 0]]
    vel_max: [1.2, 1.5]
    behavior: {name: rvo, vxmax: 1.2, vymax: 1.2, acce: 1.0, factor: 1.0}
  - number: 3
    distribution: {name: manual}
    kinematics: {name: omni}
    shape: {name: circle, radius: 0.2}
    state: [[2.2, 9.7, 0.4], [17.6, 10.4, 1.0], [6.3, 6.1, 0]]
    goal: [[17.5, 9.2, 0], [2.6, 10.9, 0], [13.7, 13.3, 0]]
    vel_max: [1.0, 1.0]
    behavior: {name: rvo, mode: hrvo, neighbor_threshold: 4.0}
  - kinematics: {name: omni}
    shape: {name: circle, radius: 0.2}
    state: [13.1, 6.4, 0]
    goal: [6.2, 13.9, 0]
    behavior: {name: rvo, mode: vo, target_roles: obstacle}
obstacle:
  - number: 3
    distribution: {name: manual}
    state: [[8.2, 10.7, 0.3], [12.4, 8.9, 0.9], [10.1, 13.2, 0]]
    shape:
      - {name: circle, radius: 0.6}
      - {name: rectangle, length: 1.2, width: 0.7}
      - {name: circle, radius: 0.4}
  - shape: {name: linestring, vertices: [[5.1, 12.2], [7.3, 14.1], [9.2, 14.6]]}
    state: [0, 0, 0]
  - kinematics: {name: omni}
    shape: {name: circle, radius: 0.3}
    state: [14.2, 12.3, 0]
    goal: [5.6, 8.1, 0]
    vel_max: [0.6, 0.6]
    behavior: {name: dash}
"""

PEDESTRIANS = """
world: {height: 16, width: 16, step_time: 0.1, collision_mode: unobstructed}
robot:
  - number: 2
    distribution: {name: manual}
    kinematics: {name: diff}
    shape: {name: circle, radius: 0.3}
    state: [[2.1, 7.6, 0.2], [13.8, 8.3, 3.0]]
    goal: [[14, 8, 0], [2, 8, 0]]
    vel_max: [1.0, 1.0]
    sensors:
      - {name: lidar2d, range_min: 0.0, range_max: 6, angle_range: 6.28, number: 36}
obstacle:
  - number: 7
    distribution: {name: manual}
    kinematics: {name: omni}
    shape: {name: circle, radius: 0.25}
    state: [[%(x)s, 3.3, 0], [11.7, 3.9, 0], [8.2, 12.6, 0], [3.9, 12.1, 0], [12.4, 12.3, 0], [7.7, 5.2, 0], [8.4, 9.9, 0]]
    goal: [[12.2, 12.8, 0], [4.3, 11.6, 0], [7.6, 2.9, 0], [11.8, 4.4, 0], [3.6, 3.7, 0], [8.5, 11.4, 0], [7.9, 3.6, 0]]
    vel_max: [0.8, 0.8]
    behavior: {name: rvo, vxmax: 0.8, vymax: 0.8, acce: 0.6, neighbor_threshold: 5.0}
  - number: 2
    distribution: {name: manual}
    state: [[5.6, 8.4, 0.5], [10.9, 7.3, 0]]
    shape:
      - {name: rectangle, length: 1.0, width: 0.6}
      - {name: circle, radius: 0.5}
  - shape: {name: linestring, vertices: [[6.4, 14.3], [9.8, 14.9]]}
    state: [0, 0, 0]
"""


def _decisions(envs, genv, steps, actions=False, seed=0):
    """Start every step from the CPU state (world ``b`` from ``envs[b]``), step both and count the moving objects
    whose velocity is not the CPU's. A free run cannot be compared this way for long: where a sample coincides
    with the apex of a cone to the last bit (a neighbour moving with the same velocity), the CPU's own choice is
    decided by rounding, and torch rounds the trigonometric functions differently."""
    rng = np.random.default_rng(seed)
    dev = genv.device
    different = total = 0
    for _ in range(steps):
        for b, env in enumerate(envs):
            for i, o in enumerate(env.objects):
                genv.state[b, i, : o.state_dim] = torch.as_tensor(
                    o.state.ravel(), device=dev
                )
                if not o.static:
                    genv.velocity[b, i, : o.vel_shape[0]] = torch.as_tensor(
                        o._velocity.ravel(), device=dev
                    )
                genv.stop[b, i] = bool(o.stop_flag)
                genv.arrive[b, i] = bool(o.arrive_flag)
        act = None
        if actions:
            robots = envs[0].robot_list
            acts = [
                rng.uniform(o.vel_min.ravel(), o.vel_max.ravel()) * 1.3 for o in robots
            ]
            for env in envs:
                env.step(
                    [a.reshape(-1, 1) for a in acts],
                    action_id=[o.id for o in env.robot_list],
                )
            act = np.zeros((len(robots), 3))
            for k, a in enumerate(acts):
                act[k, : len(a)] = a
        else:
            for env in envs:
                env.step()
        genv.step(act)
        for b, env in enumerate(envs):
            vel = genv.velocity[b].double().cpu().numpy()
            for i, o in enumerate(env.objects):
                if not o.static:
                    total += 1
                    gap = np.abs(vel[i, : o.vel_shape[0]] - o._velocity.ravel()).max()
                    different += bool(gap > 1e-9)
    return different, total


def test_rvo_matches_cpu(tmp_path):
    """rvo / hrvo / vo cones, line-string cones, a role filter and the penalty fallback, diff and omni robots,
    each object reading the others as the CPU's object-by-object step leaves them: a free run stays on the CPU
    trajectory (this scene has no rounding tie, see ``_decisions``)."""
    env = _make(tmp_path, RVO)
    genv = env.to_gpu(num_envs=2, device="cpu", dtype=torch.float64)
    seen = _compare(env, genv, 300)
    assert seen["arrive"]
    # the scene is crowded enough for the cones to matter: the robots did not all drive straight
    assert any(
        len({round(float(v[1, 0]), 6) for v in o.trajectory[:150]}) > 20
        for o in env.robot_list[6:9]
    )


@pytest.mark.parametrize("device", _devices())
@pytest.mark.parametrize(
    ("scene", "actions"),
    [("rvo", False), ("pedestrians", False), ("pedestrians", True)],
)
def test_rvo_takes_the_cpu_decisions(tmp_path, device, scene, actions):
    """Also the usual learning set-up: the robots take actions, the pedestrians avoid them and each other."""
    env = _make(tmp_path, RVO if scene == "rvo" else PEDESTRIANS % {"x": 3.6})
    genv = env.to_gpu(num_envs=1, device=device, dtype=torch.float64)
    different, total = _decisions([env], genv, 250, actions=actions)
    assert different <= 0.01 * total, (different, total)


def test_rvo_synchronous_update_decides_from_one_snapshot(tmp_path):
    """``reactive_update="synchronous"``: every object applies the CPU rule to the state at the start of the step."""
    env = _make(tmp_path, RVO)
    for _ in range(70):  # into the crowded part
        env.step()
    genv = env.to_gpu(
        num_envs=2, device="cpu", dtype=torch.float64, reactive_update="synchronous"
    )
    moving = [i for i, o in enumerate(env.objects) if not o.static]
    expected = [env.objects[i].gen_behavior_vel(None).ravel() for i in moving]
    genv.step()
    gaps = [
        np.abs(genv.velocity[1, i, : len(e)].numpy() - e).max()
        for i, e in zip(moving, expected, strict=True)
    ]
    assert sum(g > 1e-9 for g in gaps) <= 1, gaps  # one rounding tie at most
    # and it is not the object-by-object update
    seq = env.to_gpu(num_envs=1, device="cpu", dtype=torch.float64)
    seq.step()
    assert not torch.allclose(seq.velocity[0], genv.velocity[0])
    with pytest.raises(ValueError, match="reactive_update"):
        env.to_gpu(num_envs=1, device="cpu", reactive_update="jacobi")


def test_rvo_in_a_different_scene_per_world(tmp_path):
    envs = [
        _make(tmp_path, PEDESTRIANS % {"x": x}, name=f"ped{k}.yaml")
        for k, x in enumerate((3.6, 4.4, 2.9))
    ]
    genv = BatchEnv.from_envs(envs, device="cpu", dtype=torch.float64)
    different, total = _decisions(envs, genv, 150)
    assert different <= 0.01 * total, (different, total)
    assert not torch.allclose(genv.state[0], genv.state[1])


def test_rvo_float32_on_the_device(tmp_path):
    """float32 picks another sample now and then, so it is checked by what the pedestrians achieve."""
    env = _make(tmp_path, PEDESTRIANS % {"x": 3.6})
    device = _devices()[-1]
    genv = env.to_gpu(num_envs=64, device=device, reactive_update="synchronous")
    ped = [
        i for i, o in enumerate(env.objects) if o.role == "obstacle" and not o.static
    ]
    start = genv.state[:, ped, :2].clone()
    for _ in range(400):
        genv.step()
    goal = torch.as_tensor(
        np.array([env.objects[i].goal.ravel()[:2] for i in ped]),
        device=device,
        dtype=genv.dtype,
    )
    left = (genv.state[:, ped, :2] - goal).norm(dim=-1)
    assert float((left < 0.3).float().mean()) > 0.8
    assert float((genv.state[:, ped, :2] - start).norm(dim=-1).min()) > 1.0


def test_place_resets_any_objects_of_any_world(tmp_path):
    """Episode resets: other robots in every world, their scans cast again, everything else untouched."""
    text = CROWD.replace("    behavior: {name: dash}\n", "    unobstructed: true\n")
    env = _make(tmp_path, text)
    genv = env.to_gpu(num_envs=3, device="cpu", dtype=torch.float64)
    genv.status = False
    for _ in range(5):
        genv.step(np.full((12, 3), 0.3))
    before, flags = genv.lidar.clone(), genv.collision.clone()
    mask = torch.zeros(3, genv.n_obj, dtype=torch.bool)
    mask[0, [1, 4]] = True
    mask[2, 7] = True
    new = genv.state[..., :3].clone()
    new[0, 1] = torch.tensor([6.0, 6.5, 1.0])
    new[0, 4] = torch.tensor([13.0, 9.0, -2.0])
    new[2, 7] = torch.tensor([9.0, 11.5, 0.4])
    goal = torch.zeros(3, genv.n_obj, 3)
    goal[2, 7] = torch.tensor([1.0, 2.0, 0.0])
    genv.place(mask, new, goal)
    assert torch.equal(genv.state[..., :3][mask], new[mask])
    assert not genv.velocity[mask].any()
    assert torch.equal(genv.goals[2, 7, 0], goal[2, 7])
    assert torch.equal(
        genv.collision, flags
    )  # status is off: the flags keep their values
    # the scans of the placed robots are the CPU's at the new pose; the other scans did not change
    untouched = ~mask[:, genv.sensor_groups[0]["obj"]]
    assert torch.equal(genv.lidar[untouched], before[untouched])
    for b, i in ((0, 1), (0, 4), (2, 7)):
        robot = env.robot_list[i]
        robot.set_state(new[b, i].tolist())
        robot.sensors[0]._cast_alone(robot.state)
        assert (
            np.abs(genv.lidar[b, i].numpy() - robot.sensors[0].range_data).max() < 1e-7
        )
    # a placed object that others can see makes every sensor look again
    seen = torch.zeros(3, genv.n_obj, dtype=torch.bool)
    seen[1, 12] = True  # the first obstacle
    moved = genv.state[..., :3].clone()
    moved[1, 12, :2] = genv.state[1, 0, :2] + torch.tensor([1.0, 0.0])
    scan = genv.lidar[1, 0].clone()
    genv.place(seen, moved)
    assert not torch.equal(genv.lidar[1, 0], scan)
    assert torch.equal(
        genv.lidar[0],
        before[0].clone().index_put((torch.tensor([1, 4]),), genv.lidar[0, [1, 4]]),
    )


SFM = """
world: {height: 20, width: 20, step_time: 0.1, collision_mode: unobstructed}
robot:
  - number: 5
    distribution: {name: manual}
    kinematics: {name: omni}
    shape: {name: circle, radius: 0.25}
    state: [[3, 3.2, 0.3], [16.5, 3.4, 2.0], [3.4, 16.2, -0.5], [16.1, 16.8, -2.4], [10.3, 2.1, 1.5]]
    goal: [[16, 17, 0], [3.2, 16.6, 0], [16.4, 3.1, 0], [3.3, 3.5, 0], [9.8, 17.5, 0]]
    vel_max: [1.2, 1.2]
    behavior: {name: sfm, vmax: 1.2, neighbor_threshold: 6.0, safety_radius: 0.2}
  - number: 4
    distribution: {name: manual}
    kinematics: {name: diff}
    shape: {name: circle, radius: 0.2}
    state: [[2.2, 9.7, 0.4], [17.6, 10.4, 3.0], [6.3, 6.1, 0.7], [13.1, 6.4, 2.2]]
    goal: [[17.5, 9.2, 0], [2.6, 10.9, 0], [13.7, 13.3, 0], [6.2, 13.9, 0]]
    vel_max: [1.0, 2.0]
    acce: [3.0, 6.0]
    behavior: {name: sfm, vmax: 1.0, target_roles: obstacle, relaxation_time: 0.4, force_factor_social: 3.0}
obstacle:
  - number: 3
    distribution: {name: manual}
    state: [[8.2, 10.7, 0.3], [12.4, 8.9, 0.9], [10.1, 13.2, 0]]
    shape:
      - {name: circle, radius: 0.6}
      - {name: rectangle, length: 1.2, width: 0.7}
      - {name: circle, radius: 0.4}
  - shape: {name: linestring, vertices: [[5.1, 12.2], [7.3, 14.1], [9.2, 14.6]]}
    state: [0, 0, 0]
  - shape: {name: linestring, vertices: [[11.5, 4.5], [14.5, 5.2]]}
    state: [0, 0, 0]
  - kinematics: {name: omni}
    shape: {name: circle, radius: 0.3}
    state: [14.2, 12.3, 0]
    goal: [5.6, 8.1, 0]
    vel_max: [0.6, 0.6]
    behavior: {name: dash}
"""

SFM_GROUPS = """
world: {height: 20, width: 20, step_time: 0.1, collision_mode: unobstructed}
robot:
  - kinematics: {name: diff}
    shape: {name: circle, radius: 0.3}
    state: [2.5, 10.3, 0]
    goal: [17.5, 9.6, 0]
    vel_max: [1.0, 1.5]
    behavior: {name: dash}
obstacle:
  - number: 8
    distribution: {name: manual}
    kinematics: {name: omni}
    shape: {name: circle, radius: 0.25}
    state: [[4.1, 4.2, 0], [4.9, 4.6, 0], [4.4, 5.3, 0], [15.8, 15.1, 0], [15.2, 15.9, 0], [16.3, 4.4, 0], [3.6, 15.7, 0], [10.2, 17.1, 0]]
    goal: [[15.5, 15.2, 0], [15.9, 14.6, 0], [14.9, 15.8, 0], [4.4, 4.9, 0], [4.9, 4.1, 0], [3.9, 15.2, 0], [16.1, 4.8, 0], [10.4, 2.6, 0]]
    vel_max: [1.3, 1.3]
    group_behavior: {name: sfm, vmax: 1.1, neighbor_threshold: 8.0, social_groups: [[0, 1, 2], [3, 4]], target_roles: all, force_factor_gaze: 2.0}
  - number: 4
    distribution: {name: manual}
    kinematics: {name: diff}
    shape: {name: circle, radius: 0.2}
    state: [[9.1, 3.3, 1.5], [10.6, 3.1, 1.6], [8.7, 16.2, -1.5], [11.4, 16.6, -1.4]]
    goal: [[9.4, 16.5, 0], [10.9, 16.8, 0], [9.2, 3.4, 0], [11.1, 3.2, 0]]
    vel_max: [1.0, 2.0]
    group_behavior: {name: sfm, vmax: 0.9, social_groups: [[0, 1]], group_repulsion_threshold: 0.9}
  - number: 2
    distribution: {name: manual}
    state: [[8.2, 10.7, 0.3], [12.4, 8.9, 0.9]]
    shape:
      - {name: circle, radius: 0.6}
      - {name: rectangle, length: 1.2, width: 0.7}
  - shape: {name: linestring, vertices: [[5.1, 12.2], [7.3, 14.1], [9.2, 14.6]]}
    state: [0, 0, 0]
"""


@pytest.mark.parametrize("device", _devices())
@pytest.mark.parametrize("scene", ["objects", "groups"])
def test_sfm_takes_the_cpu_decisions(tmp_path, device, scene):
    """``behavior: sfm`` (each object at its turn) and ``group_behavior: sfm`` (all members from the start of the
    step, with coherence, repulsion and gaze forces of the social groups), diff and omni, role filters, walls.

    Compared step by step from the CPU state: towards a neighbour straight ahead and at relative rest (every
    pair at the first step) the CPU's sideways force points to the side its rounding error picks, so a free
    run can leave the CPU trajectory there."""
    env = _make(tmp_path, SFM if scene == "objects" else SFM_GROUPS)
    genv = env.to_gpu(num_envs=1, device=device, dtype=torch.float64)
    assert len(genv.sfm_groups) == (0 if scene == "objects" else 2)
    different, total = _decisions([env], genv, 250)
    assert different <= 0.01 * total, (different, total)


@pytest.mark.parametrize("scene", ["objects", "groups"])
def test_sfm_free_run_stays_with_the_cpu(tmp_path, scene):
    env = _make(tmp_path, SFM if scene == "objects" else SFM_GROUPS)
    genv = env.to_gpu(num_envs=2, device="cpu", dtype=torch.float64)
    for _ in range(200):
        env.step()
        genv.step()
    for i, o in enumerate(env.objects):
        assert np.abs(genv.state[1, i, :2].numpy() - o.state.ravel()[:2]).max() < 0.2, (
            o.name
        )
    moved = [
        np.linalg.norm(o.state.ravel()[:2] - np.asarray(o.trajectory[0]).ravel()[:2])
        for o in env.objects
        if not o.static
    ]
    assert (
        np.median(moved) > 5.0
    )  # the crowd did walk (a few members stay behind the wall, as on the CPU)


def test_a_group_member_under_an_action_follows_the_action(tmp_path):
    env = _make(tmp_path, SFM_GROUPS)
    genv = env.to_gpu(num_envs=1, device="cpu", dtype=torch.float64)
    member = env.objects[3]
    act = np.array([[0.4], [-0.2]])
    for _ in range(5):
        env.step([act], action_id=[member.id])
        genv.step(act.reshape(1, 2), action_index=[3])
    assert np.abs(genv.velocity[0, 3, :2].numpy() - act.ravel()).max() < 1e-12
    assert np.abs(genv.state[0, 3, :2].numpy() - member.state.ravel()[:2]).max() < 1e-9


def test_sfm_parameters_are_checked_like_on_the_cpu(tmp_path):
    env = _make(
        tmp_path, SFM.replace("safety_radius: 0.2}", "safety_radius: 0.2, gamma: 0.0}")
    )
    with pytest.raises(ValueError, match="gamma"):
        env.to_gpu(num_envs=1, device="cpu")


def test_sfm_float32_on_the_device(tmp_path):
    """float32 worlds get as many members to their goals as the CPU does, and identical worlds stay identical."""
    env = _make(tmp_path, SFM_GROUPS)
    device = _devices()[-1]
    genv = env.to_gpu(num_envs=32, device=device)
    members = torch.cat([g["members"] for g in genv.sfm_groups]).tolist()
    goal = np.array([env.objects[i].goal.ravel()[:2] for i in members])
    for _ in range(450):
        env.step()
        genv.step()
    cpu_left = np.linalg.norm(
        np.array([env.objects[i].state.ravel()[:2] for i in members]) - goal, axis=1
    )
    left = (
        genv.state[:, members, :2]
        - torch.as_tensor(goal, device=device, dtype=genv.dtype)
    ).norm(dim=-1)
    arrived, cpu_arrived = (left < 0.5).float().mean(), (cpu_left < 0.5).mean()
    assert cpu_arrived > 0.5
    assert abs(float(arrived) - cpu_arrived) <= 0.2, (float(arrived), cpu_arrived)
    assert torch.allclose(genv.state[0], genv.state[-1], atol=1e-3)


ORCA = """
world: {height: 20, width: 20, step_time: 0.1, collision_mode: unobstructed}
robot:
  - kinematics: {name: diff}
    shape: {name: circle, radius: 0.3}
    state: [2.5, 10.3, 0.4]
    goal: [17.5, 9.6, 0]
    vel_max: [1.0, 1.5]
    behavior: {name: dash}
    sensors:
      - {name: lidar2d, range_min: 0.0, range_max: 6, angle_range: 6.28, number: 36}
obstacle:
  - number: 8
    distribution: {name: manual}
    kinematics: {name: omni}
    shape: {name: circle, radius: 0.25}
    state: [[4.1, 4.2, 0], [4.9, 16.1, 0], [15.4, 5.3, 0], [15.8, 15.1, 0], [10.2, 3.1, 0], [16.3, 10.4, 0], [3.6, 12.7, 0], [10.2, 17.1, 0]]
    goal: [[15.5, 15.2, 0], [15.9, 4.6, 0], [4.9, 15.8, 0], [4.4, 4.9, 0], [10.4, 16.9, 0], [3.9, 9.2, 0], [16.1, 8.8, 0], [10.4, 2.6, 0]]
    vel_max: [1.3, 1.3]
    group_behavior: {name: orca, neighborDist: 8.0, maxNeighbors: 8, timeHorizon: 5.0, timeHorizonObst: 3.0, safe_radius: 0.1}
  - number: 2
    distribution: {name: manual}
    state: [[8.2, 10.7, 0.3], [12.4, 8.9, 0.9]]
    shape:
      - {name: circle, radius: 0.6}
      - {name: rectangle, length: 1.2, width: 0.7}
  - shape: {name: linestring, vertices: [[5.1, 12.2], [7.3, 14.1], [9.2, 14.6]]}
    state: [0, 0, 0]
"""

KEEP_AWAY = """
world: {height: 14, width: 14, step_time: 0.1, collision_mode: unobstructed}
robot:
  - number: 4
    distribution: {name: manual}
    kinematics: {name: omni}
    shape: {name: circle, radius: 0.2}
    state: [[3.1, 3.4, 0], [10.6, 3.2, 0.5], [3.3, 10.8, -0.4], [10.9, 10.3, 1.0]]
    goal: [[10.5, 10.6, 0], [3.4, 10.7, 0], [10.8, 3.3, 0], [3.2, 3.5, 0]]
    vel_max: [1.0, 1.0]
    behavior: {name: gpu_test_keep_away, gain: 0.8}
obstacle:
  - shape: {name: circle, radius: 0.7}
    state: [7.2, 6.8, 0]
"""


def _trajectory(make, steps):
    env = make()
    out = []
    for _ in range(steps):
        env.step()
        out.append(np.concatenate([o.state.ravel()[:3] for o in env.objects]))
    return np.array(out)


def _follows(make, steps, device, tol=1e-9):
    """A world whose unported behaviour is computed by its own CPU environment, against a CPU run of the scene."""
    alone = _trajectory(make, steps)
    genv = BatchEnv.from_envs(
        [make(), make()], cpu_behaviors=True, device=device, dtype=torch.float64
    )
    for t in range(steps):
        genv.step()
        for b in range(2):
            gap = np.abs(genv.state[b, :, :3].cpu().numpy().ravel() - alone[t])
            gap[2::3] = np.abs((gap[2::3] + np.pi) % (2 * np.pi) - np.pi)
            assert gap.max() < tol, (t, b, gap.max())
    return genv, alone


@pytest.mark.parametrize("device", _devices())
def test_orca_runs_on_the_cpu_of_every_world(tmp_path, device):
    """``group_behavior: orca`` has no tensor version (it runs pyrvo); with ``cpu_behaviors`` each world asks its
    own CPU environment for the crowd's velocities and stays on the CPU trajectory."""
    pytest.importorskip("pyrvo")
    path = tmp_path / "orca.yaml"
    path.write_text(ORCA)

    def make():
        return irsim.make(
            str(path), display=False, save_ani=False, log_level="CRITICAL"
        )

    with pytest.raises(NotImplementedError, match="cpu_behaviors=True"):
        make().to_gpu(num_envs=1, device="cpu")
    genv, alone = _follows(make, 250, device)
    assert len(genv.cpu_groups) == 1
    assert np.abs(alone[-1] - alone[0]).max() > 5.0  # the crowd crossed the scene
    # the robot's scan is cast on the device as usual
    assert genv.lidar.shape == (2, 1, 36)


def test_a_user_behaviour_runs_on_the_cpu_of_every_world(tmp_path):
    """A behaviour registered by the user is unknown to the backend; it is called on the CPU object at the
    object's turn in the step, so it reads the others as the CPU step leaves them."""
    from irsim.lib import register_behavior
    from irsim.lib.behavior.behavior_registry import behaviors_map

    if ("omni", "gpu_test_keep_away") not in behaviors_map:

        @register_behavior("omni", "gpu_test_keep_away")
        def keep_away(ego_object, external_objects, gain=1.0, **kwargs):
            """Head for the goal, pushed away from the nearest other object."""
            pos = ego_object.state[:2, 0]
            to_goal = ego_object.goal[:2, 0] - pos
            near = min(
                external_objects, key=lambda o: np.linalg.norm(o.state[:2, 0] - pos)
            )
            away = pos - near.state[:2, 0]
            v = to_goal / max(np.linalg.norm(to_goal), 1e-9) + gain * away / max(
                np.linalg.norm(away) ** 2, 1e-9
            )
            return v.reshape(2, 1)

    path = tmp_path / "keep_away.yaml"
    path.write_text(KEEP_AWAY)

    def make():
        return irsim.make(
            str(path), display=False, save_ani=False, log_level="CRITICAL"
        )

    genv, alone = _follows(make, 120, "cpu")
    assert genv.reactive_kind[:4].tolist() == [2, 2, 2, 2]
    assert np.abs(alone[-1] - alone[0]).max() > 3.0
    # one CPU environment per world is required: the behaviours keep their own state
    with pytest.raises(ValueError, match="one CPU environment per world"):
        BatchEnv.from_envs([make()], num_envs=3, cpu_behaviors=True, device="cpu")


DOPPLER = """
world: {height: 16, width: 16, step_time: 0.1, collision_mode: unobstructed}
robot:
  - kinematics: {name: diff}
    shape: {name: circle, radius: 0.3}
    state: [2.5, 8.3, 0.1]
    goal: [13.5, 7.6, 0]
    vel_max: [1.0, 1.5]
    behavior: {name: dash}
    sensors:
      - {name: lidar2d, range_min: 0.2, range_max: 7, angle_range: 6.28, number: 60, has_velocity: true}
  - kinematics: {name: omni}
    shape: {name: circle, radius: 0.3}
    state: [8.1, 2.4, 1.0]
    goal: [7.6, 13.5, 0]
    vel_max: [1.0, 1.0]
    behavior: {name: dash}
    sensors:
      - {name: fmcw_lidar2d, range_min: 0.2, range_max: 7, angle_range: 6.28, number: 48}
  - kinematics: {name: diff}
    shape: {name: rectangle, length: 0.8, width: 0.5}
    state: [13.4, 12.6, -2.4]
    goal: [3.1, 3.3, 0]
    vel_max: [1.0, 1.5]
    behavior: {name: dash}
    sensors:
      - {name: fmcw_lidar2d, range_min: 0.2, range_max: 7, angle_range: 3.14, number: 30, motion_compensate: true, offset: [0.2, 0, 0]}
obstacle:
  - number: 3
    distribution: {name: manual}
    kinematics: {name: omni}
    shape: {name: circle, radius: 0.4}
    state: [[5.2, 11.1, 0], [11.3, 4.2, 0], [7.9, 7.6, 0]]
    goal: [[11.8, 3.9, 0], [4.6, 11.7, 0], [12.2, 12.1, 0]]
    vel_max: [0.8, 0.8]
    behavior: {name: dash}
  - kinematics: {name: diff}
    shape: {name: rectangle, length: 1.0, width: 0.6}
    state: [3.6, 4.4, 0.8]
    goal: [12.6, 10.9, 0]
    vel_max: [0.7, 1.0]
    behavior: {name: dash}
  - number: 2
    distribution: {name: manual}
    state: [[6.1, 5.3, 0.3], [10.4, 9.8, 0.9]]
    shape:
      - {name: circle, radius: 0.6}
      - {name: rectangle, length: 1.2, width: 0.7}
  - shape: {name: linestring, vertices: [[4.1, 13.2], [8.3, 14.4]]}
    state: [0, 0, 0]
"""


@pytest.mark.parametrize("device", _devices())
def test_lidar_velocity_and_doppler_match_cpu(tmp_path, device):
    """``lidar2d`` with ``has_velocity`` (velocity of the object every beam ends on) and ``fmcw_lidar2d`` (that
    velocity along the beam, relative to the sensor or motion-compensated), among moving and static objects."""
    env = _make(tmp_path, DOPPLER)
    genv = env.to_gpu(num_envs=2, device=device, dtype=torch.float64)
    kinds = [
        (g["kind"], g["has_velocity"], g["motion_compensate"])
        for g in genv.sensor_groups
    ]
    assert sorted(kinds) == [
        ("fmcw_lidar2d", False, False),
        ("fmcw_lidar2d", False, True),
        ("lidar2d", True, False),
    ]
    moving_returns = 0
    for _ in range(150):
        env.step()
        genv.step()
        for g in genv.sensor_groups:
            sensor = env.objects[int(g["obj"][0])].sensors[g["pos"][0]]
            assert (
                np.abs(g["ranges"][1, 0].cpu().numpy() - sensor.range_data).max() < 1e-7
            )
            assert (g["valid"][1, 0].cpu().numpy() == sensor.valid).all()
            if g["has_velocity"]:
                got = g["velocity"][1, 0].cpu().numpy()
                assert np.abs(got - sensor.velocity.T).max() < 1e-9
                moving_returns += int((np.abs(got).sum(-1) > 0).sum())
            else:
                got = g["radial_velocity"][1, 0].cpu().numpy()
                assert np.abs(got - sensor.radial_velocity).max() < 1e-9
                moving_returns += int((np.abs(got) > 0).sum())
    assert moving_returns > 2000  # beams did end on moving objects
    assert genv.lidar_velocity.shape == (2, 1, 60, 2)
    assert [tuple(v.shape) for v in genv.radial_velocity] == [(2, 1, 48), (2, 1, 30)]
    # written back for rendering
    probe = _make(tmp_path, DOPPLER, name="probe.yaml")
    genv.sync_to(probe, 0)
    for o, ref in zip(probe.robot_list, env.robot_list, strict=True):
        if o.sensors[0].sensor_type == "fmcw_lidar2d":
            assert (
                np.abs(
                    o.sensors[0].radial_velocity - ref.sensors[0].radial_velocity
                ).max()
                < 1e-9
            )
        else:
            assert np.abs(o.sensors[0].velocity - ref.sensors[0].velocity).max() < 1e-9


def test_doppler_noise_is_drawn_on_the_device(tmp_path):
    text = DOPPLER.replace("number: 48}", "number: 48, velocity_noise_std: 0.05}")
    env = _make(tmp_path, text)
    genv = env.to_gpu(num_envs=64, device="cpu", dtype=torch.float64, seed=3)
    clean = _make(tmp_path, DOPPLER, name="clean.yaml").to_gpu(
        num_envs=1, device="cpu", dtype=torch.float64
    )
    for _ in range(40):
        genv.step()
        clean.step()
    noisy = next(g for g in genv.sensor_groups if g["velocity_std"] > 0)
    exact = next(
        g
        for g in clean.sensor_groups
        if g["kind"] == "fmcw_lidar2d" and not g["motion_compensate"]
    )
    valid = noisy["valid"][:, 0]
    error = (noisy["radial_velocity"][:, 0] - exact["radial_velocity"][0, 0])[valid]
    assert abs(float(error.std()) - 0.05) < 0.01
    assert abs(float(error.mean())) < 0.01
    assert not noisy["radial_velocity"][:, 0][~valid].any()


GRID_MAP = """
world: {height: 20, width: 20, step_time: 0.1, collision_mode: %(mode)s, obstacle_map: {name: perlin, resolution: %(reso)s, seed: %(seed)s}}
robot:
  - number: 6
    distribution: {name: manual}
    kinematics: {name: diff}
    shape: {name: circle, radius: 0.2}
    state: [[1.13, 1.27, 0.3], [2.31, 1.19, 0.2], [1.17, 2.43, 0.5], [3.19, 1.61, 1.0], [1.53, 3.37, 0.1], [2.71, 2.83, 0.7]]
    goal: [[18, 18, 0], [17, 3, 0], [3, 17, 0], [15, 15, 0], [10, 10, 0], [12, 6, 0]]
    vel_max: [1.5, 1.5]
    sensors:
      - {name: lidar2d, range_min: 0, range_max: 6, angle_range: 6.28, number: 72}
  - kinematics: {name: omni}
    shape: {name: rectangle, length: 0.7, width: 0.4}
    state: [2.07, 2.11, 0.4]
    goal: [16, 16, 0]
    vel_max: [1.2, 1.2]
    sensors:
      - {name: fmcw_lidar2d, range_min: 0.1, range_max: 5, angle_range: 3.14, number: 31}
obstacle:
  - shape: {name: circle, radius: 0.5}
    state: [4.03, 4.11, 0]
  - kinematics: {name: omni}
    shape: {name: circle, radius: 0.3}
    state: [3.52, 2.37, 0]
    goal: [9.3, 9.1, 0]
    vel_max: [0.8, 0.8]
    behavior: {name: dash}
"""


def _map_env(tmp_path, mode="stop", reso=0.2, seed=3, name="map.yaml", place_seed=1):
    """A world with a Perlin grid map; the robots are put on free cells with some room around them."""
    env = _make(
        tmp_path, GRID_MAP % {"mode": mode, "reso": reso, "seed": seed}, name=name
    )
    grid = next(o for o in env.objects if o.shape == "map")
    occupied = np.asarray(grid.grid_map) > 50
    room = ~occupied
    reach = int(np.ceil(0.6 / reso))
    for di in range(-reach, reach + 1):
        for dj in range(-reach, reach + 1):
            if di * di + dj * dj <= reach * reach:
                room &= ~np.roll(occupied, (di, dj), axis=(0, 1))
    room[:reach], room[-reach:], room[:, :reach], room[:, -reach:] = (
        False,
        False,
        False,
        False,
    )
    cells = np.argwhere(room)
    assert len(cells) > 20
    rng = np.random.default_rng(place_seed)
    for robot in env.robot_list:
        c = cells[rng.integers(len(cells))]
        robot.set_state(
            [
                float((c[0] + 0.37) * reso),
                float((c[1] + 0.61) * reso),
                float(rng.uniform(-3, 3)),
            ]
        )
    return env, occupied


def _drive_on_map(worlds, genv, reso, steps, seed=2):
    """``worlds``: ``{world index: (CPU environment, occupied cells)}``. Random actions push the robots into the
    walls; states, flags and the scans of the sensors that stand on a free cell are compared. Inside an
    occupied cell the CPU's map geometry has seams between cells (boxes that do not meet to the last bit),
    which a sensor placed there sees and the grid walk does not."""
    first = next(iter(worlds.values()))[0]
    robots = first.robot_list
    rng = np.random.default_rng(seed)
    beams = collisions = 0
    for _ in range(steps):
        acts = [
            rng.uniform(o.vel_min.ravel(), o.vel_max.ravel()) * 0.5
            + np.array([0.6] + [0.0] * (o.vel_shape[0] - 1))
            for o in robots
        ]
        padded = np.zeros((len(robots), 3))
        for k, a in enumerate(acts):
            padded[k, : len(a)] = a
        genv.step(padded)
        for b, (env, occupied) in worlds.items():
            env.step(
                [a.reshape(-1, 1) for a in acts],
                action_id=[o.id for o in env.robot_list],
            )
            objs = list(env.objects)
            for i, o in enumerate(objs):
                gap = np.abs(
                    genv.state[b, i, : o.state_dim].cpu().numpy() - o.state.ravel()
                )
                assert gap.max() < 1e-9, o.name
                assert bool(genv.collision[b, i]) == bool(o.collision_flag), o.name
                assert bool(genv.stop[b, i]) == bool(o.stop_flag), o.name
                collisions += bool(o.collision_flag)
            for g in genv.sensor_groups:
                for k, (i, pos) in enumerate(
                    zip(g["obj"].tolist(), g["pos"], strict=True)
                ):
                    sensor = objs[i].sensors[pos]
                    ci = int(np.floor(sensor.lidar_origin[0, 0] / reso))
                    cj = int(np.floor(sensor.lidar_origin[1, 0] / reso))
                    inside = 0 <= ci < occupied.shape[0] and 0 <= cj < occupied.shape[1]
                    if inside and occupied[ci, cj]:
                        continue
                    assert (
                        np.abs(
                            g["ranges"][b, k].cpu().numpy() - sensor.range_data
                        ).max()
                        < 1e-7
                    )
                    beams += sensor.number
                    if g["kind"] == "fmcw_lidar2d":
                        assert (
                            np.abs(
                                g["radial_velocity"][b, k].cpu().numpy()
                                - sensor.radial_velocity
                            ).max()
                            < 1e-9
                        )
    return beams, collisions


@pytest.mark.parametrize("device", _devices())
@pytest.mark.parametrize(("mode", "reso"), [("stop", 0.2), ("unobstructed", 0.25)])
def test_grid_map_matches_cpu(tmp_path, device, mode, reso):
    """World ``obstacle_map``: LiDAR against the occupancy grid and the map's collision rule, with other
    objects in the scene and robots that run into the walls."""
    env, occupied = _map_env(tmp_path, mode, reso)
    genv = env.to_gpu(num_envs=2, device=device, dtype=torch.float64)
    assert genv.map is not None
    assert int(genv.is_map.sum()) == 1
    beams, collisions = _drive_on_map({1: (env, occupied)}, genv, reso, 70)
    assert beams > 20000
    assert collisions > 100


def test_a_different_grid_map_in_every_world(tmp_path):
    made = [
        _map_env(
            tmp_path, "stop", 0.25, seed=seed, name=f"map{seed}.yaml", place_seed=seed
        )
        for seed in (3, 5)
    ]
    genv = BatchEnv.from_envs([m[0] for m in made], device="cpu", dtype=torch.float64)
    assert not torch.equal(genv.map["grid"][0], genv.map["grid"][1])
    beams, _ = _drive_on_map(dict(enumerate(made)), genv, 0.25, 40)
    assert beams > 15000
    # another grid size is another structure
    other, _ = _map_env(tmp_path, "stop", 0.2, name="other.yaml")
    with pytest.raises(ValueError, match="grid map"):
        BatchEnv.from_envs([made[0][0], other], device="cpu")
