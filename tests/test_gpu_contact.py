"""Contact mode of BatchEnv (``collision_mode: contact`` on a torch device) must follow the CPU contact mode.

Each case builds a scenario with the CPU IR-SIM, copies it with ``env.to_gpu`` and steps both side by side,
comparing states, velocities, drive velocities, the contact readings of every object and the contact pairs.

The CPU takes contact pairs of equal rank in the order of its spatial index, the device in the order of
``irsim.gpu.contact.pair_key``; ``_gpu_pair_order`` gives the CPU environment that second order, so that the
comparison is one of the solver and not of the order of ties.
"""

import numpy as np
import pytest

torch = pytest.importorskip("torch")

import irsim  # noqa: E402
from irsim.gpu import BatchEnv  # noqa: E402
from irsim.gpu.contact import pair_key  # noqa: E402

PUSH = """
world: {{height: 10, width: 10, step_time: 0.1, collision_mode: contact}}
robot:
  - kinematics: {{name: diff}}
    shape: {{name: circle, radius: 0.3}}
    state: [2, 5, 0]
    vel_max: [1.0, 1.0]
    mass: {robot}
obstacle:
  - shape: {{name: rectangle, length: 0.8, width: 0.8}}
    state: [4, 5.2, 0]
    mass: {box}
  - shape: {{name: rectangle, length: 0.4, width: 6}}
    state: [8, 5, 0]
"""

# three kinematics, pushable boxes of several masses, a pushable disc, an immovable pillar, a non-convex pushable
# body and a line-string border; restitution and drive lag set by the test
BOXES = """
world: {{height: 12, width: 12, step_time: 0.1, collision_mode: contact, restitution: {rest}, drive_tau: {tau}}}
robot:
  - kinematics: {{name: diff}}
    shape: {{name: rectangle, length: 0.8, width: 0.8}}
    state: [2, 2, 0.5]
    vel_max: [1.0, 2.0]
    mass: 4.0
    sensors:
      - {{name: lidar2d, range_min: 0, range_max: 5, angle_range: 3.14, number: 40}}
      - {{name: contact2d}}
  - kinematics: {{name: omni}}
    shape: {{name: circle, radius: 0.35}}
    state: [9, 3, 0]
    vel_max: [1.0, 1.0]
    mass: 2.0
  - kinematics: {{name: acker}}
    shape: {{name: rectangle, length: 1.2, width: 0.6, wheelbase: 0.8}}
    state: [2, 9, -0.6, 0]
    vel_max: [1.2, 0.6]
    mass: 3.0
obstacle:
  - number: 4
    distribution: {{name: manual}}
    shape: {{name: rectangle, length: 0.8, width: 0.8}}
    state: [[4, 4, 0], [7, 3, 0.4], [5, 8, 0], [9, 9, 1.0]]
    mass: [0.3, 1.0, 2.0, 0.5]
  - shape: {{name: circle, radius: 0.6}}
    state: [7, 6.5, 0]
    mass: 1.0
  - shape: {{name: circle, radius: 0.6}}
    state: [5, 2.5, 0]
  - shape: {{name: polygon, vertices: [[0, 0], [1.2, 0], [1.2, 0.4], [0.4, 0.4], [0.4, 1.2], [0, 1.2]]}}
    state: [6, 5, 0.3]
    mass: 0.8
  - shape: {{name: linestring, vertices: [[0.5, 0.5], [11.5, 0.5], [11.5, 11.5], [0.5, 11.5], [0.5, 0.5]]}}
    state: [0, 0, 0]
"""


def _crowd(n, shape, pushable=0, seed=0, side=8.0):
    """``n`` robots that drive to the centre of a walled square, with static boxes and pushable discs."""
    rng = np.random.default_rng(seed)
    points = []
    while len(points) < n + 3 + pushable:
        p = rng.uniform(1.0, side - 1.0, 2)
        if all(np.hypot(*(p - q)) > 1.0 for q in points):
            points.append(p)
    if shape == "circle":
        body = "{name: circle, radius: 0.3}"
    else:
        angles = np.arange(8) * np.pi / 4 + np.pi / 8
        body = f"{{name: polygon, vertices: {[[round(float(0.3 * np.cos(a)), 6), round(float(0.3 * np.sin(a)), 6)] for a in angles]}}}"
    lo, hi = 0.2, side - 0.2
    text = f"""
world: {{height: {side}, width: {side}, step_time: 0.1, collision_mode: contact}}
robot:
  - number: {n}
    distribution: {{name: manual}}
    kinematics: {{name: diff}}
    shape: {body}
    state: {[[float(p[0]), float(p[1]), float(rng.uniform(-3.1, 3.1))] for p in points[:n]]}
    goal: {[[side / 2, side / 2, 0.0]] * n}
    vel_max: [1.0, 1.5]
    behavior: {{name: dash}}
obstacle:
  - shape: {{name: linestring, vertices: [[{lo}, {lo}], [{hi}, {lo}], [{hi}, {hi}], [{lo}, {hi}], [{lo}, {lo}]]}}
    state: [0, 0, 0]
  - number: 3
    distribution: {{name: manual}}
    shape: {{name: rectangle, length: 0.9, width: 0.6}}
    state: {[[float(p[0]), float(p[1]), float(rng.uniform(0, 1.5))] for p in points[n : n + 3]]}
"""
    if pushable:
        text += f"""  - number: {pushable}
    distribution: {{name: manual}}
    shape: {{name: circle, radius: 0.35}}
    state: {[[float(p[0]), float(p[1]), 0.0] for p in points[n + 3 :]]}
    mass: 0.6
"""
    return text


def _make(tmp_path, text, name="world.yaml"):
    path = tmp_path / name
    path.write_text(text)
    return irsim.make(str(path), display=False, save_ani=False, log_level="CRITICAL")


def _devices():
    return ["cpu"] + (["cuda"] if torch.cuda.is_available() else [])


def _gpu_pair_order(env):
    """Let the CPU environment take contact pairs of equal rank in the order the device uses."""
    candidates = env._contact_candidates

    def ordered(margin):
        index = {id(o): k for k, o in enumerate(env.objects)}

        def key(pair):
            i, j = index[id(pair[0])], index[id(pair[1])]
            return pair_key(i, j), i, j

        return sorted(candidates(margin), key=key)

    env._contact_candidates = ordered
    return env


def _held_actions(seed, hold=15):
    """Random commands for the three robots of ``BOXES``, each held for ``hold`` steps."""
    rng = np.random.default_rng(seed)
    table = {}

    def action(step):
        k = step // hold
        if k not in table:
            table[k] = [
                [rng.uniform(0.3, 1.0), rng.uniform(-1.5, 1.5)],
                [rng.uniform(-1, 1), rng.uniform(-1, 1)],
                [rng.uniform(0.2, 1.2), rng.uniform(-0.5, 0.5)],
            ]
        return table[k]

    return action


def _follow(env, genv, steps, actions=None, tol=1e-9, worlds=(0,)):
    """Step both environments and compare them after every step; returns what the run went through."""
    objs = list(env.objects)
    index = {id(o): k for k, o in enumerate(objs)}
    seen = {"contacts": 0, "pushed": 0, "sweeps": 0}
    for step in range(steps):
        if actions is None:
            env.step()
            genv.step()
        else:
            act = actions(step) if callable(actions) else actions
            env.step([np.asarray(a, float).reshape(-1, 1) for a in act])
            genv.step(np.asarray(act, float))
        contact = genv.contact
        seen["contacts"] = max(seen["contacts"], len(env.contacts))
        seen["pushed"] += sum(c.depth > 0 for c in env.contacts)
        seen["sweeps"] = max(seen["sweeps"], contact.sweeps)
        for b in worlds:
            state = genv.state[b].double().cpu().numpy()
            velocity = genv.velocity[b].double().cpu().numpy()
            drive = genv.drive_velocity[b].double().cpu().numpy()
            for i, o in enumerate(objs):
                d = np.abs(state[i, : o.state_dim] - o.state.ravel())
                d[2] = abs((d[2] + np.pi) % (2 * np.pi) - np.pi)
                assert d.max() <= tol, (step, o.name, d)
                if not o.static:
                    rows = o.vel_shape[0]
                    assert (
                        np.abs(velocity[i, :rows] - o._velocity.ravel()).max() <= tol
                    ), (step, o.name)
                    assert (
                        np.abs(drive[i, :rows] - o._drive_velocity.ravel()).max() <= tol
                    ), (step, o.name)
                s = o.contact
                assert bool(contact.in_contact[b, i]) == s.in_contact, (step, o.name)
                assert bool(contact.started[b, i]) == s.started, (step, o.name)
                assert bool(contact.ended[b, i]) == s.ended, (step, o.name)
                assert (
                    abs(float(contact.contact_time[b, i]) - s.contact_time) <= 1e-9
                ), (step, o.name)
                assert abs(float(contact.air_time[b, i]) - s.air_time) <= 1e-9, (
                    step,
                    o.name,
                )
                force = contact.force[b, i].cpu().numpy()
                assert np.abs(force - s.force.ravel()).max() <= 1e3 * tol, (
                    step,
                    o.name,
                    force,
                    s.force.ravel(),
                )
            pairs = contact.pairs
            mine = torch.nonzero(pairs["world"] == b).flatten()
            assert [(index[id(c.a)], index[id(c.b)]) for c in env.contacts] == list(
                zip(pairs["a"][mine].tolist(), pairs["b"][mine].tolist(), strict=True)
            ), step
            for c, k in zip(env.contacts, mine.tolist(), strict=True):
                assert (
                    np.abs(c.normal - pairs["normal"][k].cpu().numpy()).max()
                    <= 1e3 * tol
                ), step
                assert abs(c.depth - float(pairs["depth"][k])) <= tol, step
                assert (
                    np.abs(c.point - pairs["point"][k].cpu().numpy()).max() <= 1e3 * tol
                ), step
                assert abs(c.force - float(pairs["force"][k])) <= 1e3 * tol, step
    return seen


@pytest.mark.parametrize("device", _devices())
@pytest.mark.parametrize(("robot", "box"), [(1.0, 0.5), (1.0, 3.0), (5.0, 3.0)])
def test_robot_pushes_a_box_into_a_wall(tmp_path, device, robot, box):
    """A light box is pushed and turned, a box too heavy for the robot's traction stalls it, and the wall
    stops both."""
    env = _gpu_pair_order(_make(tmp_path, PUSH.format(robot=robot, box=box)))
    genv = env.to_gpu(num_envs=2, device=device, dtype=torch.float64)
    start = genv.state[0, 1, :2].clone()
    seen = _follow(env, genv, 110, actions=[[1.0, 0.0]], worlds=(0, 1))
    assert seen["contacts"] >= 1
    moved = float((genv.state[0, 1, :2] - start).norm())
    if robot * 0.5 >= box * 0.5:  # traction covers the box's ground friction
        assert moved > 1.0
    else:
        assert moved < 1e-9


@pytest.mark.parametrize("device", _devices())
@pytest.mark.parametrize(
    ("rest", "tau", "seed"),
    [(0.0, 0.0, 0), (0.6, 0.0, 1), (0.0, 0.3, 0), (0.8, 0.2, 1)],
)
def test_mixed_scene_follows_cpu(tmp_path, device, rest, tau, seed):
    """Diff, omni and car-like robots among pushable boxes, a pushable disc and L-shaped body, a pillar and a
    border, with and without restitution and drive lag."""
    env = _gpu_pair_order(_make(tmp_path, BOXES.format(rest=rest, tau=tau)))
    genv = env.to_gpu(num_envs=1, device=device, dtype=torch.float64)
    seen = _follow(env, genv, 160, actions=_held_actions(seed))
    assert seen["contacts"] >= 2
    assert seen["pushed"] > 20
    scan = env.robot_list[0].sensors[0].range_data
    assert np.abs(genv.lidar[0, 0].double().cpu().numpy() - scan).max() <= 1e-7


@pytest.mark.parametrize("device", _devices())
def test_crowd_with_pushable_discs_follows_cpu(tmp_path, device):
    """Many simultaneous contacts: robots that jam at the centre, pushing discs between them and the boxes."""
    env = _gpu_pair_order(_make(tmp_path, _crowd(10, "circle", pushable=4)))
    genv = env.to_gpu(num_envs=1, device=device, dtype=torch.float64)
    seen = _follow(env, genv, 45, tol=1e-8)
    assert seen["contacts"] >= 8
    assert seen["sweeps"] >= 10


@pytest.mark.parametrize("device", _devices())
def test_polygon_crowd_follows_cpu(tmp_path, device):
    """Octagon robots: face and corner contacts that also turn the robots. A jam of polygons amplifies the last
    bit of a state about twofold per step (two CPU runs 1e-13 m apart do the same), hence the short run."""
    env = _gpu_pair_order(_make(tmp_path, _crowd(8, "octagon")))
    genv = env.to_gpu(num_envs=1, device=device, dtype=torch.float64)
    seen = _follow(env, genv, 32, tol=1e-8)
    assert seen["contacts"] >= 5


def test_float32_stays_close(tmp_path):
    env = _gpu_pair_order(_make(tmp_path, PUSH.format(robot=1.0, box=0.5)))
    genv = env.to_gpu(num_envs=1, device="cpu", dtype=torch.float32)
    for _ in range(100):
        env.step([np.array([[1.0], [0.0]])])
        genv.step(np.array([[1.0, 0.0]]))
    cpu = np.array([o.state[:3, 0] for o in env.objects])
    assert np.abs(genv.state[0, :, :3].numpy() - cpu).max() < 1e-3
    assert bool(genv.contact.in_contact[0, 0]) == env.objects[0].contact.in_contact


def test_each_world_follows_its_own_scene(tmp_path):
    """``from_envs``: the same objects with other poses and masses in every world."""
    envs = [
        _gpu_pair_order(
            _make(tmp_path, PUSH.format(robot=robot, box=box), name=f"w{k}.yaml")
        )
        for k, (robot, box) in enumerate([(1.0, 0.5), (1.0, 3.0), (5.0, 3.0)])
    ]
    genv = BatchEnv.from_envs(envs, device="cpu", dtype=torch.float64)
    for _ in range(90):
        for env in envs:
            env.step([np.array([[1.0], [0.0]])])
        genv.step(np.array([[1.0, 0.0]]))
    for b, env in enumerate(envs):
        cpu = np.array([o.state[:3, 0] for o in env.objects])
        assert np.abs(genv.state[b, :, :3].numpy() - cpu).max() < 1e-9
        assert [bool(x) for x in genv.contact.in_contact[b]] == [
            o.contact.in_contact for o in env.objects
        ]


def test_sync_to_writes_the_contact_sensors(tmp_path):
    env = _gpu_pair_order(_make(tmp_path, BOXES.format(rest=0.0, tau=0.0)))
    mirror = _make(tmp_path, BOXES.format(rest=0.0, tau=0.0), name="mirror.yaml")
    genv = env.to_gpu(num_envs=1, device="cpu", dtype=torch.float64)
    action = _held_actions(0)
    touched = 0
    for step in range(120):
        env.step([np.asarray(a, float).reshape(-1, 1) for a in action(step)])
        genv.step(np.asarray(action(step), float))
        if not env.contacts:
            continue
        touched += 1
        genv.sync_to(mirror, 0)
        assert len(mirror.contacts) == len(env.contacts)
        for o, m in zip(env.objects, mirror.objects, strict=True):
            assert m.contact.in_contact == o.contact.in_contact
            assert [p.name for p in m.contact.partners] == [
                p.name for p in o.contact.partners
            ]
            assert np.abs(m.contact.force - o.contact.force).max() < 1e-6
            assert abs(m.contact.contact_time - o.contact.contact_time) < 1e-9
            assert np.abs(m._drive_velocity - o._drive_velocity).max() < 1e-9
            assert len(m.contact.reports) == len(o.contact.reports)
    assert touched > 20


def test_reset_and_place_clear_the_contact_state(tmp_path):
    # the box is too heavy for the robot, which therefore stays pressed against it
    env = _make(tmp_path, PUSH.format(robot=1.0, box=3.0))
    genv = env.to_gpu(num_envs=3, device="cpu", dtype=torch.float64)
    first = genv.state.clone()
    for _ in range(40):
        genv.step(np.array([[1.0, 0.0]]))
    assert bool(genv.contact.in_contact[:, 0].all())
    assert float(genv.contact.contact_time[:, 0].min()) > 0.5
    mask = torch.zeros(3, genv.n_obj, dtype=torch.bool)
    mask[1, 0] = True
    genv.place(mask, first[..., :3])
    assert float(genv.contact.contact_time[1, 0]) == 0.0
    assert float(genv.drive_velocity[1, 0].abs().max()) == 0.0
    assert float(genv.contact.contact_time[0, 0]) > 0.5
    genv.reset([0])
    assert torch.equal(genv.state[0], first[0])
    assert float(genv.contact.contact_time[0].max()) == 0.0
    assert float(genv.drive_velocity[0].abs().max()) == 0.0
    assert float(genv.contact.contact_time[2, 0]) > 0.5
    # the worlds go on from there: the reset world repeats the first steps of the run
    fresh = env.to_gpu(num_envs=1, device="cpu", dtype=torch.float64)
    for _ in range(30):
        genv.step(np.array([[1.0, 0.0]]))
        fresh.step(np.array([[1.0, 0.0]]))
    assert torch.allclose(genv.state[0], fresh.state[0], atol=1e-12)


@pytest.fixture(params=_devices())
def contact_chain(tmp_path, request):
    """One step puts the box in contact with both the robot and the wall."""
    env = _make(tmp_path, PUSH.format(robot=1.0, box=0.5))
    batch = env.to_gpu(num_envs=3, device=request.param, dtype=torch.float64)
    initial = batch.state[..., :3].clone()
    batch.set_state([0, 1], [[6.7, 5, 0], [7.4, 5, 0]])
    batch.step([[1.0, 0.0]])
    assert batch.contact.in_contact.all()
    yield env, batch, initial
    env.close(ending_time=0)


def test_reset_removes_contact_records_before_sync(contact_chain):
    env, batch, _ = contact_chain
    contact = batch.contact
    batch.sync_to(env, 1)
    assert len(env.contacts) == 2
    pairs = contact.pairs
    keep = pairs["world"] != 1
    batch.reset([1])
    batch.sync_to(env, 1)
    assert not env.contacts
    for obj in env.objects:
        sensor = obj.contact
        assert not sensor.in_contact
        assert not sensor.partners
        assert not sensor.records
        assert not sensor.started
        assert not sensor.ended
        assert not sensor._was_in_contact
        assert sensor.air_time == sensor.contact_time == 0
        assert not sensor.force.any()
    for field, values in pairs.items():
        assert torch.equal(contact.pairs[field], values[keep])
    batch.sync_to(env, 2)
    assert len(env.contacts) == 2
    batch.reset()
    batch.sync_to(env, 2)
    assert not env.contacts
    assert all(len(values) == 0 for values in contact.pairs.values())


def test_place_refreshes_both_contact_endpoints_without_ticking(contact_chain):
    env, batch, initial = contact_chain
    contact = batch.contact
    untouched = contact.force[2].clone()
    mask = torch.zeros_like(contact.in_contact)
    mask[0, 0] = mask[1, 1] = True
    batch.place(mask, initial)
    batch.sync_to(env, 0)
    robot, box, wall = env.objects
    assert len(env.contacts) == 1
    assert not robot.contact.records
    assert box.contact.partners == [wall]
    assert wall.contact.partners == [box]
    assert torch.equal(contact.force[0, 1], -contact.force[0, 2])
    np.testing.assert_array_equal(box.contact.force, -wall.contact.force)
    assert torch.equal(contact.force[2], untouched)

    # Removing the middle object breaks both contacts. Only its history resets.
    batch.sync_to(env, 1)
    assert not env.contacts
    assert not contact.in_contact[1].any()
    assert not contact.force[1].any()
    assert contact.contact_time[1].tolist() == [batch.dt, 0, batch.dt]
    assert contact._was[1].tolist() == [True, False, True]
    batch.step([[1.0, 0.0]])
    assert contact.ended[1].tolist() == [True, False, True]
    # A resting contact still counts even when its force is zero.
    assert contact.contact_time[0].tolist() == [0, 2 * batch.dt, 2 * batch.dt]
    assert not contact.force[0].any()


def test_contact_reset_broadcasts_legacy_byte_mask(contact_chain):
    env, batch, _ = contact_chain
    contact = batch.contact
    mask = torch.tensor([[1, 0, 0]], device=batch.device, dtype=torch.uint8)
    contact.reset(mask=mask)
    contact.reset(mask=mask)
    assert contact.in_contact.tolist() == [[False, True, True]] * batch.B
    assert contact.contact_time.tolist() == [[0, batch.dt, batch.dt]] * batch.B
    assert contact.pairs["world"].tolist() == list(range(batch.B))
    batch.sync_to(env, 2)
    assert env.objects[1].contact.partners == [env.objects[2]]


def test_reactive_robots_in_contact_mode(tmp_path):
    """Objects moved one after another (``rvo``, here blind to the box in their way) keep their drive velocity
    and push like the others."""
    text = """
world: {height: 10, width: 10, step_time: 0.1, collision_mode: contact}
robot:
  - number: 4
    distribution: {name: manual}
    kinematics: {name: diff}
    shape: {name: circle, radius: 0.3}
    state: [[1.5, 4.6, 0.1], [8.6, 5.3, 3.0], [4.7, 1.4, 1.5], [5.4, 8.7, -1.6]]
    goal: [[8.5, 5.2, 0], [1.4, 4.9, 0], [5.3, 8.6, 0], [4.8, 1.3, 0]]
    vel_max: [1.0, 1.5]
    behavior: {name: rvo, vxmax: 1.0, vymax: 1.0, acce: 1.0, factor: 1.0, target_roles: robot}
obstacle:
  - shape: {name: rectangle, length: 0.6, width: 0.6}
    state: [5.1, 4.9, 0.3]
    mass: 0.4
"""
    env = _gpu_pair_order(_make(tmp_path, text))
    genv = env.to_gpu(num_envs=1, device="cpu", dtype=torch.float64)
    seen = _follow(env, genv, 80, tol=1e-7)
    assert seen["contacts"] >= 1


def test_grid_map_with_contact_mode_is_refused(tmp_path):
    import matplotlib.image as mpimg

    grid = np.ones((40, 40))
    grid[10:14, 20:30] = 0.0
    mpimg.imsave(str(tmp_path / "map.png"), grid, cmap="gray")
    text = f"""
world: {{height: 10, width: 10, step_time: 0.1, collision_mode: contact, obstacle_map: '{tmp_path / "map.png"}'}}
robot:
  - kinematics: {{name: diff}}
    shape: {{name: circle, radius: 0.3}}
    state: [2, 2, 0]
"""
    env = _make(tmp_path, text)
    with pytest.raises(NotImplementedError, match="grid map"):
        env.to_gpu(num_envs=1, device="cpu")
