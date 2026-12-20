"""Scheduling contracts for native behavior handlers used by BatchEnv."""

import numpy as np
import pytest

from irsim.lib.behavior.behavior_registry import (
    behaviors_class_map,
    behaviors_map,
    group_behaviors_map,
)
from irsim.world.object_base import ObjectBase

torch = pytest.importorskip("torch")

from irsim.gpu import BatchEnv  # noqa: E402


@pytest.fixture(params=["cpu"] + (["cuda"] if torch.cuda.is_available() else []))
def make_batch(request, tmp_path, env_factory):
    def make(settings, update="sequential", worlds=1):
        path = tmp_path / "dispatch.yaml"
        path.write_text(f"""
world: {{step_time: 0.1, collision_mode: unobstructed}}
robot:
  number: 4
  kinematics: {{name: omni}}
  state: [[1, 1, 0], [3, 1, 0], [5, 1, 0], [7, 1, 0]]
  goal: [9, 1, 0]
  {settings}
obstacle:
  - state: [5, 5, 0]
""")
        envs = [
            env_factory(str(path), headless=True, log_level="CRITICAL")
            for _ in range(worlds)
        ]
        return BatchEnv.from_envs(
            envs,
            cpu_behaviors=True,
            device=request.param,
            dtype=torch.float64,
            reactive_update=update,
        )

    return make


@pytest.mark.parametrize("update", ["sequential", "synchronous"])
def test_fallback_reads_objects_at_their_turn(make_batch, monkeypatch, update):
    seen = []

    def observe(ego_object, external_objects, **kwargs):
        assert all(o.role == "robot" for o in external_objects)
        seen.append([o.state[0, 0] for o in external_objects])
        return np.array([[0.25], [0.0]])

    monkeypatch.setitem(behaviors_map, ("omni", "observe"), observe)
    batch = make_batch("behavior: {name: observe, target_roles: robot}", update)
    batch.step([[0.5, 0.0]], action_index=[0])

    # An explicit action skips that object's handler. Only sequential decisions
    # see the updated positions of both commanded and earlier reactive objects.
    x0, x1, x2 = (1.05, 3.025, 5.025) if update == "sequential" else (1, 3, 5)
    np.testing.assert_allclose(seen, [[x0, 5, 7], [x0, x1, 7], [x0, x1, x2]])
    assert batch.velocity[0, :4, 0].tolist() == [0.5, 0.25, 0.25, 0.25]


def test_fallback_keeps_handler_state_and_skips_unused_neighbors(
    make_batch, monkeypatch
):
    class Counter:
        requires_neighbors = False

        def __init__(self, object_info, **kwargs):
            self.count = 0

        def __call__(self, external_objects, **kwargs):
            assert external_objects == []
            self.count += 1
            return np.array([self.count / 4, 0.0])

    def unexpected_read(obj):
        pytest.fail("A neighbor-free handler scanned the world")

    monkeypatch.setitem(behaviors_class_map, ("omni", "counter"), Counter)
    batch = make_batch("behavior: {name: counter}")
    monkeypatch.setattr(ObjectBase, "external_objects", property(unexpected_read))
    batch.step([[0.0, 0.0]], action_index=[1])
    batch.step()
    assert batch.velocity[0, :4, 0].tolist() == [0.5, 0.25, 0.5, 0.5]


def test_group_fallback_preserves_member_slots_and_action_priority(
    make_batch, monkeypatch
):
    calls = []

    def group(members, external_objects, **kwargs):
        calls.append([o.role for o in external_objects])
        return [np.array([0.75, 0.0]), None, np.array([[0.25], [0.0]])]

    monkeypatch.setitem(group_behaviors_map, ("omni", "partial"), group)
    batch = make_batch("group_behavior: {name: partial}")
    batch.step([[0.5, 0.0]], action_index=[0])
    # A missing action and a None entry leave their respective members idle.
    assert batch.velocity[0, :4, 0].tolist() == [0.5, 0.0, 0.25, 0.0]
    batch.step([[0.5, 0.0]] * 4)
    assert calls == [["obstacle"], ["obstacle"]]
    assert batch.velocity[0, :4, 0].tolist() == [0.5] * 4


def test_group_zero_and_absent_commands_are_distinct_in_each_world(
    make_batch, monkeypatch
):
    def choose(members, **kwargs):
        stop = np.zeros((2, 1))
        return [None, stop] if members[0].state[0, 0] < 2 else [stop, None]

    monkeypatch.setitem(group_behaviors_map, ("omni", "choose"), choose)
    batch = make_batch("acce: [0.5, 0.5]\n  group_behavior: {name: choose}", worlds=2)
    batch.set_state([0], [2.5, 1, 0], env_index=[1])
    batch.velocity[:, :2, 0] = 0.8
    batch.step()
    # Only explicit braking goes through the acceleration window.
    np.testing.assert_allclose(batch.velocity[:, :2, 0].cpu(), [[0, 0.75], [0.75, 0]])


def test_group_fallback_packs_overlapping_members(make_batch, monkeypatch):
    actions = iter([[[0.25, 0], [0.5, 0]], [[0.75, 0], None], [None], [[0.5, 0]]])

    def overlap(members, **kwargs):
        return next(actions)

    monkeypatch.setitem(group_behaviors_map, ("omni", "overlap"), overlap)
    batch = make_batch("group_behavior: {name: overlap}", worlds=2)
    group = batch.cpu_groups[0]
    batch.cpu_groups = [
        {**group, "members": [3, 1]},
        {**group, "members": [1 - batch.n_obj, 3]},
    ]
    nonzero = np.nonzero

    def no_scene_scan(mask):
        assert mask.shape != (batch.B, batch.n_obj)
        return nonzero(mask)

    monkeypatch.setattr(np, "nonzero", no_scene_scan)
    batch.step()
    # The last valid command wins. A later None preserves the first command.
    assert batch.velocity[:, :4, 0].tolist() == [[0, 0.75, 0, 0.25], [0, 0.5, 0, 0]]


def test_exhausted_group_handler_preserves_exception(make_batch, monkeypatch):
    recording = iter(())

    def playback(members, **kwargs):
        return next(recording)

    monkeypatch.setitem(group_behaviors_map, ("omni", "playback"), playback)
    batch = make_batch("group_behavior: {name: playback}")
    with pytest.raises(StopIteration):
        batch.step()
