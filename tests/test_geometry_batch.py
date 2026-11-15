"""The geometries of the objects a step moved are placed in one batch, and the
per-object fast paths of a step give what the plain code gives."""

from math import cos, sin

import numpy as np
import pytest
import shapely
import yaml

import irsim
from irsim.lib.algorithm.kinematics import differential_kinematics
from irsim.lib.handler.geometry_handler import GeometryBatch
from irsim.util.util import WrapToPi, geometry_transform

SHAPES = [
    {"name": "circle", "radius": 0.3},
    {"name": "rectangle", "length": 0.6, "width": 0.4},
    {"name": "polygon", "vertices": [[0.3, 0], [0, 0.4], [-0.3, 0], [0, -0.2]]},
    {"name": "linestring", "vertices": [[0, 0], [0.5, 0.2], [0.9, 0]]},
]


def _scene(count=8, shapes=SHAPES, kinematics="diff"):
    rng = np.random.default_rng(3)
    return {
        "world": {"height": 20, "width": 20, "collision_mode": "unobstructed"},
        "robot": [
            {
                "kinematics": {"name": kinematics},
                "shape": shapes[i % len(shapes)],
                "state": [float(x) for x in rng.uniform([2, 2, -3], [18, 18, 3])],
                "goal": [10, 10, 0],
            }
            for i in range(count)
        ],
    }


def _make(cfg, tmp_path):
    path = tmp_path / "scene.yaml"
    path.write_text(yaml.safe_dump(cfg))
    return irsim.make(
        str(path), display=False, disable_all_plot=True, seed=0, log_level="ERROR"
    )


def _coordinates(geometry):
    return shapely.get_coordinates(geometry)


def _assert_placed(obj):
    """The object's geometry is its body-frame geometry moved to its state,
    with the arithmetic of ``geometry_transform`` bit for bit."""
    expected = geometry_transform(obj.gf._original_geometry, obj.state)
    np.testing.assert_array_equal(_coordinates(obj.geometry), _coordinates(expected))
    assert obj.geometry.geom_type == expected.geom_type
    assert obj.gf.geometry is obj.geometry


def test_a_step_places_every_geometry_as_the_plain_transform(tmp_path):
    env = _make(_scene(), tmp_path)
    try:
        rng = np.random.default_rng(0)
        for _ in range(20):
            env.step([rng.uniform(-1, 1, (2, 1)) for _ in env.robot_list])
            for obj in env.objects:
                assert not obj._geometry_pending
                _assert_placed(obj)
    finally:
        env.end(0)


@pytest.mark.parametrize("count", [1, 2, 3])
def test_small_teams_are_placed_too(count, tmp_path):
    env = _make(_scene(count=count), tmp_path)
    try:
        for _ in range(3):
            env.step([np.array([[0.5], [0.3]])] * count)
            for obj in env.objects:
                _assert_placed(obj)
    finally:
        env.end(0)


def test_an_object_stepped_alone_places_its_geometry_when_read(tmp_path):
    env = _make(_scene(), tmp_path)
    try:
        robot = env.robot_list[0]
        robot.step(np.array([[0.7], [0.2]]), sensor_step=False)
        assert robot._geometry_pending  # nothing read the geometry yet
        _assert_placed(robot)
        assert not robot._geometry_pending
        robot.step(np.array([[0.7], [0.2]]), sensor_step=False)
        expected = geometry_transform(robot.gf._original_geometry, robot.state)
        np.testing.assert_array_equal(  # vertices come from the geometry
            robot.vertices, _coordinates(expected).T[:, :-1]
        )
    finally:
        env.end(0)


def test_batch_leaves_the_body_frame_geometries_untouched(tmp_path):
    env = _make(_scene(), tmp_path)
    try:
        before = [_coordinates(o.gf._original_geometry).copy() for o in env.objects]
        for _ in range(5):
            env.step([np.array([[0.5], [0.3]])] * len(env.robot_list))
        for obj, coordinates in zip(env.objects, before, strict=True):
            np.testing.assert_array_equal(
                _coordinates(obj.gf._original_geometry), coordinates
            )
    finally:
        env.end(0)


def test_batch_follows_a_replaced_body_frame_geometry(tmp_path):
    env = _make(_scene(), tmp_path)
    try:
        batch, robots = GeometryBatch(), env.robot_list
        batch.place(robots)
        robots[0].gf._original_geometry = shapely.Point(0, 0).buffer(0.9)
        batch.place(robots)
        for obj in robots:
            _assert_placed(obj)
    finally:
        env.end(0)


def test_batch_places_states_that_are_not_finite(tmp_path):
    """As the plain transform does: such a geometry is built and is invalid."""
    env = _make(_scene(), tmp_path)
    try:
        robots = env.robot_list
        robots[1]._state[1, 0] = np.inf  # rectangle
        robots[2]._state[0, 0] = -np.inf  # polygon
        robots[3]._state[0, 0] = np.nan  # linestring
        GeometryBatch().place(robots)
        for obj in robots:
            with np.errstate(all="ignore"):
                expected = geometry_transform(obj.gf._original_geometry, obj.state)
            np.testing.assert_array_equal(
                _coordinates(obj.geometry), _coordinates(expected)
            )
    finally:
        env.end(0)


def test_batch_refuses_a_ring_at_a_nan_state_as_the_plain_transform_does(tmp_path):
    env = _make(_scene(), tmp_path)
    try:
        robots = env.robot_list
        robots[0]._state[0, 0] = np.nan  # circle: its ring cannot be closed
        with pytest.raises(shapely.errors.GEOSException), np.errstate(all="ignore"):
            geometry_transform(robots[0].gf._original_geometry, robots[0].state)
        with pytest.raises(shapely.errors.GEOSException):
            GeometryBatch().place(robots)
    finally:
        env.end(0)


def test_differential_step_equals_the_matrix_form():
    rng = np.random.default_rng(1)
    for _ in range(2000):
        state = rng.uniform([-50, -50, -7], [50, 50, 7]).reshape(3, 1)
        velocity = rng.uniform(-3, 3, (2, 1))
        step_time = float(rng.choice([0.016, 0.05, 0.1, 1.0]))
        phi = state[2, 0]
        matrix = np.array([[cos(phi), 0], [sin(phi), 0], [0, 1]])
        expected = state[0:3] + matrix @ velocity * step_time
        expected[2, 0] = WrapToPi(expected[2, 0])
        np.testing.assert_array_equal(
            differential_kinematics(state, velocity, step_time), expected
        )


def test_differential_step_of_other_array_layouts_takes_the_matrix_form():
    state = np.array([[1.0], [2.0], [0.3]], dtype=np.float32)
    velocity = np.array([[0.5], [0.2]])
    matrix = np.array([[cos(state[2, 0]), 0], [sin(state[2, 0]), 0], [0, 1]])
    expected = state[0:3] + matrix @ velocity * 0.1
    expected[2, 0] = WrapToPi(expected[2, 0])
    result = differential_kinematics(state, velocity, 0.1)
    np.testing.assert_array_equal(result, expected)
    assert result.dtype == expected.dtype


@pytest.mark.parametrize(
    ("command", "warns"),
    [([0.5, 0.2], False), ([1.005, 0.2], False), ([3.0, 0.2], True)],
)
def test_velocity_limit_report_only_for_a_clipped_command(command, warns, tmp_path):
    env = _make(_scene(count=1), tmp_path)
    try:
        robot, reports = env.robot_list[0], []
        robot.logger.warning_once = lambda message, key=None: reports.append(message)
        velocity = robot.gen_behavior_vel(np.array(command).reshape(2, 1))
        np.testing.assert_array_equal(
            velocity, np.clip(np.array(command).reshape(2, 1), -1.0, 1.0)
        )
        assert bool(reports) is warns
    finally:
        env.end(0)
