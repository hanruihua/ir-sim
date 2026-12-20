"""Compare shared tensor math with IR-SIM's native kinematics and ray caster."""

import math

import numpy as np
import pytest
from shapely.affinity import rotate
from shapely.geometry import Point

from irsim.lib.algorithm.ray_casting_2d import boundary_segments, cast_ray_segments
from irsim.lib.handler.kinematics_handler import KinematicsFactory
from irsim.util.util import WrapToPi

torch = pytest.importorskip("torch")

from irsim.gpu._geometry import unit_circle_polygon, world_velocity_xy, wrap_to_pi  # noqa: E402
from irsim.gpu._ray_casting import ray_circle_polygons, ray_segments  # noqa: E402
from irsim.gpu.batch_env import KINEMATICS, PASSIVE, _ray_segments  # noqa: E402
from irsim.gpu.batch_world import TorchBatchWorld  # noqa: E402

pytestmark = [
    pytest.mark.parametrize(
        "device", ["cpu"] + (["cuda"] if torch.cuda.is_available() else [])
    ),
    pytest.mark.parametrize("dtype", [torch.float32, torch.float64]),
]


def test_world_velocity_matches_native_handlers(device, dtype):
    models = {**KINEMATICS, "static": PASSIVE}
    kin = torch.tensor(list(models.values()), device=device)
    rng = np.random.default_rng(9)
    state = rng.normal(size=(8, len(models), 4))
    velocity = rng.normal(size=(8, len(models), 3))
    expected = np.empty((*state.shape[:2], 2))
    for j, name in enumerate(models):
        handler = KinematicsFactory.create_kinematics(name)
        for i in range(len(state)):
            expected[i, j] = handler.velocity_to_xy(
                state[i, j, : handler.state_dim, None],
                velocity[i, j, : handler.action_dim, None],
            ).ravel()
    st = torch.as_tensor(state, device=device, dtype=dtype)
    vel = torch.as_tensor(velocity, device=device, dtype=dtype)
    actual = world_velocity_xy(kin[None], st, vel)
    torch.testing.assert_close(actual, st.new_tensor(expected))
    assert torch.equal(actual, world_velocity_xy(kin.expand(st.shape[:2]), st, vel))


def test_heading_wrap_at_seam(device, dtype):
    angles = [-math.pi, -0.75, 0, math.pi, 11.0]
    theta = torch.tensor(angles, device=device, dtype=dtype)
    torch.testing.assert_close(
        wrap_to_pi(theta), theta.new_tensor(list(map(WrapToPi, angles)))
    )


def test_ray_segment_limits_and_collinear_overlap(device, dtype):
    # Crossing at the range limit, origin, overlap, parallel miss and zero length.
    start = [[2, -1], [0, -1], [-1, 0], [0.5, 1], [1, 0]]
    end = [[2, 1], [0, 1], [3, 0], [2, 1], [1, 0]]
    origin = torch.zeros(2, device=device, dtype=dtype)
    direction = origin.new_tensor([1, 0])
    a, b = origin.new_tensor(start), origin.new_tensor(end)
    limit = origin.new_tensor([[2.0], [1.5]])
    expected = origin.new_tensor(
        [[2, math.inf, 2, math.inf, 1], [math.inf, math.inf, 1.5, math.inf, 1]]
    )
    assert torch.equal(ray_segments(origin, direction, a, b, limit), expected)


def test_collinear_range_precision_of_existing_entry_points(device, dtype):
    origin = torch.zeros(2, device=device, dtype=dtype)
    direction = origin.new_tensor([1, 0])
    # The float32 representation rounds up beyond this float64 limit.
    limit = torch.tensor([3.21e-8], device=device, dtype=torch.float64)
    args = origin, direction, -direction, 2 * direction, limit
    legacy = TorchBatchWorld._ray_segments(None, *args)
    torch.testing.assert_close(legacy, limit, rtol=0, atol=0)
    expected = origin.new_tensor([math.inf]) if dtype == torch.float32 else limit
    torch.testing.assert_close(_ray_segments(*args), expected, rtol=0, atol=0)


@pytest.mark.parametrize("heading", [None, 0.37])
def test_circle_entry_and_exit_match_all_native_edges(device, dtype, heading):
    # One block contains beams from outside, from inside and beyond the range.
    origins = np.array([[-2.0, 0.15], [0.1, -0.05], [-10.0, 0.0]])
    angles = np.linspace(-math.pi, math.pi, 37)
    directions = np.column_stack((np.cos(angles), np.sin(angles)))
    radius, limit = 0.7, 4.0
    polygon = rotate(Point(0, 0).buffer(radius), heading or 0, use_radians=True)
    start, end = boundary_segments(polygon)
    expected = []
    for origin in origins:
        ranges, hits = cast_ray_segments(origin, directions, start, end, limit)
        expected.append(np.where(hits < 0, np.inf, ranges))

    origin = torch.as_tensor(origins, device=device, dtype=dtype)
    vertices, angles, _ = unit_circle_polygon()
    distance = ray_circle_polygons(
        origin,
        origin.new_tensor(directions).expand(len(origins), -1, -1),
        torch.zeros_like(origin),
        origin.new_full((len(origins),), radius),
        None if heading is None else origin.new_full((len(origins),), heading),
        limit,
        origin.new_tensor(vertices),
        origin.new_tensor(angles),
    )
    torch.testing.assert_close(distance, origin.new_tensor(np.stack(expected)))
