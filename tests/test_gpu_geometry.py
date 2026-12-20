"""Compare shared tensor math with IR-SIM's native kinematics."""

import math

import numpy as np
import pytest

from irsim.lib.handler.kinematics_handler import KinematicsFactory
from irsim.util.util import WrapToPi

torch = pytest.importorskip("torch")

from irsim.gpu._geometry import world_velocity_xy, wrap_to_pi  # noqa: E402
from irsim.gpu.batch_env import KINEMATICS, PASSIVE  # noqa: E402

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
