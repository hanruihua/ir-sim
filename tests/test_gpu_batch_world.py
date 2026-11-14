"""The opt-in torch batched world reproduces the NumPy path (stop mode, diff drive, lidar2d).

Runs on CPU (``device="cpu"``) so no GPU is needed; if CUDA is available the same
checks run there too. Also runnable as a script: ``python tests/test_gpu_batch_world.py``.
"""

from __future__ import annotations

import math
import os
import tempfile

import numpy as np
import pytest

torch = pytest.importorskip("torch")

import irsim  # noqa: E402
from irsim.gpu import TorchBatchWorld  # noqa: E402

N_ROBOTS, STEPS, SEED = 12, 60, 3


def _scenario(lidar: bool = True) -> dict:
    """A 20 m arena with unit boxes, walls and N_ROBOTS diff-drive circle robots on fixed states."""
    rng = np.random.default_rng(SEED)
    boxes = [
        (cx + 0.5, cy + 0.5, 1.0, 1.0)
        for cx, cy in [(3, 3), (3, 10), (10, 3), (10, 9), (13, 13), (16, 6), (6, 15)]
    ]
    t = 0.5
    boxes += [
        (10, -t / 2, 20 + 2 * t, t),
        (10, 20 + t / 2, 20 + 2 * t, t),
        (-t / 2, 10, t, 20),
        (20 + t / 2, 10, t, 20),
    ]
    states = []
    while len(states) < N_ROBOTS:
        p = rng.uniform(1.5, 18.5, 2)
        if all(
            abs(p[0] - cx) > w / 2 + 0.7 or abs(p[1] - cy) > h / 2 + 0.7
            for cx, cy, w, h in boxes
        ) and all(np.hypot(*(p - q[:2])) > 1.5 for q in states):
            states.append(np.array([p[0], p[1], rng.uniform(-math.pi, math.pi)]))
    return {
        "world": {
            "width": 20,
            "height": 20,
            "step_time": 0.1,
            "sample_time": 0.1,
            "collision_mode": "stop",
            "control_mode": "auto",
        },
        "robot": [
            {
                "number": N_ROBOTS,
                "distribution": {"name": "manual"},
                "kinematics": {"name": "diff"},
                "shape": {"name": "circle", "radius": 0.3},
                "state": [s.tolist() for s in states],
                "goal": [[1.0, 1.0, 0.0]] * N_ROBOTS,
                "vel_min": [-1, -1],
                "vel_max": [1, 1],
                **(
                    {
                        "sensors": [
                            {
                                "name": "lidar2d",
                                "range_min": 0.0,
                                "range_max": 6.0,
                                "angle_range": 2 * math.pi,
                                "number": 32,
                                "noise": False,
                            }
                        ]
                    }
                    if lidar
                    else {}
                ),
            }
        ],
        "obstacle": [
            {
                "number": len(boxes),
                "distribution": {"name": "manual"},
                "shape": [
                    {"name": "rectangle", "length": w, "width": h}
                    for _, _, w, h in boxes
                ],
                "state": [[cx, cy, 0.0] for cx, cy, _, _ in boxes],
            }
        ],
    }


def _make_env(config: dict):
    import yaml

    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as f:
        yaml.safe_dump(config, f)
    env = irsim.make(
        f.name, display=False, disable_all_plot=True, save_ani=False, log_level="ERROR"
    )
    os.unlink(f.name)
    return env


def _run_reference(env, actions):
    """States, lidar ranges and stop flags of the NumPy path after every step."""
    out = []
    for a in actions:
        env.step([v.tolist() for v in a], action_id=list(range(N_ROBOTS)))
        robots = env.robot_list
        ranges = (
            np.stack([r.get_lidar_scan()["ranges"] for r in robots])
            if robots[0].sensors
            else None
        )
        out.append(
            (
                np.stack([r.state[:3, 0] for r in robots]),
                ranges,
                np.array([bool(r.stop_flag) for r in robots]),
            )
        )
    env.end(0)
    return out


def _devices():
    return ["cpu"] + (["cuda"] if torch.cuda.is_available() else [])


def _compare(reference, world, actions, tol_state, tol_range):
    for k, a in enumerate(actions):
        world.step(a)
        rg, sg, stopped = world.numpy()
        s_ref, r_ref, stop_ref = reference[k]
        ds = np.abs(sg[0] - s_ref)
        ds[:, 2] = np.abs((ds[:, 2] + math.pi) % (2 * math.pi) - math.pi)
        assert ds.max() <= tol_state, f"step {k}: state differs by {ds.max():.2e}"
        if r_ref is not None:
            assert np.abs(rg[0] - r_ref).max() <= tol_range, (
                f"step {k}: lidar differs by {np.abs(rg[0] - r_ref).max():.2e}"
            )
        assert np.array_equal(stopped[0], stop_ref), f"step {k}: stop flags differ"
        assert np.abs(sg - sg[:1]).max() == 0.0, "worlds of the batch diverged"


@pytest.mark.parametrize("device", _devices())
def test_from_env_matches_numpy_path_float64(device):
    cfg = _scenario(lidar=True)
    actions = np.random.default_rng(SEED).uniform(
        [0.0, -1.0], [1.0, 1.0], (STEPS, N_ROBOTS, 2)
    )
    reference = _run_reference(_make_env(cfg), actions)
    world = TorchBatchWorld.from_env(
        _make_env(cfg), num_envs=3, device=device, dtype=torch.float64
    )
    _compare(reference, world, actions, tol_state=1e-9, tol_range=1e-9)
    assert reference[-1][2].any(), (
        "the scenario should produce collisions (stop flags) within the test horizon"
    )


@pytest.mark.parametrize("device", _devices())
def test_from_config_matches_numpy_path_without_lidar(device):
    cfg = _scenario(lidar=False)
    actions = np.random.default_rng(SEED + 1).uniform(
        [0.0, -1.0], [1.0, 1.0], (STEPS, N_ROBOTS, 2)
    )
    reference = _run_reference(_make_env(cfg), actions)
    world = TorchBatchWorld.from_config(
        cfg, num_envs=2, device=device, dtype=torch.float64
    )
    _compare(reference, world, actions, tol_state=1e-9, tol_range=0.0)


def test_float32_stays_close():
    cfg = _scenario(lidar=True)
    actions = np.random.default_rng(SEED).uniform(
        [0.0, -1.0], [1.0, 1.0], (STEPS, N_ROBOTS, 2)
    )
    reference = _run_reference(_make_env(cfg), actions)
    world = TorchBatchWorld.from_config(
        cfg, num_envs=1, device="cpu", dtype=torch.float32
    )
    worst_state = 0.0
    for k, a in enumerate(actions):
        world.step(a)
        _, sg, stopped = world.numpy()
        ds = np.abs(sg[0] - reference[k][0])
        ds[:, 2] = np.abs((ds[:, 2] + math.pi) % (2 * math.pi) - math.pi)
        worst_state = max(worst_state, float(ds.max()))
        assert np.array_equal(stopped[0], reference[k][2])
    assert worst_state < 1e-3


def test_unsupported_features_raise():
    cfg = _scenario(lidar=True)
    cfg["world"]["collision_mode"] = "contact"
    with pytest.raises(NotImplementedError):
        TorchBatchWorld.from_config(cfg, device="cpu")
    cfg = _scenario(lidar=True)
    cfg["robot"][0]["kinematics"] = {"name": "omni"}
    with pytest.raises(NotImplementedError):
        TorchBatchWorld.from_config(cfg, device="cpu")


if __name__ == "__main__":
    for dev in _devices():
        test_from_env_matches_numpy_path_float64(dev)
        test_from_config_matches_numpy_path_without_lidar(dev)
        print(f"{dev}: from_env / from_config match the NumPy path (float64)")
    test_float32_stays_close()
    test_unsupported_features_raise()
    print("float32 stays close; unsupported features raise")
