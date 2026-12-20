# Contributing to IR-SIM

Thank you for your interest in improving IR-SIM! Whether you're fixing a typo, adding a new feature, or writing documentation, your contribution is welcome by opening an issue or a pull request to the `main` branch. Below are a few guidelines to help you get started.

New here? Browse issues labelled **[good first issue](https://github.com/hanruihua/ir-sim/issues?q=is%3Aissue+is%3Aopen+label%3A%22good+first+issue%22)** for a friendly starting point. By participating, you agree to uphold our **[Code of Conduct](https://github.com/hanruihua/ir-sim/blob/main/CODE_OF_CONDUCT.md)**.

---

## What You Can Contribute

- **Source Code**
  - New features (sensors, controllers, kinematic models)
  - Bug fixes and performance improvements

- **Documentation**
  - Fix typos, clarify API descriptions
  - Add new tutorials or usage guides
  - Improve examples under [`docs/`](https://ir-sim.readthedocs.io/en/stable/)

- **Usage Examples & Tests**
  - Extend or polish the [`usage/`](https://github.com/hanruihua/ir-sim/tree/main/usage) directory
  - Add unit tests for new features

- **Discussion & Design**
  - Propose architectural changes
  - Provide feedback on roadmap or UX

---

## Code Style

We use **[Ruff](https://docs.astral.sh/ruff/)** to format and lint Python code. Before opening a PR, run:

```bash
pip install ruff
ruff check
```

To enable automatic checks on each commit, install the pre-commit hook:

```bash
pip install pre-commit
pre-commit install
```

---

## Documentation

IR-SIM's documentation lives in the `docs/` directory and uses the [PyData Sphinx Theme](https://pydata-sphinx-theme.readthedocs.io/en/stable/). To build the docs locally:

```bash
cd docs
make html
```

- New tutorials or guides belong in `docs/` or under `usage/`
- The API reference is auto-generated from docstrings

---

## Adding New Features

Current support of sensors, behaviors, and robot kinematics models can be seen in the [support](https://github.com/hanruihua/ir-sim?tab=readme-ov-file#support).

New features to support more platforms and scenarios to make IR-SIM more versatile are welcome. Please open an issue to discuss the design. If you prefer, you can also email `hanrh@connect.hku.hk` for a design discussion.

---

## Testing

We use **pytest** for our test suite. To run all tests:

```bash
pytest
```

Please add tests for any new functionality or bug fix.

Check shared tensor transforms against native IR-SIM with `pytest tests/test_gpu_geometry.py`. For partial placement, verify that only sensors on the selected carriers refresh when all moved objects are invisible.

Keep segment and circle range checks in `irsim/lib/algorithm/ray_cast2d_batch.py` and tensor intersections in `irsim/gpu/_ray_casting.py`. Compare rays from inside and outside the circle polygons with the native caster using `pytest tests/test_gpu_geometry.py`.

Spatial queries in `irsim/gpu/_spatial.py` must include every overlap of the closed query and target squares. Callers handle exact geometry and visibility. Preserve row IDs for partial queries, including repeats. On Python 3.11 or newer with a matching PyTorch build, run `pip install '.[warp]'` and `pytest tests/test_gpu_spatial.py` to check Warp BVH refits, rebuilds and fallback to PyTorch.

In `BatchEnv`, select the spatial backend for ordinary collision checks with `batch.set_spatial_backend("warp")` or `batch.set_spatial_backend("torch")` (the default). Read `batch.spatial_backend` to check the selection. Only the partner’s `unobstructed` flag suppresses a collision. Run `pytest tests/test_gpu_collisions.py tests/test_gpu_spatial_scale.py` to check both endpoints and the 10,000-robot scenes.

The same backend selection applies to LiDAR in `BatchEnv` and `TorchBatchWorld` on the next query. Grid maps, contact physics and behavior updates keep their existing paths. In `irsim/gpu/_lidar.py`, `LidarScan` must preserve the tie order across tiles. Later objects win within each pass, with static edges first, moving edges second and circles last. Grid boundaries replace only strictly farther hits. Run `pytest tests/test_gpu_lidar*.py` to check both backends and the 10,000-sensor scene.

---

## Pull Requests

Open pull requests against the `main` branch, and keep each PR focused on a single change. Before submitting, run `ruff check` and `pytest`.

Use a [Conventional Commits](https://www.conventionalcommits.org/)-style title, `<type>(<scope>): <subject>`, where `<type>` is one of `feat`, `fix`, `docs`, `style`, `refactor`, `test`, or `chore` (the scope is optional):

```text
feat: add hat wobble
fix(lidar): correct beam angle wrapping
docs: clarify behavior registration
```

---

Thanks again for helping make IR-SIM better!
