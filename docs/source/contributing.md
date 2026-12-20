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

When extending `BatchEnv`, keep defaults and validation in the native IR-SIM handlers and solvers. Export their resolved values through `spec_from_env` in `irsim/gpu/_scene.py`. Use `irsim/gpu/_batch.py` for cross-scene checks and layout. Run `pytest tests/test_gpu_scene.py` to check the public dictionary format, goal queues and sensor grouping.

Keep handler selection and role filtering in `Behavior` and `GroupBehavior`. Native steps and CPU fallback share `irsim/lib/behavior/dispatch.py`. Pack only group members for transfer, preserving missing commands and explicit zero velocities. Tensor behaviors share `current_goal` in `_state.py` and RVO and SFM share `desired_velocity_xy` in `_geometry.py`. Connect tensor kernels in `irsim/gpu/_dispatch.py`. Run `pytest tests/test_gpu_dispatch.py` to verify action priority and both update orders.

For batch state edits, use `StateSelection` in `irsim/gpu/_state.py`. The setters update every selected object in every selected world. Use `place` for a different selection in each world. Keep CPU transfers in `irsim/gpu/_sync.py` and contact transfers in `BatchContact.sync_to`. Copy completed scans without adding noise a second time. Run `pytest tests/test_gpu_state.py` to check partial resets and CPU snapshots.

In contact mode, `reset` and `place` discard every contact involving a selected object before the next `sync_to`. Both endpoints lose that contact. Only selected objects lose their timer history. Keep resting contacts even when their force is zero. Run `pytest tests/test_gpu_contact.py` to check the immediate CPU snapshot and the next step.

Check shared tensor transforms against native IR-SIM with `pytest tests/test_gpu_geometry.py`. For partial placement, verify that only sensors on the selected carriers refresh when all moved objects are invisible.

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
