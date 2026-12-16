# Contributing to IR-SIM

Thank you for your interest in improving IR-SIM! Whether you're fixing a typo, adding a new feature, or writing documentation, your contribution is welcome by opening an issue or a pull request to the `main` branch. Below are a few guidelines to help you get started.

New here? Browse issues labelled **[good first issue](https://github.com/hanruihua/ir-sim/issues?q=is%3Aissue+is%3Aopen+label%3A%22good+first+issue%22)** for a friendly starting point. By participating, you agree to uphold our **[Code of Conduct](https://github.com/hanruihua/ir-sim/blob/main/CODE_OF_CONDUCT.md)**.

---

Share a theme through the [theme issue form](https://github.com/hanruihua/ir-sim/issues/new?template=theme_submission.yml) or submit a single YAML file under `irsim/config/themes/community/`. Include your preferred author credit and a short description.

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

IR-SIM's documentation lives in the `docs/` directory and uses the [PyData Sphinx Theme](https://pydata-sphinx-theme.readthedocs.io/en/stable/). Building the docs requires Python 3.11 or newer and `sphinx-design>=0.8.0`. From the repository root, create a separate documentation environment and build both English and Chinese with warnings treated as errors:

```bash
uv venv --python 3.11 docs/.venv
uv pip install --python docs/.venv/bin/python -r docs/requirements.txt -e .
source docs/.venv/bin/activate
cd docs
make html SPHINXOPTS="-W --keep-going"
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
