<div align="center">

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="https://raw.githubusercontent.com/hanruihua/ir-sim/main/docs/source/_static/branding/ir-sim-logo-dark.png">
  <source media="(prefers-color-scheme: light)" srcset="https://raw.githubusercontent.com/hanruihua/ir-sim/main/docs/source/_static/branding/ir-sim-logo-light.png">
  <img src="https://raw.githubusercontent.com/hanruihua/ir-sim/main/docs/source/_static/branding/ir-sim-logo-light.png" alt="IR-SIM — Intelligent Robot Simulator" width="480">
</picture>

**[ICLR 2027]** IR-SIM: A Lightweight Declarative Simulator for Navigation Learning and Benchmarking

<a href="https://ir-sim.github.io/"><img src="https://img.shields.io/badge/Homepage-ir--sim.github.io-1d1d1f?style=for-the-badge" alt="IR-SIM Homepage"></a>
<a href="https://arxiv.org/pdf/2606.08729"><img src="https://img.shields.io/badge/arXiv-2606.08729-b31b1b?style=for-the-badge" alt="arXiv Paper"></a>
<a href="#citation" title="View the IR-SIM BibTeX citation"><img src="https://img.shields.io/badge/Cite-IR--SIM-2ea44f?style=for-the-badge" alt="Cite IR-SIM"></a>
<a href="https://pypi.org/project/ir-sim/"><img src="https://img.shields.io/pypi/v/ir-sim?color=orange&style=for-the-badge" alt="PyPI Version"></a>
<a href="https://img.shields.io/badge/python-3.10%20%7C%203.11%20%7C%203.12%20%7C%203.13%20%7C%203.14-blue"><img src="https://img.shields.io/badge/python-3.10%20%7C%203.11%20%7C%203.12%20%7C%203.13%20%7C%203.14-blue?style=for-the-badge" alt="Python Version"></a>
<a href="https://github.com/hanruihua/ir-sim/actions/workflows/python-version-test.yml"><img src="https://img.shields.io/github/actions/workflow/status/hanruihua/ir-sim/python-version-test.yml?branch=main&style=for-the-badge&label=CI" alt="CI"></a>
<a href="https://codecov.io/gh/hanruihua/ir-sim"><img src="https://img.shields.io/codecov/c/github/hanruihua/ir-sim?style=for-the-badge&color=yellow" alt="Coverage"></a>
<a href="https://ir-sim.readthedocs.io/en/stable/"><img src="https://img.shields.io/badge/docs-online-blue?style=for-the-badge" alt="Docs"></a>
<a href="https://github.com/hanruihua/ir-sim?tab=MIT-1-ov-file"><img src="https://img.shields.io/badge/License-MIT-blue?style=for-the-badge" alt="License"></a>
<a href="https://pepy.tech/project/ir-sim"><img src="https://img.shields.io/pepy/dt/ir-sim?style=for-the-badge" alt="Downloads"></a>
<a href="https://github.com/knmcguire/best-of-robot-simulators?tab=readme-ov-file#robotic-simulators-in-2d"><img src="https://img.shields.io/badge/2D%20Robotics%20Simulators-%F0%9F%A5%87%20Rank%20%231-success?style=for-the-badge" alt="Ranked #1 among 2D Robotics Simulators in best-of-robot-simulators"></a>

</div>

## Contents

- [Overview](#overview)
- [Demonstrations](#demonstrations)
- [Themes](#themes)
- [Installation](#installation)
- [Quick Start](#quick-start)
- [Support](#support)
- [Roadmap](#roadmap)
- [Projects Using IR-SIM](#projects-using-ir-sim)
- [Citation](#citation)

## Overview

**IR-SIM** is an open-source, Python-based, lightweight robot simulator designed for navigation, control, and learning. It provides a simple, user-friendly framework with built-in collision detection for modeling robots, sensors, and environments. Ideal for academic and educational use, IR-SIM enables rapid prototyping of robotics and learning algorithms in custom scenarios with minimal coding and hardware requirements.

## Key Features

- Simulate robot platforms with diverse kinematics, sensors, and behaviors  ([support](#support)). 
- Quickly configure and customize scenarios using straightforward YAML files. No complex coding required.
- Visualize simulations with a lightweight Matplotlib renderer and [customizable color themes](https://ir-sim.readthedocs.io/en/stable/themes.html).
- Support collision detection and customizable behavior policies for each object.
- Suitable for multi-agent and robot-learning research ([Projects](#projects-using-ir-sim)).

## Demonstrations

<table>
<tr>
<td align="center" width="33%">
<img src="https://raw.githubusercontent.com/IR-SIM/ir-sim-gifs/main/behavior/rvo.gif" width="240"/><br/>
<b>Multi-Robot RVO Collision Avoidance</b><br/>
<a href="https://github.com/hanruihua/ir-sim/blob/main/usage/11collision_avoidance/collision_avoidance.py">Source</a>
</td>
<td align="center" width="33%">
<img src="https://raw.githubusercontent.com/IR-SIM/ir-sim-gifs/main/grid_map/grid_map.gif" width="240"/><br/>
<b>Ackermann Robot with 2D LiDAR</b><br/>
<a href="https://github.com/hanruihua/ir-sim/blob/main/usage/10grid_map/grid_map.py">Source</a>
</td>
<td align="center" width="33%">
<img src="https://raw.githubusercontent.com/IR-SIM/ir-sim-gifs/main/grid_map/grid_map_hm3d.gif" width="240"/><br/>
<b>HM3D / MatterPort3D Grid Map</b><br/>
<a href="https://github.com/hanruihua/ir-sim/blob/main/usage/10grid_map/grid_map_hm3d.py">Source</a>
</td>
</tr>
<tr>
<td align="center" width="33%">
<img src="https://raw.githubusercontent.com/IR-SIM/ir-sim-gifs/main/sensors/fov.gif" width="240"/><br/>
<b>Field-of-View Detection</b><br/>
<a href="https://github.com/hanruihua/ir-sim/blob/main/usage/15fov_world/fov_world.py">Source</a>
</td>
<td align="center" width="33%">
<img src="https://raw.githubusercontent.com/IR-SIM/ir-sim-gifs/main/dynamic_random_env/random_obstacles.gif" width="240"/><br/>
<b>Dynamic Random Obstacles</b><br/>
<a href="https://github.com/hanruihua/ir-sim/blob/main/usage/08random_obstacle/dynamic_random.py">Source</a>
</td>
<td align="center" width="33%">
<img src="https://raw.githubusercontent.com/IR-SIM/ir-sim-gifs/main/behavior/orca_world.gif" width="240"/><br/>
<b>200-Agent ORCA via <a href="https://github.com/hanruihua/pyrvo">pyrvo</a></b><br/>
<a href="https://github.com/hanruihua/ir-sim/blob/main/usage/19orca_world/orca_behavior_world.py">Source</a>
</td>
</tr>
<tr>
<td align="center" width="33%">
<img src="https://raw.githubusercontent.com/IR-SIM/ir-sim-gifs/main/grid_map/fog_grid_map.gif" width="240"/><br/>
<b>Fog-of-Map Exploration</b><br/>
<a href="https://github.com/hanruihua/ir-sim/blob/main/usage/24fog_world/fog_grid_map.py">Source</a>
</td>
<td align="center" width="33%">
<img src="https://raw.githubusercontent.com/IR-SIM/ir-sim-gifs/main/robots_obstacles/push_box_keyboard.gif" width="240"/><br/>
<b>Rigid-Body Contact: Pushing Boxes</b><br/>
<a href="https://github.com/hanruihua/ir-sim/blob/main/usage/26push_box_world/push_box_keyboard.py">Source</a>
</td>
<td align="center" width="33%">
<img src="https://raw.githubusercontent.com/IR-SIM/ir-sim-gifs/main/behavior/sfm_world.gif" width="240"/><br/>
<b>Social Force Model Pedestrians</b><br/>
<a href="https://github.com/hanruihua/ir-sim/blob/main/usage/23sfm_world/sfm_world.py">Source</a>
</td>
</tr>
</table>

## Themes

Restyle a scene with one argument or one line of YAML. A theme changes only how the scene is drawn, so the simulated motion and sensor readings stay the same.

```python
env = irsim.make("robot_world.yaml", theme="inkwash")
```

<table>
<tr>
<td align="center" width="25%">
<img src="https://ir-sim.readthedocs.io/en/latest/_images/default.png" width="200" alt="Default theme with green robots and black obstacles on white"/><br/>
<b>default</b>
</td>
<td align="center" width="25%">
<img src="https://ir-sim.readthedocs.io/en/latest/_images/modern.png" width="200" alt="Modern theme with teal robots and white arrows on light gray"/><br/>
<b>modern</b>
</td>
<td align="center" width="25%">
<img src="https://ir-sim.readthedocs.io/en/latest/_images/ocean.png" width="200" alt="Ocean theme with cyan robots and coral goals on a dark background"/><br/>
<b>ocean</b>
</td>
<td align="center" width="25%">
<img src="https://ir-sim.readthedocs.io/en/latest/_images/inkwash.png" width="200" alt="Inkwash theme with dark robots and fading ink trails on warm paper"/><br/>
<b>inkwash</b>
</td>
</tr>
</table>

See the [theme guide](https://ir-sim.readthedocs.io/en/stable/themes.html) to preview the built-in themes, write your own or share one.

## Installation

> **Requires Python >= 3.10**

### pip

```bash
pip install ir-sim
```

Optional extras:

```bash
pip install "ir-sim[keyboard]"  # keyboard control (pynput)
pip install "ir-sim[fast]"      # compiled kernel for faster lidar scans (numba)
pip install "ir-sim[all]"       # all optional features, listed below
```

`ir-sim[all]` installs keyboard control (`pynput`), video export (`imageio[ffmpeg]`), the ORCA group behavior (`pyrvo`), and the compiled lidar kernel (`numba`, except on Intel macOS).

### From source

```bash
git clone https://github.com/hanruihua/ir-sim.git
cd ir-sim
pip install -e .
```

### uv

```bash
git clone https://github.com/hanruihua/ir-sim.git
cd ir-sim
uv sync
```

## Quick Start

A minimal example: a differential-drive robot navigates toward a goal using the built-in `dash` behavior.

```python
import irsim

env = irsim.make(
    "robot_world.yaml"
)  # initialize the environment with the configuration file

for i in range(300):  # run the simulation for 300 steps
    env.step()  # update the environment
    env.render()  # render the environment

    if env.done():
        break  # check if the simulation is done

env.end()  # close the environment
```

YAML Configuration: `robot_world.yaml`

```yaml
world:
  height: 10  # the height of the world
  width: 10   # the width of the world
  step_time: 0.1  # 10Hz calculate each step
  sample_time: 0.1  # 10 Hz for render and data extraction
  offset: [0, 0] # the offset of the world on x and y

robot:
  kinematics: {name: 'diff'}  # omni, omni_angular, diff, acker
  shape: {name: 'circle', radius: 0.2}  # radius
  state: [1, 1, 0]  # x, y, theta
  goal: [9, 9, 0]  # x, y, theta
  behavior: {name: 'dash'} # move toward to the goal directly
  color: 'g' # green
```

For more examples, see the [usage directory](https://github.com/hanruihua/ir-sim/tree/main/usage) and the [documentation](https://ir-sim.readthedocs.io/en).

## Support

| **Category**     | **Features**                                                                                                                                                                            |
| ---------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| **Kinematics**   | Differential Drive mobile Robot · Omnidirectional mobile Robot · Omnidirectional with Angular control · Ackermann Steering mobile Robot                                                 |
| **Sensors**      | 2D LiDAR · 2D FMCW LiDAR · Contact Sensor · FOV Detector                                                                                                                                                 |
| **Geometries**   | Circle · Rectangle · Polygon · Compound · LineString · Binary Grid Map · Fog of Map                                                                                                                |
| **Behaviors**    | dash (move directly toward goal) · RVO (Reciprocal Velocity Obstacle) · ORCA (Optimal Reciprocal Collision Avoidance) · SFM (Social Force Model, per-object and group with social groups) |
| **Collision**    | stop · unobstructed · unobstructed_obstacles · contact                                           |

## Roadmap

| **Feature** | **Status** | **Where** |
| ----------- | ---------- | --------- |
| GPU backend (batched PyTorch) | Experimental | In review before release |
| RL library integration (Gym interface, TorchRL wrappers) | Experimental | [IR-SIM](https://github.com/IR-SIM) organization, in review before release |
| Agent skills for LLM-based scenario construction | Experimental | [IR-SIM](https://github.com/IR-SIM) organization, in review before release |
| Bridges to Isaac Sim, CARLA and Habitat-Sim | Experimental | [IR-SIM](https://github.com/IR-SIM) organization, in review before release |
| 3D simulation: UAVs, robot arms and humanoids | Planned | |

Experimental features work but are still being tested, and their interfaces may change.

## Documentation

- **English:** [https://ir-sim.readthedocs.io/en](https://ir-sim.readthedocs.io/en)
- **Chinese (中文):** [https://ir-sim.readthedocs.io/zh-cn](https://ir-sim.readthedocs.io/zh-cn)

## Projects Using IR-SIM

*If your publication, project, or course uses IR-SIM, we welcome proposals for inclusion via an issue or pull request.*

### Academic Publications

- **[RAL & ICRA 2023]** [rl-rvo-nav](https://github.com/hanruihua/rl_rvo_nav) -- Reinforcement learning-based RVO behavior for multi-robot navigation.
- **[RAL & IROS 2023]** [RDA_planner](https://github.com/hanruihua/RDA_planner) -- Accelerated collision-free motion planner for cluttered environments.
- **[T-RO 2025]** [NeuPAN](https://github.com/hanruihua/NeuPAN) -- Direct point robot navigation with end-to-end model-based learning.
- **[ROBIO 2025]** [MfNeuPAN](https://doi.org/10.1109/ROBIO66223.2025.11377233) -- Proactive end-to-end navigation in dynamic environments using direct multi-frame point constraints.
- **[WCL 2025]** [Robotic Sensor Network: Achieving Mutual Communication Control Assistance With Fast Cross-Layer Optimization](https://doi.org/10.1109/LWC.2024.3502757) -- Cross-layer communication and control optimization evaluated on IR-SIM.
- **[IROS 2026]** [SDLW](https://github.com/williamleong/sdlw) -- Decentralized scalable exploration using sensor-driven Lévy walks for minimal-sensing robot teams.
- **[Sensors 2026]** [PPO-GAT-Follow](https://doi.org/10.3390/s26154711) -- Graph-attention reinforcement learning for robot person following in dense crowds.
- **[TWC 2026]** [Energy-Efficient Federated Edge Learning for Small-Scale Datasets in Large IoT Networks](https://doi.org/10.1109/TWC.2026.3683911) -- Energy-efficient federated edge learning evaluated through IR-SIM autonomous-navigation experiments and CARLA validation.

### Community Projects

- [DRL-robot-navigation-IR-SIM](https://github.com/reiniscimurs/DRL-robot-navigation-IR-SIM) -- Deep reinforcement learning for robot navigation.
- [AutoNavRL](https://github.com/harshmahesheka/AutoNavRL) -- Autonomous navigation using reinforcement learning.
- [IRSIM-3DGS-Bridge](https://github.com/Wayneyujie/IRSIM-3DGS-Bridge) -- A closed-loop bridge from 3D Gaussian Splatting scenes to IR-SIM planning/following and back to Habitat-GS trajectory playback.
- [EdgeVox](https://github.com/nrl-ai/edgevox) -- Offline voice-agent framework with an IR-SIM mobile-navigation backend.

### Courses Using IR-SIM

- **The University of Hong Kong (HKU):** [COMP3356 Robotics](https://www.cs.hku.hk/index.php/programmes/course-offered?infile=2026/comp3356.html)
- **Southern University of Science and Technology (SUSTech):** [CS401 Intelligent Robotics](https://github.com/Intelligent-Robot-Course)

## Citation

If you find IR-SIM useful, please consider starring ⭐ this project and citing our paper:

```bibtex
@inproceedings{han2027irsim,
  title={{IR}-{SIM}: A Lightweight Declarative Simulator for Navigation Learning and Benchmarking},
  author={Ruihua Han and Shuai Wang and Chengyang Li and Rui Gao and Xinyi Wang and Zhe Liu and Guoliang Li and Yupu Lu and Qi Hao and Jia Pan and Hengshuang Zhao},
  booktitle={The Fifteenth International Conference on Learning Representations (ICLR)},
  year={2027},
  url={https://openreview.net/forum?id=VpmBLzRi9r}
}
```

## Contributing

Contributions are welcome! Please see [CONTRIBUTING.md](https://github.com/hanruihua/ir-sim/blob/main/CONTRIBUTING.md) for guidelines.

## Acknowledgement

- [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics)

## License

IR-SIM is released under the [MIT License](https://github.com/hanruihua/ir-sim?tab=MIT-1-ov-file).
