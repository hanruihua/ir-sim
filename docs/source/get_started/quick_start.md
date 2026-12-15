# Quick Start

After you [install IR-SIM](install.rst), save the following two files in the same directory.

**`quick_start.py`**

```python
import irsim

env = irsim.make("robot_world.yaml")
try:
    for _ in range(300):
        env.step()
        env.render()
        if env.done():
            break
    print("Goal reached:", env.robot.arrive)
finally:
    env.end()
```

**`robot_world.yaml`**

```yaml
world:
  height: 10
  width: 10
  step_time: 0.1
  sample_time: 0.1
  offset: [0, 0]

robot:
  kinematics: {name: diff}
  shape: {name: circle, radius: 0.2}
  state: [1, 1, 0]
  goal: [9, 9, 0]
  behavior: {name: dash}
  plot:
    show_trajectory: true
    show_goal: true
```

Run the script from that directory.

```bash
python quick_start.py
```

The window shows a differential-drive robot moving from `(1, 1)` towards `(9, 9)`. The `dash` behavior steers directly towards the goal without avoiding obstacles.

```{image} https://raw.githubusercontent.com/IR-SIM/ir-sim-gifs/main/get_started/quick_start.gif
:alt: Quick-start simulation: a differential-drive robot navigating to its goal
:width: 420px
:align: center
```

Each step advances the clock by 0.1 seconds. The loop stops when the robot arrives or after 30 simulated seconds. For batch runs, pass `headless=True` to `irsim.make()`. You can leave `env.render()` in the loop. To save figures without opening a window, use `display=False`.

## Next steps

- [Make Environment](../usage/make_environment.md): the simulation loop, status control, and dynamic objects in depth.
- [Configure robots and obstacles](../usage/configure_robots_obstacles.md): kinematics, shapes, and multi-object scenes.
- [YAML Configuration](../yaml_config/configuration.md): the full configuration reference with an interactive schema explorer.
