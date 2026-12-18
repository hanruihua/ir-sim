# Configure robots and obstacles

## Robot Configuration Parameters

Save the YAML as `robot_world.yaml` and run the Python script beside it. Reuse the script for the obstacle and multi-robot examples by replacing the YAML.

::::{tab-set}

:::{tab-item} Python Script
```python
import irsim

env = irsim.make("robot_world.yaml")

for i in range(1000):
    env.step()
    env.render(0.05)

    if env.done():
        break

env.end()
```
:::

:::{tab-item} YAML Configuration
```yaml
world:
  height: 10 
  width: 10   

robot:
  kinematics: {name: 'diff'}  
  shape: {name: 'circle', radius: 0.2}  
  state: [1, 1, 0]  
  goal: [9, 9, 0] 
  behavior: {name: 'dash'}
  plot:
    show_trajectory: True
    show_goal: True
```
:::

:::{tab-item} Demonstration

```{image} https://raw.githubusercontent.com/IR-SIM/ir-sim-gifs/main/get_started/quick_start.gif
:alt: Differential-drive robot moving from its start pose to its goal
:width: 400px
:align: center
```
:::

::::

### Important Parameters Explained

Choose a motion model for `kinematics`. The second component of an Ackermann command depends on its `mode`.

| Kinematics | Control Input | Typical Use | Can Rotate in Place? |
|------------|---------------|-------------|----------------------|
| `omni`     | `[forward, lateral]` - body-frame velocity | Holonomic robots, drones | ✗ No |
| `omni_angular` | `[forward, lateral, yaw_rate]` - body-frame velocity + yaw | Holonomic robots with rotation | ✓ Yes |
| `diff`     | `[v, ω]` - linear & angular velocity | Two-wheeled robots | ✓ Yes |
| `acker` | Linear speed and steering angle (`steer`) or steering rate (`angular`) | Cars | ✗ No |

| Parameter | How to use it |
| --- | --- |
| `shape` | Specify a `circle` with `radius`, a `rectangle` with `length` and `width`, or a `polygon` or `linestring` with `vertices`. Use `compound` for multiple parts. |
| `state`, `goal` | Set the starting and target poses as `[x, y, theta]`. Ackermann states also include the steering angle. |
| `goal_threshold` | A robot arrives when the goal error falls below this value (default 0.1). |
| `arrive_mode` | `position` (default) checks distance in metres. `state` includes the wrapped heading error in radians when the goal specifies an angle. |
| `behavior` | `dash` drives towards the goal. Without a behavior or command, a driven robot stays still. Pass your controller's command to `env.step(velocity)`, as in [RDA-planner](https://github.com/hanruihua/RDA-planner). |
| `plot` | Set `show_goal` or `show_trajectory` to display the target or path. See {py:meth}`~irsim.world.object_base.ObjectBase.plot`. |
| `color` | Override the default for the object's role and kinematics. |
| `name` | Give the object a unique name to address it in `env.step()`. |

A `compound` shape moves as one body. Each circle, rectangle or polygon part shares the object's color and has a local `pose: [x, y, theta]`, defaulting to `[0, 0, 0]`. By default, `show_trajectory` draws a line as wide as the body's local y extent, centered on its midpoint. Use `show_trail` for snapshots of the full shape, including gaps and concave outlines.

Set `noise: true` under `kinematics` to add Gaussian motion noise. See the [YAML reference](../yaml_config/configuration.md) for noise settings and [Make Environment](make_environment.md) for the simulation loop and stopping conditions.

## Obstacle Configuration Parameters

Obstacles use the same motion and shape parameters as robots. Here, the robot runs into the circle at `(5, 5)`. With the default `stop` mode, `env.done()` becomes true even though `env.robot.arrive` is false.

::::{tab-set}

:::{tab-item} YAML Configuration

```yaml
world:
  height: 10 
  width: 10   

robot:
  kinematics: {name: 'diff'}  
  shape: {name: 'circle', radius: 0.2}  
  state: [1, 1, 0]  
  goal: [9, 9, 0] 
  behavior: {name: 'dash'}
  plot:
    show_trajectory: True
    show_goal: True

obstacle:
  - shape: {name: 'circle', radius: 1.0}  # radius
    state: [5, 5, 0]  
  
  - shape: {name: 'rectangle', length: 1.5, width: 1.2}  # length, width
    state: [6, 5, 1] 

  - shape: {name: 'linestring', vertices: [[5, 5], [4, 0], [1, 6]] }  # vertices
    state: [0, 0, 0] 
    unobstructed: True

  - shape:
      name: 'polygon'
      vertices: 
        - [4.5, 4.5]
        - [5.5, 4.5]
        - [5.5, 5.5]
        - [4.5, 5.5]
```
:::

:::{tab-item} Demonstration
:selected:

```{image} https://raw.githubusercontent.com/IR-SIM/ir-sim-gifs/main/robots_obstacles/robot_obstacle.gif
:alt: A differential-drive robot stops at a circular obstacle
:width: 400px
:align: center
```
:::
::::


### Important Parameters Explained

Set `unobstructed: true` to make other objects ignore this obstacle in collision checks and LiDAR scans. The obstacle can still detect collisions itself. It takes no part in contact resolution.

In [contact mode](#physical-properties-and-contact-mode), give a passive obstacle a finite `mass` (kg) to make it pushable. Its default color changes from black to orange (`#E69F00`). `friction` controls sliding resistance, `inertia` controls how easily it turns and `restitution` controls bounce.

The `robot` and `obstacle` blocks set each object's `role`. Both can use kinematics and behaviors, but only robots count towards `env.done()`. Driven robots default to green (`#009E73`, or `#117733` for `acker`). Static obstacles and driven obstacles default to black.

:::{warning}
Keep the robot's starting footprint clear of obstacles to avoid an immediate collision.
:::

## Physical Properties and Contact Mode

Set `world.collision_mode` to `contact` to let robots push objects. IR-SIM separates overlapping bodies along the contact normal after each internal step. External steps skip contact resolution. To reduce the risk of crossing a thin wall between checks, keep `speed * step_time` below the robot's radius.

### What determines whether a robot can push a box?

A robot can push a box when its traction covers the ground friction of the box and any boxes ahead of it. Both traction and ground friction equal `friction * mass * gravity`. With equal friction, a 1 kg robot can push a combined load of up to 1 kg. A heavier load or a wall can stall the robot.

- `mass` defaults to 1 kg for driven objects and infinity for passive ones. Set a finite mass to make a passive body pushable. Static objects and grid maps stay fixed.
- `friction` defaults to 0.5. A released box slows by `friction * gravity`, or 4.905 m/s² at the default gravity of 9.81 m/s². The same limit applies to a robot's acceleration and braking.
- `inertia` determines how much an off-center push turns a body. IR-SIM {ref}`computes it from shape and mass <p-o-inertia>` unless you specify a value in kg·m².
- `restitution` controls how much passive bodies bounce. The solver averages the two coefficients, from 0 (no bounce) to 1 (elastic).
- `drive_tau` sets the drive response time in seconds. Zero disables lag. Override it per robot with `kinematics: {name: diff, tau: 0.2}`. The traction limit still applies.

:::{dropdown} Contact examples and per-object settings
Set `gravity`, `friction`, `restitution` and `drive_tau` under `world`. Objects can override `friction`, `restitution` and `kinematics.tau`. In a group, supply `mass`, `friction`, `inertia` or `restitution` as a list in object order.

- **Braking** — At the default friction and gravity, speed changes by at most 0.4905 m/s per 0.1 s step. A robot travelling at 1 m/s takes three steps to stop with zero drive lag. With `friction: 0` a passive body coasts and a robot has no traction.
- **Sliding** — A passive box pressed against a wall slides when the push falls outside the friction cone. Its half-angle is the arctangent of the mean friction coefficient (about 27° for 0.5). A driven robot can move along the wall.
- **Turning** — A robot holds its heading while pushing. If blocked, an off-center contact can turn it. Ground friction slows a spinning passive body.
- **Impact** — In a centered collision between two passive or two driven bodies, each moves in inverse proportion to its mass during separation. With zero friction and restitution, a 1 kg box moving at 1 m/s hits a stationary 3 kg box head-on. Both then move at 0.25 m/s.
- **Bounce** — A passive body separates from its partner at their approach speed times the mean restitution. For example, a stationary frictionless disc struck head-on by a robot moving at 1 m/s leaves at 2 m/s if both have `restitution: 1`. A stalled robot cannot bounce a load it cannot push.
:::

### Read contact data

Resolved contacts leave `robot.collision` false. A stalled robot can remain in contact without reaching its goal, so keep a step limit in the loop.

- `obj.contact.in_contact`, `obj.contact.partners` and `obj.contact.force` report whether the object is touching anything, which objects it touches and the total force in newtons in the world frame.
- `obj.contact.reports` lists `other`, `point`, `normal` (towards this object), `depth` and `force` for each contact. `env.contacts` holds the raw pairs.
- `obj.contact.started` and `obj.contact.ended` mark transitions. `obj.contact.contact_time` and `obj.contact.air_time` measure how long the current state has lasted.
- Add `sensors: [{type: contact2d}]` to draw contact points and force lines. See [Configure Sensors](configure_sensor.md).

The solver estimates force from the contact impulse. A steady push reports the load's ground friction, and a stalled robot reports its traction limit. The resulting velocities feed LiDAR, RVO, SFM and [message snapshots](make_environment.md#exchange-simulation-messages).

### Compare three loads

Save the scene as `push_box_world.yaml`. Each robot has a mass of 1 kg. The script prints how far each box moves.

::::{tab-set}

:::{tab-item} Python Script

```python
import irsim

env = irsim.make("push_box_world.yaml")
boxes = env.obstacle_list[:3]

for _ in range(200):
    env.step()
    env.render(0.02)

for robot, box in zip(env.robot_list, boxes, strict=True):
    print(f"{box.name} ({box.mass:g} kg) moved {box.state[0, 0] - 3:.2f} m")

env.end(3)
```
:::

:::{tab-item} YAML Configuration

```yaml
world:
  height: 12
  width: 12
  step_time: 0.1
  collision_mode: 'contact'   # touching objects push each other apart by mass

robot:
  - number: 3
    distribution: {name: 'manual'}
    kinematics: {name: 'diff'}
    shape: [{name: 'circle', radius: 0.3}]
    mass: 1.0
    state: [[1, 2, 0], [1, 6, 0], [1, 10, 0]]
    goal: [[11.5, 2, 0], [11.5, 6, 0], [11.5, 10, 0]]
    behavior: {name: 'dash'}
    vel_max: [1.0, 1.0]

obstacle:
  - number: 3
    distribution: {name: 'manual'}
    shape: [{name: 'rectangle', length: 0.8, width: 0.8}]
    state: [[3, 2, 0], [3, 6, 0], [3, 10, 0]]
    mass: [0.25, 2.0, 1.0]      # a finite mass makes an obstacle pushable (drawn in orange)

  - shape: {name: 'rectangle', length: 0.4, width: 11}   # no mass: immovable wall
    state: [10.5, 6, 0]
```
:::

::::

The 0.25 kg and 1 kg boxes move at the robots' speed until the wall stops them. The 2 kg box stalls its robot. The full example in `usage/26push_box_world/` displays forces and prints contact reports when contact begins or ends. Run `push_box_keyboard.py` there with `push_box_keyboard.yaml` for keyboard control.

The solver in {py:mod}`irsim.lib.algorithm.contact` uses the separating axis theorem to test convex pieces, including circles, compound parts, line segments and grid-map boundaries. It triangulates non-convex polygons.

## Advanced Configurations for Multiple Robots and Obstacles

Start each group with a YAML list item (`-`) and set `number` to the group size. Use `distribution: {name: manual}` to supply individual poses or `distribution: {name: random}` to sample them. See the [YAML reference](../yaml_config/configuration.md) for distribution options.

Set `color: cycle` to assign successive colors from the active [theme](../themes.rst), or provide a list of colors. To change the default theme's cycle, set `palette_param.cycle` in {py:mod}`irsim.config.palette_param` before calling `irsim.make()`.

::::{tab-set}

:::{tab-item} YAML Configuration

```yaml
world:
  height: 10  # the height of the world
  width: 10   # the width of the world

robot:
  - number: 2
    distribution: {name: 'manual'}
    kinematics: {name: 'diff'}
    shape: 
      - {name: 'circle', radius: 0.2}  # radius
    state: 
      - [1, 1, 0]  
      - [2, 1, 0]
    goal:
      - [9, 9, 0] 
      - [9, 2, 0]
    behavior:
      - {name: 'dash'}
      - {name: 'dash'}
    color: 'cycle'   # one palette color per robot, in order
  
  - number: 4
    distribution: {name: 'random'}
    color: ['#E69F00', '#CC79A7', '#56B4E9', '#D55E00']   # Okabe-Ito colors after the first group's
    kinematics: {name: 'diff'}
    shape: 
      - {name: 'circle', radius: 0.2}  # radius


obstacle:
  - number: 4
    distribution: {name: 'manual'}
    state: [[4, 8], [1, 3], [1, 0], [5, 2]]
    shape:
      - {name: 'circle', radius: 0.2}  # radius
      - {name: 'circle', radius: 0.1}  # radius
```

:::

:::{tab-item} Demonstration
:selected:

```{image} https://raw.githubusercontent.com/IR-SIM/ir-sim-gifs/main/robots_obstacles/multi_objects.gif
:alt: Two groups of differential-drive robots sharing a world with four obstacles
:width: 400px
:align: center
```
:::
::::

## Advanced Configuration for Custom Kinematics

If the built-in models (`diff`, `omni`, `omni_angular`, `acker`) do not match your robot, register your own kinematics handler. Subclass `KinematicsHandler` (or one of the built-in handlers), add any parameters your model needs to `__init__`, and register it with `@register_kinematics`:

```python
import numpy as np
from irsim.lib import register_kinematics
from irsim.lib.handler.kinematics_handler import DifferentialKinematics


@register_kinematics("slip_diff")
class SlipDiffKinematics(DifferentialKinematics):
    """Differential drive whose wheels slip: only part of the commanded speed reaches the ground."""

    def __init__(self, name, noise=False, alpha=None, ratio=0.8):
        super().__init__(name, noise, alpha)
        self.ratio = ratio  # fraction of the commanded linear speed that is achieved

    def step(self, state, velocity, step_time):
        achieved = np.array(velocity, dtype=float)
        achieved[0, 0] *= self.ratio
        return super().step(state, achieved, step_time)
```

Any key under `kinematics` other than `name`, `noise`, `alpha`, and the built-in drive lag `tau` is passed to the handler's `__init__`, so the model's parameters are set directly in YAML:

```yaml
robot:
  - kinematics: {name: 'slip_diff', ratio: 0.8}
    shape: {name: 'circle', radius: 0.2}
    state: [1, 1, 0]
```

:::{important}
The module that defines the handler must be imported before `irsim.make()` so the registration runs. An unknown `name` raises `NotImplementedError`, and a key the handler does not accept raises `TypeError`, so typos in either are reported immediately.
:::
