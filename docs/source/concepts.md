# Concepts

`irsim.make()` reads the `world`, `robot` and `obstacle` blocks from a [YAML scene](yaml_config/configuration.md). It builds a `World` and its objects inside an environment (`EnvBase`). You can reuse the same file across experiments.

```text
Environment
├── World      → clock, bounds, map, collision mode
└── Objects    → robots and obstacles
    ├── State, shape and kinematics
    ├── Behavior and goal
    └── Sensors
```

## The environment

In a typical [simulation loop](usage/make_environment.md), call these methods in order.

1. `env.step()` applies actions or behaviors, moves objects, updates sensors, advances the clock and fog map, then checks arrival and collisions.
2. `env.render()` draws the scene with Matplotlib when a frame is due.
3. `env.done()` returns `True` once every robot has arrived or has its stop flag set. Check `robot.arrive` for success.

Repeat until the run ends, then call `env.end()` to save any requested animation and release resources.

Between runs, `env.reset()` restores initial states and `env.reload()` rereads the YAML file.

## The world

The `world` block sets the size (`width`, `height`), origin (`offset`), optional occupancy grid (`obstacle_map`) and collision response (`collision_mode`). The clock advances by `step_time` seconds per step. Set `sample_time` to draw frames less often.

IR-SIM uses [Shapely](https://shapely.readthedocs.io/) geometry and a spatial index to find nearby objects for collision checks.

## Objects: robots and obstacles

Robots and obstacles share the same state, shape and motion models. Both can have goals, but only robots count towards `env.done()`. By default, an object arrives when its distance to the goal falls below `goal_threshold` (0.1 m).

The shape defines the footprint for drawing and collision checks. Choose `circle`, `rectangle`, `polygon` or `linestring`, or use `compound` to fix several parts to one object. Objects without kinematics are static by default. Give one a finite `mass` to let robots push it in `contact` mode.

### State and action conventions

Write states and actions as lists in YAML. Python stores them as column arrays. Positions are in metres, angles in radians and rates in metres or radians per second.

| Kinematics | State | Action |
| --- | --- | --- |
| `diff` | `[x, y, theta]` | `[linear, yaw_rate]` |
| `omni` | `[x, y, theta]` | Body-frame `[forward, lateral]` with fixed heading |
| `omni_angular` | `[x, y, theta]` | Body-frame `[forward, lateral, yaw_rate]` |
| `acker` | `[x, y, theta, steer]` | `[linear, steering_angle]` in `steer` mode or `[linear, steering_rate]` in `angular` mode |

See [Configure robots and obstacles](usage/configure_robots_obstacles.md) for examples and the YAML reference for {ref}`velocity limits <p-o-vel-min>`.

## Behaviors: deciding what to do

A behavior generates a command at each step. `dash` drives towards a goal without avoiding obstacles. `rvo` (reciprocal velocity obstacles) and `sfm` (social force model) account for nearby objects. Groups can use `orca` (optimal reciprocal collision avoidance) or `sfm`. You can also pass commands to `env.step(action)` or [register a behavior](usage/configure_behavior.md).

## Sensors: perceiving the world

IR-SIM updates sensors after moving all objects. A 2D LiDAR measures range. An FMCW LiDAR also measures radial velocity per beam. In `contact` mode, `obj.contact` reports contact partners, forces and duration.

Use `obj.get_fov_detected_objects()` to list objects in the [field of view](usage/configure_sensor.md). Set `fov` in radians and `fov_radius` in metres, or use the LiDAR angle and range defaults. The field of view sees through other objects; `obj.get_lidar_detected_objects()` lists only the objects a LiDAR beam reaches.

## Where to go next

- {doc}`Getting Started <get_started/index>`
- {doc}`User Guide <usage/index>`
- {doc}`Configuration <yaml_config/configuration>`
- {doc}`API Reference <api/index>`
