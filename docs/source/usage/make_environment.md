# Make Environment

## Basic simulation loop

Save the YAML as `basic_world.yaml` beside your Python script. The robot uses `dash` to drive towards its goal. The loop ends when the robot arrives, stops or reaches the 300-step limit.

::::{tab-set}
:::{tab-item} Python Script

```python
import irsim

env = irsim.make("basic_world.yaml")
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
:::

:::{tab-item} YAML Configuration

```yaml
world:
  height: 10
  width: 10
  step_time: 0.1
  sample_time: 0.5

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
:::

:::{tab-item} Demonstration

```{image} https://raw.githubusercontent.com/IR-SIM/ir-sim-gifs/main/make_environment/basic_loop.gif
:alt: A single robot running the IR-SIM step, render, and done loop
:width: 400px
:align: center
```
:::
::::

Each `env.step()` advances the clock by `step_time` seconds. Call `env.render()` every step. With the settings above, it draws a frame every five steps (0.5 simulated seconds). By default, `sample_time` equals `step_time`. Choose a whole multiple of `step_time` for predictable frame spacing.

`env.render(interval=0.05)` pauses the GUI for 0.05 seconds per displayed frame. The simulation clock still advances by `step_time`. Call `env.end()` or its alias `env.close()` to finish recording and release resources.

## Environment options

Use `irsim.make("basic_world.yaml")` for an interactive window, `headless=True` for batch runs, or `display=False, save_ani=True` for [offscreen recording](save_animation.md). Keep calling `env.render()` when recording.

### Python options for `irsim.make()`

| Argument | Default | Effect |
| --- | --- | --- |
| `world_name` | `None` | YAML path. When omitted, `demo.py` looks for `demo.yaml`. |
| `projection` | `None` | Start in 2D or pass `"3d"` for a 3D view. |
| `step_mode` | `None` | Use the YAML setting or override it with `"internal"` or `"external"`. |
| `display` | `True` | Set to `False` to hide the window while keeping the figure. |
| `headless` | `False` | Skip the figure and input controls. Rendering, drawing and saving have no effect. `disable_all_plot` is an alias. |
| `save_ani` | `False` | Capture frames on `env.render()` and save the animation on `env.end()`. |
| `seed` | `None` | Pass an integer to give this environment its own random generator. Unseeded environments share one. |
| `log_level` | `"INFO"` | Set the minimum log level, for example `"WARNING"`. |
| `log_file` | `None` | Log to the console only by default. Give each environment its own file path to separate logs. |

:::{dropdown} Display backends and output folders
Offscreen rendering selects Matplotlib's Agg backend when no figure is open. An existing GUI window keeps its backend. For interactive use, IR-SIM looks for a GUI backend if PyCharm or Jupyter supplies a static one. If none loads, check the startup warning for the missing package.

Figures and animations go into `figure/` and `animation/` beside the script, or under the working directory in a notebook or interactive session.
:::

### YAML settings under `world`

| Setting | Default | Effect |
| --- | --- | --- |
| `width`, `height` | `10` each | World dimensions in metres. |
| `offset` | `[0, 0]` | Coordinates of the lower-left corner in metres. |
| `step_time` | `0.1` | Simulated seconds per step. Smaller values give finer motion updates and require more steps. |
| `sample_time` | `step_time` | Simulated seconds between frames. Increase it to draw fewer frames while sensors still update every step. |
| `step_mode` | `internal` | Integrate commands or use `external` to supply states. |
| `control_mode` | `auto` | Use behaviors or commands, or select `keyboard` for [manual control](configure_keyboard_Mouse_control.md). |
| `collision_mode` | `stop` | Choose [how objects respond to collisions](#check-why-the-run-ended). |
| `obstacle_map` | `null` | Load a [grid map](configure_grid_map.md) from an image or generator such as `perlin`. |

In `contact` mode, `gravity` (9.81 m/s²), `friction` (0.5), `restitution` (0) and `drive_tau` (0 s) set the [physics defaults](configure_robots_obstacles.md#physical-properties-and-contact-mode).

See {py:class}`~irsim.env.env_base.EnvBase` for all options and [Multiple environments](multiple_environments.md) for running several scenes together.

## Internal and external step modes

### Drive robots with commands

In the default `internal` mode, `env.step()` uses configured behaviors. Pass an action to control a robot yourself. The [kinematics model](configure_robots_obstacles.md) determines the command format.

- `env.step([1.0, 0.5])` commands the first robot.
- `env.step(action, action_id=2)` targets object ID `2`. You can also pass a name.
- `env.step([a0, a1])` assigns actions in robot order.
- `env.step([a0, a3], action_id=[0, 3])` pairs actions with IDs.
- `env.step({"robot_0": a0, "robot_3": a3})` selects robots by name.

Extra actions produce a warning. Unknown IDs or names raise `ValueError`. IR-SIM moves all objects before updating sensors, so each sensor sees the same scene.

:::{dropdown} Action formats and manual sensor updates
A single `action` can be a list, tuple or NumPy array. Use `obj.id` for `action_id`. Robots normally receive the first IDs. With several actions and one starting ID, assignment continues in object order.

When moving several objects manually, call `obj.step(action, sensor_step=False)` for each one, then `obj.sensor_step()` for each sensor owner. For a single object, `sensor_step=True` is the default. A geometry query after a move rebuilds the spatial index on demand.
:::

### Supply states from another system

Set `world.step_mode` in YAML or override it with `irsim.make(..., step_mode="external")`. For each update, supply the state and velocity before calling `env.step()`.

```python
env = irsim.make("basic_world.yaml", step_mode="external")
try:
    env.robot.set_state([1.1, 1.0, 0.0])
    env.robot.set_velocity([1.0, 0.0])
    env.step()
finally:
    env.end()
```

An external step updates geometry, sensors, trajectories, status and the clock. It skips behaviors and kinematics. Passing an action raises `ValueError`. To refresh sensors and status after manual edits without advancing time, call `env.refresh()`.

## Environment control and status

### Check why the run ended

`env.done()` returns `True` when **every robot** has either arrived or set its stop flag. Use `env.done(mode="any")` to finish as soon as one robot meets either condition. Both return `False` in scenes without robots, so keep a step limit.

Check `robot.arrive` for success and `robot.collision` for a collision. The world's `collision_mode` determines what happens when objects meet.

- `stop` (default) stops objects that hit a blocking object. Other robots can continue.
- `unobstructed` reports collisions and lets objects keep moving.
- `unobstructed_obstacles` lets obstacles keep moving while robots can stop.
- `contact` resolves overlaps and reports forces through `obj.contact`. See [Physical properties and contact mode](configure_robots_obstacles.md#physical-properties-and-contact-mode).

### Pause and customize the display

Use `env.pause()` and `env.resume()` to control execution. Read `env.time` for simulated seconds and `env.status` for the current display label. Setting `world.status` only changes the initial label.

The title shows time and status by default. Call `env.set_title("Navigation")` to replace it, or set `world.plot.show_title` to `false` to hide it.

:::{dropdown} Runtime status labels and title settings
- `Running` and `Running (keyboard)` indicate automatic and keyboard control.
- `Pause` suspends stepping. `Pause (Debugging)` indicates single-step debugging with F5.
- `Arrived` means all robots reached their goals. `Collision` indicates a robot collision.
- `Reset`, `Reload`, `Save Figure` and `Quit` indicate the corresponding operations.

Under `world.plot`, `show_title` controls the title and `no_axis: true` hides the axes. To update the title during a run, call `env.set_title(f"Time {env.time:.1f} s")` before rendering.

```yaml
world:
  plot:
    show_title: true
    no_axis: false
```
:::

### Reset or reload a scene

- `env.reset()` restores initial object states.
- `env.reset(random=True)` resamples random elements from the cached configuration. Call `env.set_random_seed(42)` before resetting to repeat a sample.
- `env.reload()` reads edits from disk. Pass a new YAML path to switch scenes.

The seed controls scene sampling, motion noise and sensor noise. `irsim.util.random.set_seed()` reseeds the active generator. Seed separate generators such as `np.random` or Python's `random` independently.

## Exchange simulation messages

`env.get_msg()` returns a {py:class}`~irsim.msg.WorldState` snapshot. Later steps leave the copy unchanged. You can use it without ROS.

```python
msg = env.get_msg()
print(msg.header.seq, msg.header.stamp)  # step count and simulated seconds
robot = msg.robots[0]
print(robot.odom.pose.pose.position.x)
print(robot.odom.twist.twist.linear.x)
if robot.scan is not None:
    print(robot.scan.ranges)

payload = msg.to_dict()  # nested dictionaries, lists and scalars
```

- `robot.odom` holds {py:class}`~irsim.msg.Odometry`. A ROS bridge maps `ros_type` hints to native ROS 1 or ROS 2 messages and publishes `/tf`, `/tf_static` and `/clock`.
- `robot.scans` holds all LiDAR readings. `robot.scan` is the first {py:class}`~irsim.msg.LaserScan`, or `None`. All beams share a timestamp (`time_increment=0`). Angles are nominal even with noise. Use `sensor.get_scan()` for extra fields such as radial velocity.
- A missed beam reports `range_max` by default. With `env.get_msg(use_inf=True)`, a miss gives `+inf` and a return below `range_min` gives `-inf`.
- In `contact` mode, each object reports `contact_force`, `contacts`, `contact_time` and `air_time`.

:::{dropdown} ROS frames, scan fields and contact records
- `robot.odom.ros_type` is `"nav_msgs/Odometry"`. The bridge chooses the ROS version and converts the timestamp and sequence number to its header format. Frames include `world`, `base_link` and sensor frames.
- `scan_time` is the scan interval in seconds. `time_increment` is zero because all beams use one scene snapshot. `intensities` is empty when unavailable. With angular noise, the cast directions vary around the nominal angles.
- `ranges` uses finite sensor values by default. `use_inf=True` follows REP 117 for missing and too-close returns. Use `env.get_lidar_scan()` or `sensor.get_scan()` for target velocity, FMCW radial velocity and validity flags where supported.
- Each {py:class}`~irsim.msg.ContactState` records the partner, point, normal, depth and force.
:::

Use `env.receive_msg()` to apply planar pose and body-frame velocity from a world snapshot, an object snapshot or a single odometry message. For example, copy the first robot's odometry between two environments.

```python
odom = source_env.get_msg().robots[0].odom
updated = env.receive_msg(odom, object_name=env.robot.name)
assert updated == 1
```

World snapshots match objects by name first, then ID. Standalone odometry targets the primary robot unless you pass `object_name` or `object_id`. IR-SIM validates all updates before applying them. Goals, sensor configuration and the clock stay local. To batch updates, pass `refresh=False` and call `env.refresh()` once at the end.

`env.receive_msg()` accepts {py:class}`~irsim.msg.WorldState`, {py:class}`~irsim.msg.ObjectState` and IR-SIM or native ROS odometry. It refreshes geometry, local sensors, collisions and arrival flags by default.

For a bridge, {py:meth}`~irsim.msg.Odometry.from_object` captures odometry, {py:meth}`~irsim.msg.Odometry.from_msg` converts a native message and {py:meth}`~irsim.msg.Odometry.to_state_velocity` returns `(state, velocity)` without changing the object. See the complete example in `usage/25msg_world/`.

## Dynamic object management

Create objects with the same [parameters as in YAML](../yaml_config/configuration.md). Add them with `env.add_object(obj)` or `env.add_objects(objects)` before stepping the environment. Each name must be unique.

```python
robot = env.create_robot(
    name="courier",
    kinematics={"name": "diff"},
    shape={"name": "circle", "radius": 0.2},
    state=[1, 8, 0],
    goal=[8, 8, 0],
    behavior={"name": "dash"},
)
obstacle = env.create_obstacle(
    name="pillar",
    shape={"name": "circle", "radius": 0.5},
    state=[5, 2, 0],
)
env.add_objects([robot, obstacle])
```

Both factories accept `kinematics` and `shape` dictionaries, `state` and `goal` lists, and optional `color`, `name` and `goal_threshold` values. Duplicate names raise `ValueError` when added. See [robot parameters](configure_robots_obstacles.md#important-parameters-explained) and {py:class}`~irsim.world.object_base.ObjectBase`.
