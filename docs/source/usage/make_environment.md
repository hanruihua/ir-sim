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

`env.render(interval=0.05)` lets the GUI process events for 0.05 seconds per displayed frame. This delay leaves the simulation clock unchanged. Call `env.end()` or its Gym-compatible alias `env.close()` to finish recording and release resources.

## Environment options

Use `irsim.make("basic_world.yaml")` for an interactive window, `headless=True` for batch runs, or `display=False, save_ani=True` for [offscreen recording](save_animation.md). Keep calling `env.render()` when recording.

### Python options for `irsim.make()`

| Argument | Default | Effect |
| --- | --- | --- |
| `world_name` | `None` | Path to the YAML file. In `demo.py`, calling `irsim.make()` looks for `demo.yaml` beside the script. |
| `projection` | `None` | Start in 2D or pass `"3d"` for a 3D view. |
| `step_mode` | `None` | Use the YAML setting or override it with `"internal"` or `"external"`. |
| `display` | `True` | Set to `False` to hide the window while keeping the figure. |
| `headless` | `False` | Skip the figure and input controls. Rendering, drawing and saving have no effect. `disable_all_plot` is an alias. |
| `save_ani` | `False` | Capture frames on `env.render()` and save the animation on `env.end()`. |
| `seed` | `None` | Pass an integer to give this environment its own random generator. Unseeded environments share one. |
| `log_level` | `"INFO"` | Set the minimum log level, for example `"WARNING"`. |
| `log_file` | `None` | Each environment logs to the console independently. Pass a file path to save its logs as well. |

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

- `env.step([1.0, 0.5])` commands the first object, usually the first robot.
- `env.step(action, action_id=2)` targets object ID `2`. You can also pass a name.
- `env.step([a0, a1])` commands the first two objects in `env.objects`.
- `env.step([a0, a3], action_id=[0, 3])` pairs actions with IDs.
- `env.step({"robot_0": a0, "robot_3": a3})` selects robots by name.

IR-SIM warns if the action and target counts differ and ignores unmatched entries. Unknown IDs or names raise `ValueError`. All objects move before sensors update, so every sensor sees the same scene.

:::{dropdown} Action formats and manual sensor updates
Use a flat list, tuple or NumPy array for one action. To send it to several objects, pass their IDs or names as a list in `action_id`. With several actions and one starting ID (`obj.id`), assignment continues in object order.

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
- `env.reset(random=True)` rebuilds the scene from the cached configuration, resampling random poses and shapes. Call `env.set_random_seed(42)` before each reset to repeat a sample.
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

- `robot.odom` holds {py:class}`~irsim.msg.Odometry` with the robot's pose and body-frame velocity.
- `robot.scans` holds all LiDAR readings. `robot.scan` is the first {py:class}`~irsim.msg.LaserScan`, or `None` if the robot has no LiDAR.
- A missed beam reports `range_max` by default. With `env.get_msg(use_inf=True)`, a miss gives `+inf` and a return below `range_min` gives `-inf`.
- In `contact` mode, each object reports `contact_force`, `contacts`, `contact_time` and `air_time`.

:::{dropdown} ROS frames, scan fields and contact records
- A ROS bridge maps hints such as `robot.odom.ros_type == "nav_msgs/Odometry"` to ROS 1 or ROS 2 messages, converts the timestamp and sequence number, and publishes `/tf`, `/tf_static` and `/clock`. Frames include `world`, `base_link` and sensor frames.
- `scan_time` reports the configured scan interval in seconds. IR-SIM updates LiDAR every step and samples all beams together (`time_increment=0`). Angles remain nominal even when noise changes the beam directions. `intensities` is empty when unavailable.
- `use_inf=True` follows REP 117. For fields outside `sensor_msgs/LaserScan`, such as target velocity, FMCW radial velocity or validity flags, use `env.get_lidar_scan()` or `sensor.get_scan()`.
- Each {py:class}`~irsim.msg.ContactState` records the partner, point, normal, depth and force.
:::

`env.receive_msg()` applies planar pose and body-frame velocity from a {py:class}`~irsim.msg.WorldState`, an {py:class}`~irsim.msg.ObjectState` or an IR-SIM or native ROS odometry message. This example copies the first robot's odometry between two environments.

```python
odom = source_env.get_msg().robots[0].odom
updated = env.receive_msg(odom, object_name=env.robot.name)
assert updated == 1
```

World snapshots match objects by name first, then ID. Standalone odometry targets the primary robot unless you pass `object_name` or `object_id`. A stationary Ackermann robot keeps its steering angle because its yaw rate is zero.

IR-SIM validates all updates before applying them, then refreshes geometry, local sensors, collisions and arrival flags. Goals, configuration and the clock stay local. To batch updates, pass `refresh=False` and call `env.refresh()` once at the end.

For a bridge, {py:meth}`~irsim.msg.Odometry.from_object` captures odometry, {py:meth}`~irsim.msg.Odometry.from_msg` converts a native message and {py:meth}`~irsim.msg.Odometry.to_state_velocity` returns `(state, velocity)` without changing the object. See the complete example in `usage/25msg_world/`.

## Dynamic object management

You can add objects before or during a run. Create them with the same [parameters as in YAML](../yaml_config/configuration.md), then call `env.add_object(obj)` or `env.add_objects(objects)` between steps.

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

Both factories accept `kinematics` and `shape` dictionaries, `state` and `goal` lists, and optional `color`, `name` and `goal_threshold` values. For a fixed obstacle, omit `kinematics` and `mass` or pass `kinematics={"name": "static"}`. Duplicate names raise `ValueError` when added. See [robot parameters](configure_robots_obstacles.md#important-parameters-explained) and {py:class}`~irsim.world.object_base.ObjectBase`.
