# Configure Sensors for the robot

Robots can carry sensors for environment perception. IR-SIM provides a 2D LiDAR (`lidar2d`), a simplified 2D FMCW LiDAR (`fmcw_lidar2d`, with per-beam radial velocity) and a contact sensor (`contact2d`, for the `contact` collision mode), plus an optional field-of-view (FOV) region; all are attached per object in the YAML file. This page shows how to configure them and tune noise.

## LiDAR Configuration Parameters

The YAML configuration file and Python Script below shows an example of a robot with a 2D LiDAR sensor:

::::{tab-set}

:::{tab-item} Python Script

```python
import irsim

env = irsim.make()

for i in range(1000):
    env.step()
    env.render(0.05)

    if env.done():
        break

env.end()
```

:::

:::{tab-item} YAML Configuration

YAML file (same name as the python script):

```yaml
world:
  height: 10
  width: 10
  step_time: 0.1
  sample_time: 0.1
  offset: [0, 0]
  collision_mode: 'stop'
  control_mode: 'auto'

robot:
  - kinematics: {name: 'diff'}
    shape: {name: 'circle', radius: 0.2}
    state: [1, 1, 0]
    goal: [9, 9, 0]
    behavior: {name: 'dash'}

    sensors:
      - name: 'lidar2d'
        range_min: 0
        range_max: 5
        angle_range: 3.14 
        number: 200
        noise: False
        std: 0.2
        angle_std: 0.01
        offset: [0.1, 0.1, 0.5]
        plot:
          alpha: 0.3
      
obstacle:
  - shape: {name: 'circle', radius: 1.0, center: [1, 1]}
    state: [5, 5, 0]
    unobstructed: True
  
  - shape: {name: 'rectangle', length: 1.5, width: 1.2}
    state: [6, 5, 1]
  
  - shape: {name: 'linestring', vertices: [[10, 5], [4, 0]]}
    state: [0, 0, 0]

  - shape: {name: 'linestring', vertices: [[4, 0], [6, 7]]}
    state: [0, 0, 0]
    unobstructed: True
    plot:
      obj_linestyle: '--'
```

:::

:::{tab-item} Demonstration
:selected:

```{image} https://raw.githubusercontent.com/IR-SIM/ir-sim-gifs/main/sensors/lidar2d.gif
:alt: Select Parameters
:width: 400px
:align: center
```
:::
::::

```{tip}
Update order

The environment updates sensors after all objects have moved in a step. This avoids temporal skew in readings. If you control objects manually, either pass `sensor_step=True` to `ObjectBase.step(...)` or call `obj.sensor_step()` after updating object states.
```

### Detecting objects with the LiDAR

`obj.get_lidar_detected_objects()` lists the objects that a beam of the last scan ends on, and `obj.lidar_detect_object(other)` tests a single one. The beams stop at the first object in their way, so an object hidden behind another one is not detected. Range noise does not change the result, and both functions work with `lidar2d` and `fmcw_lidar2d` sensors.

```python
for obs in env.robot.get_lidar_detected_objects():
    print(f"The lidar of the robot detects {obs.name}.")

if env.robot.lidar_detect_object(env.obstacle_list[0]):
    print("The first obstacle is in sight.")
```

### Batched scanning and accuracy

IR-SIM loads the batch caster and its optional Numba dependency on the first `lidar2d` scan. Worlds without LiDAR skip this startup cost.

All ordinary `lidar2d` sensors of an environment are cast together in one batched pass: the first one to step after objects move casts every lidar, and the others read their scans from that pass. It uses the same polygon and map boundaries as individual scans. NumPy is always available; installing `ir-sim[fast]` adds a compiled Numba kernel, which is then used automatically. `ir-sim[all]` skips Numba on Intel macOS, where it has no prebuilt wheels, and if an installed Numba cannot compile the kernel, IR-SIM warns once and scans with NumPy.

Batched scans are bit-for-bit identical to individual scans, with either kernel: ranges, beam coordinates, target velocities, the `valid` mask, range limits and seeded sensor-noise order, including scenes that mix ordinary and FMCW LiDAR. Range noise applies only to hits, while misses remain at `range_max`. After you move an object manually with `robot.step(action)` or `obstacle.set_state(...)`, the next sensor step rebuilds the geometry tree and that lidar casts alone; the next lidar stepped with nothing moved in between casts all lidars together again. A loop that moves each robot and scans therefore casts one lidar per move, and moving many objects before scanning costs one batched pass. Repeated sensor steps reuse the scan while the scene is unchanged and apply fresh range noise each time. Sensors with angular noise, scans near numerical boundaries, such as tangencies, segment endpoints, maximum range or tied target distances, and lidars stepped from a pose other than their carrier's use the per-sensor reference path. Regression tests check the bit-for-bit match with individual scans, and compare both with independent GEOS intersections at an absolute range tolerance of `1e-9` metres.

The NumPy broad phase processes candidates in bounded chunks to avoid memory spikes on large maps. After `obj.set_original_geometry(...)`, scans keep using the currently placed shape until a geometry update, such as `obj.set_state(...)`, applies the replacement.

### Important Parameters Explained

To configure the 2D LiDAR sensor, the sensor name of `lidar2d` should be defined in the `sensors` section of the robot. Key parameters of the LiDAR sensor are explained below:

- **range_min**: The minimum range of the laser beam. A return closer than this is reported at `range_min`: the beam counts as blocked but carries no measurement.
- **range_max**: The maximum range of the laser beam.
- **angle_range**: The angle range of the laser beam. Use `6.283185` or `2 * pi` in Python for a full 360-degree scan.
- **number**: The number of beams.
- **alpha**: The transparency of the laser beam.

A full list of parameters can be found in the [YAML Configuration](../yaml_config/configuration.md).


### Advanced Lidar Configuration with noise

To add noise to the LiDAR sensor, you can set the `noise` parameter to `True`.

::::{tab-set}

:::{tab-item} Python Script

```python
import irsim

env = irsim.make()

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
  step_time: 0.1
  sample_time: 0.1
  offset: [0, 0]
  collision_mode: 'stop'
  control_mode: 'auto'

robot:
  - kinematics: {name: 'diff', noise: True, alpha: [0.1, 0, 0, 0.3]}
    shape: {name: 'circle', radius: 0.2}
    state: [1, 1, 0]
    goal: [9, 9, 0]
    behavior: {name: 'dash', wander: True}

    plot:
      show_trajectory: True

    sensors:
      - type: 'lidar2d'
        range_min: 0
        range_max: 5
        angle_range: 3.14
        number: 200
        noise: True
        std: 0.1
        angle_std: 0.01
        offset: [0, 0, 0]
        alpha: 0.3
      
obstacle:
  - shape: {name: 'circle', radius: 1.0}
    state: [5, 5, 0]

```

:::

:::{tab-item} Demonstration

```{image} https://raw.githubusercontent.com/IR-SIM/ir-sim-gifs/main/sensors/noise.gif
:alt: LiDAR scan with Gaussian noise
:width: 400px
:align: center
```

:::
::::

Gaussian noise is added to the beams that hit something: `std` is the standard deviation of the range noise and `angle_std`, off at its default of `0`, that of each beam's direction. Noisy ranges stay within `[range_min, range_max]`, a hit pushed beyond `range_max` becomes a miss, and misses stay at `range_max` without noise.

**Range conventions.** A beam that hits nothing reads `range_max`, the value Isaac Sim's LaserScan bridge publishes as well, so `ranges` stays finite for learning pipelines. `get_scan()["valid"]` marks the beams with a usable return: a hit whose range lies inside `[range_min, range_max]`. Misses and returns inside the blind zone are invalid, and the latter read `range_min` so the beam still counts as blocked; `get_points()` turns only valid beams into points. The ROS-style {py:class}`~irsim.msg.LaserScan` from `env.get_msg()` carries the same finite ranges by default, so snapshots used for learning are unchanged; `env.get_msg(use_inf=True)` follows REP 117 instead, as Gazebo does: `+inf` for no return and `-inf` for a return too close to measure.

## FMCW LiDAR Configuration Parameters

IR-SIM also provides a simplified 2D FMCW LiDAR sensor named `fmcw_lidar2d`. It keeps the same beam geometry as the standard 2D LiDAR, but each valid beam additionally reports a scalar `radial_velocity` measurement. This makes it useful for demonstrating how Doppler measurements can help interpret dynamic obstacles. `valid` marks the beams whose range lies inside `[range_min, range_max]`; a return closer than `range_min` is reported at `range_min` and left invalid, so the beam still counts as blocked.

The example below uses a stationary ego sensor with a forward 120-degree field of view and multiple moving obstacles. When plotting is enabled, valid returns are colorized by radial velocity and marked at their endpoints.

::::{tab-set}

:::{tab-item} Python Script

```python
import irsim

env = irsim.make("fmcw_lidar_world.yaml")

for step in range(120):
    env.step()

    scan = env.get_lidar_scan()
    valid_count = int(scan["valid"].sum())
    valid_indices = scan["valid"].nonzero()[0]
    if len(valid_indices) > 0:
        beam_idx = max(valid_indices, key=lambda idx: abs(scan["radial_velocity"][idx]))
        print(
            f"step={step:03d} valid_beams={valid_count:03d} "
            f"beam={beam_idx:03d} range={scan['ranges'][beam_idx]:.3f} "
            f"radial_velocity={scan['radial_velocity'][beam_idx]:.3f}"
        )
    else:
        print(f"step={step:03d} valid_beams={valid_count:03d} no valid returns")

    env.render(0.05, mode="all")

env.end(3)
```

:::

:::{tab-item} YAML Configuration

```yaml
world:
  height: 10
  width: 10
  step_time: 0.1
  sample_time: 0.1
  offset: [0, 0]
  collision_mode: 'stop'
  control_mode: 'auto'

robot:
  - kinematics: {name: 'diff'}
    shape: {name: 'circle', radius: 0.2}
    state: [2.0, 5.0, 0.0]
    goal: [20.0, 5.0, 0.0]
    vel_min: [-2, -2.0]
    vel_max: [2, 2.0]
    behavior: {name: 'dash'}
    static: true

    sensors:
      - type: 'fmcw_lidar2d'
        range_min: 0.0
        range_max: 8.0
        angle_range: 2.0944   # 120 degrees
        number: 121           # approximately 1 degree per beam, including center beam
        motion_compensate: False
        noise: False
        offset: [0.0, 0.0, 0.0]
        plot:
          alpha: 0.8
          velocity_linewidth: 2.0
          no_hit_linewidth: 0.25
          no_hit_alpha: 0.01
          show_velocity_markers: True
          velocity_marker_size: 45
          velocity_marker_edge_color: 'black'
          velocity_marker_edge_width: 0.5
          velocity_color_max: 0.6

obstacle:
  - kinematics: {name: 'omni'}
    shape: {name: 'circle', radius: 0.25}
    state: [8.0, 5.0, 0.0]
    goal: [3.0, 5.0, 0.0]
    vel_min: [-0.8, -0.8]
    vel_max: [0.8, 0.8]
    behavior: {name: 'dash'}
    plot: {show_goal: True}

  - kinematics: {name: 'omni'}
    shape: {name: 'circle', radius: 0.22}
    state: [7.5, 6.8, 0.0]
    goal: [3.2, 4.8, 0.0]
    vel_min: [-0.4, -0.4]
    vel_max: [0.4, 0.4]
    behavior: {name: 'dash'}
    plot: {show_goal: True}

  - kinematics: {name: 'omni'}
    shape: {name: 'circle', radius: 0.20}
    state: [8.6, 3.8, 0.0]
    goal: [3.5, 5.6, 0.0]
    vel_min: [-1.2, -1.2]
    vel_max: [1.2, 1.2]
    behavior: {name: 'dash'}
    plot: {show_goal: True}

  - kinematics: {name: 'omni'}
    shape: {name: 'circle', radius: 0.24}
    state: [6.8, 7.6, 0.0]
    goal: [4.6, 6.4, 0.0]
    vel_min: [-0.2, -0.2]
    vel_max: [0.2, 0.2]
    behavior: {name: 'dash'}
    plot: {show_goal: True}
```

:::

:::{tab-item} Demonstration

```{image} https://raw.githubusercontent.com/IR-SIM/ir-sim-gifs/main/sensors/fmcw_lidar2d.gif
:alt: FMCW LiDAR beams colored by the radial velocity of moving obstacles
:width: 400px
:align: center
```
:::
::::

Key FMCW-specific parameters are:

- **motion_compensate**: By default the velocity is relative to the sensor. When the robot turns, this includes the motion of a sensor mounted away from the rotation center. Set this to `True` to report the target velocity along the beam in the world frame.
- **velocity_noise_std**: Standard deviation of Gaussian noise applied to `radial_velocity`.

Visualization parameters live under the sensor's **`plot:`** sub-dict (consistent with `lidar2d` and object `plot:`); flat top-level keys are still accepted for backward compatibility:

- **velocity_color**: Whether to colorize valid beams by radial velocity during plotting.
- **velocity_color_max**: Velocity magnitude where the plotting color saturates.

The returned scan keeps the standard LiDAR angle metadata and adds:

- **radial_velocity**: Scalar radial velocity for each beam.
- **valid**: Whether the beam has a valid return within `range_max`.

The complete runnable example is available under `usage/22fmcw_lidar_world/`.


## Contact Sensor Configuration Parameters

In `collision_mode: 'contact'` every object carries a built-in contact sensor, `obj.contact`, written by the contact solver each step, so its readings are always available: `obj.contact.in_contact`, `obj.contact.partners`, `obj.contact.reports` (one report per contact with `other`, `point`, `normal`, `depth` and `force`), `obj.contact.force`, `obj.contact.contact_time`, `obj.contact.air_time`, `obj.contact.started` and `obj.contact.ended`. The *Physical Properties and Contact Mode* section of [Configure Robots and Obstacles](configure_robots_obstacles.md) explains what the contact model computes.

Listing the sensor under `sensors` as `type: 'contact2d'` also draws it, as the contact sensor visualizer of Isaac Sim does: a marker at each contact point and a line along the contact normal whose length is the contact force times `force_scale`. The sensor has no functional parameters; the visualization options go under its `plot:` sub-dict:

- **force_scale** (float, default `0.05`): Length of the force line per newton, in meters.
- **marker_size** (float, default `6`): Size of the contact point markers.
- **linewidth** (float, default `1.5`): Width of the force lines.
- **alpha** (float, default `0.9`): Transparency of the drawing.
- **color** (str, default the palette `marker` color): Color of the markers and lines.

::::{tab-set}

:::{tab-item} Python Script

```python
import irsim

env = irsim.make("push_box_world.yaml")

for _ in range(300):
    env.step()
    robot = env.robot
    if robot.contact.started:
        print(f"{robot.name} touches", ", ".join(str(c) for c in robot.contact.reports))
    env.render()

env.end()
```

:::

:::{tab-item} YAML Configuration

```yaml
world:
  height: 10
  width: 10
  step_time: 0.1
  collision_mode: 'contact'

robot:
  - kinematics: {name: 'diff'}
    shape: {name: 'circle', radius: 0.3}
    state: [1, 5, 0]
    goal: [9, 5, 0]
    behavior: {name: 'dash'}
    vel_max: [1.0, 1.0]
    sensors:
      - type: 'contact2d'
        plot:
          force_scale: 0.05
          color: '#CC79A7'

obstacle:
  - shape: {name: 'rectangle', length: 0.8, width: 0.8}
    state: [3, 5, 0]
    mass: 1.0
```

:::

::::

The complete runnable example is available under `usage/26push_box_world/`.


## FOV Configuration Parameters

The YAML configuration file and Python Script below shows an example of objects within the field of view (FOV). The FOV is defined by the `fov` (float) and `fov_radius` (float) parameters in the object configuration. Each object has a FOV that can detect the robot within the FOV by the function `fov_detect_object()`. 

The FOV does not account for occlusion: an object behind another one is still detected. When occlusion matters, give the object a LiDAR and use `get_lidar_detected_objects()` or `lidar_detect_object()`.


::::{tab-set} 


:::{tab-item} Python Script

```python
import irsim

env = irsim.make()

for i in range(200):
    env.step()

    for obs in env.obstacle_list:
        if obs.fov_detect_object(env.robot):
            print(
                f"The robot is in the FOV of the {obs.name}. The parameters of this obstacle are: state [x, y, theta]: {obs.state.flatten()}, velocity [linear, angular]: {obs.velocity.flatten()}, fov in radian: {obs.fov}."
            )

    env.render(figure_kwargs={"dpi": 100})

env.end()
```

:::

:::{tab-item} YAML Configuration

```yaml
world:
  height: 50
  width: 50   
  step_time: 0.1 
  sample_time: 0.1  
  offset: [0, 0]  
  collision_mode: 'stop' 
  control_mode: 'auto' 

robot:
  - kinematics: {name: 'diff'}  # omni, diff, acker
    shape: {name: 'circle', radius: 0.4}
    state: [10, 10, 0]
    goal: [45, 45, 0]
    goal_threshold: 0.4
    vel_max: [3, 1]
    vel_min: [-3, -1]
    behavior: {name: 'dash', wander: True, range_low: [15, 15, -3.14], range_high: [35, 35, 3.14]} 
    plot:
        show_goal: True
        show_trajectory: True

obstacle:
  - number: 10
    distribution: {name: 'random', range_low: [10, 10, -3.14], range_high: [40, 40, 3.14]}
    kinematics: {name: 'diff'}
    behavior: {name: 'rvo', vxmax: 1.5, vymax: 1.5, acce: 1.0, factor: 2.0, mode: 'vo', wander: True, range_low: [15, 15, -3.14], range_high: [35, 35, 3.14], target_roles: 'all'}
    vel_max: [3, 3.14]
    vel_min: [-3, -3.14]
    shape:
      - {name: 'circle', radius: 0.5}  # radius
    fov: 1.57 
    fov_radius: 5.0
    plot:
      show_fov: True
      show_arrow: True
      arrow_length: 0.8
```

:::

:::{tab-item} Demonstration
:selected:

```{image} https://raw.githubusercontent.com/IR-SIM/ir-sim-gifs/main/sensors/fov.gif
:alt: Select Parameters
:width: 400px
:align: center
```
:::
::::
