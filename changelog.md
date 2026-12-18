# Changelog

## 2.12.2 (2026-12-19)

This release adds color themes for plots and object detection for 2D LiDAR scans, fixes field-of-view detection straight ahead and reduces startup time for scenes without LiDAR. IR-SIM also has a new logo.

<p align="center">
  <img src="https://github.com/user-attachments/assets/abe1d5b5-63d6-4d7f-b1cd-a21b881e5af9" width="24%" alt="Default theme"/>
  <img src="https://github.com/user-attachments/assets/761266f3-6358-4f63-b3f6-bab92eacf4c9" width="24%" alt="Modern theme"/>
  <img src="https://github.com/user-attachments/assets/7c803687-4557-4acd-9911-4c268e7045b9" width="24%" alt="Ocean theme"/>
  <img src="https://github.com/user-attachments/assets/e95f0363-93be-4a2c-b69f-9031105e8f9f" width="24%" alt="Inkwash theme"/>
  <br/>
  <sub>Built-in themes: default, modern, ocean and inkwash</sub>
</p>

**Features and Performance**

  - **A theme system restyles scenes without changing the simulation.** Set `world.plot.theme` or pass `theme` to `irsim.make()` to use `modern`, `ocean` or `inkwash`, or load, preview and export your own YAML themes with `irsim.theme_load()`, `irsim.preview_theme()` and `irsim.export_theme()`. See [`usage/28theme_world`](https://github.com/hanruihua/ir-sim/tree/main/usage/28theme_world) for details. ([#406](https://github.com/hanruihua/ir-sim/pull/406))
  - **2D LiDAR identifies the objects it hits.** `obj.get_lidar_detected_objects()` lists the objects hit by the latest scan, accounting for occlusion, and `obj.lidar_detect_object(other)` checks one object. See [`usage/05lidar_world`](https://github.com/hanruihua/ir-sim/tree/main/usage/05lidar_world) for details. ([#405](https://github.com/hanruihua/ir-sim/pull/405))
  - **Scenes without LiDAR start faster with Numba installed.** They take about 24% less time to start and use 56 MiB less memory, because IR-SIM now loads Numba on the first LiDAR scan. ([#403](https://github.com/hanruihua/ir-sim/pull/403))

**Fix**

  - **`fov_detect_object()` detects objects directly ahead.** It missed them when they appeared wider than the field of view. ([#405](https://github.com/hanruihua/ir-sim/pull/405))
  - **Random linestrings no longer require `vertices`.** Set `random_shape: true` to generate the vertices automatically. ([#397](https://github.com/hanruihua/ir-sim/pull/397))
  - **Heading arrows stay on compound objects in 2D plots.** ([#399](https://github.com/hanruihua/ir-sim/pull/399)) ([@kawata-yuya](https://github.com/kawata-yuya))
  - **A three-element `offset` works with grid maps.** Such worlds raised an error before. ([#406](https://github.com/hanruihua/ir-sim/pull/406))
  - **`env.reload()` keeps the 3D figure.** Its colors and axis limits are updated from the world file. ([#406](https://github.com/hanruihua/ir-sim/pull/406))
  - **Smaller fixes.** Warnings about missing individual or group behaviors now list `sfm` as an option, and moving line obstacles keep their `obj_linestyle` in 3D views. ([#397](https://github.com/hanruihua/ir-sim/pull/397), [#406](https://github.com/hanruihua/ir-sim/pull/406))

**Docs**

  - **The documentation has a new Themes guide.** It covers the built-in themes, custom theme files and a gallery, and the README previews the four built-in themes. ([#406](https://github.com/hanruihua/ir-sim/pull/406), [#407](https://github.com/hanruihua/ir-sim/pull/407))
  - **The README has a roadmap and cites the ICLR 2027 paper.** `CITATION.cff` lists the same paper as the preferred citation. ([#407](https://github.com/hanruihua/ir-sim/pull/407))
  - **The README and documentation now display the new IR-SIM logo.** The documentation uses matching orange accents in light and dark modes. ([#397](https://github.com/hanruihua/ir-sim/pull/397), [#404](https://github.com/hanruihua/ir-sim/pull/404))
  - **The English and Chinese guides are corrected and clearer.** Examples are fixed, and simulation timing, contact physics and path planning are explained more clearly. ([#397](https://github.com/hanruihua/ir-sim/pull/397), [#404](https://github.com/hanruihua/ir-sim/pull/404))

## 2.12.1 (2026-11-12)

This release casts all 2D lidars of a step in one batched pass, lets ORCA groups avoid the obstacles around them, and keeps lidar and collision checks in step with objects moved by hand.

Measured headless on one CPU core of a Linux machine against 2.12.0 (median step time, mean of two runs):

| Time cost | 2.12.0 | 2.12.1 | Speedup |
| --- | ---: | ---: | ---: |
| `env.step()`, 1000 robots with 64-beam lidar (`usage/27thousand_robot_world`) | 2211 ms | 143.9 ms | 15.4x |
| `env.step()`, 1000 robots with 64-beam lidar, `ir-sim[fast]` (numba) | 2211 ms | 82.9 ms | 26.7x |
| `env.step()`, 1000 dash robots | 79.4 ms | 24.7 ms | 3.2x |
| `env.step()`, 1000 robots with explicit-ID actions | 50.1 ms | 21.6 ms | 2.3x |

**Features and Performance**

  - **Batched 2D lidar is up to 26.7× faster.** All `lidar2d` sensors are cast together in one pass per step, and each scan matches a single sensor's scan bit for bit. `pip install ir-sim[fast]` installs numba, which compiles the lidar cast for extra speed. See [`usage/27thousand_robot_world`](https://github.com/hanruihua/ir-sim/tree/main/usage/27thousand_robot_world) for details. ([#392](https://github.com/hanruihua/ir-sim/pull/392))
  - **ORCA groups avoid walls, grid maps and moving obstacles.** Static objects around the group, including occupied grid-map cells, enter ORCA as obstacles and moving ones as agents, so members no longer pass through them. See [`usage/19orca_world`](https://github.com/hanruihua/ir-sim/tree/main/usage/19orca_world) for details. ([#390](https://github.com/hanruihua/ir-sim/pull/390))
  - **Dash behavior is 3.2× faster for 1000 robots.** Dash robots no longer collect the list of all other objects every step, which they never used. Trajectories are unchanged. ([#389](https://github.com/hanruihua/ir-sim/pull/389), based on [#386](https://github.com/hanruihua/ir-sim/pull/386)) (@KataDavidXD)
  - **Explicit-ID actions are 2.3× faster for 1000 robots.** `env.step(action, action_id=...)` finds each object through a lookup table instead of searching the object list once per ID. Trajectories are unchanged. ([#389](https://github.com/hanruihua/ir-sim/pull/389), based on [#386](https://github.com/hanruihua/ir-sim/pull/386)) (@KataDavidXD)

**Fix**
  - **Lidar and collision checks immediately see objects moved between environment steps.** Before, objects moved with `set_state()` or `robot.step()` were still searched at their old places until the next `env.step()`; now the geometry tree is rebuilt at the next query. ([#393](https://github.com/hanruihua/ir-sim/pull/393))
  - **GUI backend selection respects user settings and installed toolkits.** IR-SIM no longer forces a backend: `MPLBACKEND` and `matplotlib.use()` are preserved, and Matplotlib can discover Qt6 and GTK backends as well as Tk. ([#388](https://github.com/hanruihua/ir-sim/pull/388))
  - **Image-map tests clean up temporary PNG files on Windows.** Four tests no longer fail with `PermissionError` after their assertions pass. ([#383](https://github.com/hanruihua/ir-sim/pull/383)) (@dhyey-gosa)
  - **Smaller fixes.** Missing GUI toolkits produce an installation hint, and lidar range calculations no longer depend on BLAS matrix-size rounding. ([#388](https://github.com/hanruihua/ir-sim/pull/388), [#392](https://github.com/hanruihua/ir-sim/pull/392))

**Refactor**
  - **Group behaviors share `target_roles` filtering.** ORCA and SFM groups now default to `'obstacle'`; set `target_roles: all` to include robots outside the group. ([#390](https://github.com/hanruihua/ir-sim/pull/390))

## 2.12.0 (2026-10-04)

This release adds Contact mode for realistic collision handling, a default Okabe-Ito palette for academic figures, the social force model as a group behavior, and fixes to reactive behaviors, lidar readings, and the environment lifecycle.

<!-- <p align="center">
  <img src="https://raw.githubusercontent.com/IR-SIM/ir-sim-gifs/main/robots_obstacles/push_box_keyboard.gif" width="120" alt="A keyboard-driven robot pushes boxes of different mass in contact mode."/>
</p> -->

- **Features**:
  - **Contact mode resolves collisions like a rigid-body physics engine.** In YAML, set `collision_mode: contact`; it uses each object's `mass`, `friction`, `inertia`, and `restitution`; an obstacle with a finite `mass` can be pushed, and every object reports its contacts through `obj.contact`. See [`usage/26push_box_world`](https://github.com/hanruihua/ir-sim/tree/main/usage/26push_box_world) for details. ([#374](https://github.com/hanruihua/ir-sim/pull/374))
  - **Add default Okabe-Ito palette for academic figures.** Rendering now uses the Okabe-Ito set for the colors of robots, obstacles, and other objects. They are runtime parameters in `irsim.config.palette_param`; `color: 'cycle'` gives each robot of a group its own palette color. See [`usage/06multi_objects_world`](https://github.com/hanruihua/ir-sim/tree/main/usage/06multi_objects_world) for details. ([#373](https://github.com/hanruihua/ir-sim/pull/373))
  - **Add group behavior of the social force model.** `group_behavior: {name: sfm}` steps a whole crowd at once, 2 to 2.6x faster than per-object `sfm`, and `social_groups` keeps pedestrians walking together. See [`usage/23sfm_world`](https://github.com/hanruihua/ir-sim/tree/main/usage/23sfm_world) for details. ([#369](https://github.com/hanruihua/ir-sim/pull/369))
  - **Lidar scans report validity and infinite ranges.** Both lidars expose a per-beam `valid` mask, `angle_std` adds direction noise, and `env.get_msg(use_inf=True)` publishes REP 117 infinities for misses. See [`usage/05lidar_world`](https://github.com/hanruihua/ir-sim/tree/main/usage/05lidar_world) for details. ([#379](https://github.com/hanruihua/ir-sim/pull/379))

- **Fix**:
  - **Group actions reach the right robots.** The grid map also no longer joins a group as a phantom agent. ([#377](https://github.com/hanruihua/ir-sim/pull/377))
  - **RVO builds the right cone for a robot at rest.** A stationary robot no longer drives into an approaching neighbour. ([#378](https://github.com/hanruihua/ir-sim/pull/378))
  - **Diff and acker robots aim at their goal under `rvo` and `sfm`.** They used to turn away from it. ([#378](https://github.com/hanruihua/ir-sim/pull/378))
  - **ORCA drives omni members at their speed cap.** They were held at 1 m/s. ([#378](https://github.com/hanruihua/ir-sim/pull/378))
  - **Lidar noise applies to hits only.** Every range stays within `[range_min, range_max]`, and `range_min` is applied. ([#379](https://github.com/hanruihua/ir-sim/pull/379))
  - **Headless scenes with `control_mode: keyboard` fall back to auto.** They used to crash after a reset or reload. ([#380](https://github.com/hanruihua/ir-sim/pull/380))
  - **Each environment keeps its own logging and figure.** Creating or closing one no longer affects another. ([#380](https://github.com/hanruihua/ir-sim/pull/380))
  - **`arrive_mode: state` accepts goals without a heading.** The heading difference is wrapped. ([#380](https://github.com/hanruihua/ir-sim/pull/380))
  - **Smaller fixes.** RVO no longer crashes above the speed limit, FMCW returns inside `range_min` stay blocked, sensors scan at construction, only robots reveal the fog map, 2D points draw in 3D, output folders follow the script or working directory, sensors on static objects are redrawn, and the custom group behavior example moves. ([#378](https://github.com/hanruihua/ir-sim/pull/378), [#379](https://github.com/hanruihua/ir-sim/pull/379), [#380](https://github.com/hanruihua/ir-sim/pull/380), [#381](https://github.com/hanruihua/ir-sim/pull/381))

- **Docs**:
  - **The documentation GIFs are regenerated with the palette.** They are hosted in the [ir-sim-gifs](https://github.com/IR-SIM/ir-sim-gifs) repository, and the README gallery adds fog-of-map, contact, and social force model demos. ([#381](https://github.com/hanruihua/ir-sim/pull/381))

## 2.11.0 (2026-09-01)

This release adds headless environments for batch training, compound geometry, internal/external step modes, ROS-style simulation messages, and per-environment object ids and random generators, plus much faster stepping for both lidar scans and multi-robot behaviors.

Measured headless on an Apple-silicon Mac against 2.10.2 (median of repeated runs):

| Time cost | 2.10.2 | 2.11.0 | Speedup |
| --- | ---: | ---: | ---: |
| `env.step()`, 200-beam lidar, one polygon | 2.88 ms | 0.26 ms | 11.1x |
| `env.step()`, 200-beam lidar, 50 polygons | 6.20 ms | 1.51 ms | 4.1x |
| `env.step()`, 200-beam lidar, mixed scene (`usage/05lidar_world`) | 5.27 ms | 0.31 ms | 17.0x |
| `env.step()`, FMCW lidar (`usage/22fmcw_lidar_world`) | 4.32 ms | 0.60 ms | 7.2x |
| `env.step()`, 100-beam lidar on an image map (`usage/10grid_map`) | 3.07 ms | 2.15 ms | 1.4x |
| `env.step()`, 16 RVO robots | 37.1 ms | 2.16 ms | 17.2x |
| `env.step()`, 100 dash robots | 5.92 ms | 3.82 ms | 1.6x |
| `irsim.make()` without a figure (`disable_all_plot` / `headless`) | 21.6 ms | 5.8 ms | 3.7x |

- Features:
  - **Compound geometry models multi-part bodies.** Real platforms are rarely a single primitive. A shape can now be composed of fixed circle, rectangle, and polygon parts and behaves as one body everywhere: collision, lidar, rendering, and goals. ([#350](https://github.com/hanruihua/ir-sim/pull/350))
  - **An external system can own the state update.** In co-simulation or hardware-in-the-loop setups another simulator or middleware already computes the next states; with `step_mode: "external"` IR-SIM stops integrating on its own and instead keeps geometry, sensors, collisions, and the clock in sync with the states the caller sets. ([#354](https://github.com/hanruihua/ir-sim/pull/354))
  - **ROS-style messages exchange simulation state.** Bridging IR-SIM to ROS or to another simulator used to need custom glue; `env.get_msg()` / `env.receive_msg()` provide dependency-free snapshots and odometry updates, so a bridge becomes a few lines of code. ([#355](https://github.com/hanruihua/ir-sim/pull/355))
  - **YAML gets a `custom` section.** Experiment parameters - reward weights, safety margins, planner settings - can live next to the scenario that uses them and be read back via `env.config["custom"]`, instead of maintaining a second configuration file. ([#359](https://github.com/hanruihua/ir-sim/pull/359))
  - **Headless mode skips the figure entirely.** Batch reinforcement-learning training creates thousands of environments that never draw; `irsim.make(..., headless=True)` builds no figure, window, or input devices and leaves the Matplotlib backend alone, so parallel workers stay off the display stack and environment creation is several times cheaper (see the table above). `disable_all_plot` stays as an alias. ([#362](https://github.com/hanruihua/ir-sim/pull/362))
  - **Custom kinematics models take their own YAML parameters.** Research models - a first-order lag, a slip model - need their own constants; every extra key under `kinematics:` now reaches the registered handler's `__init__`, so a custom model is configured from the scenario exactly like a built-in one, for example `kinematics: {name: lag, tau: 0.5}`. ([#362](https://github.com/hanruihua/ir-sim/pull/362))
  - **Random numbers are per environment.** Vectorized training runs many environments in one process, and results should not depend on how they interleave; an environment created with `seed=` owns its generator for scene sampling, resets, and noise, so each run is reproducible on its own. Unseeded environments share the default generator as before. ([#365](https://github.com/hanruihua/ir-sim/pull/365))
- Performance:
  - **2D lidar ray casting is rewritten.** The GEOS overlay operations are replaced by one vectorized ray caster shared by `Lidar2D` and `FMCWLidar2D`: scans are about 4.6-25x faster with range errors at machine precision, and a scan taken from inside an obstacle no longer freezes. ([#353](https://github.com/hanruihua/ir-sim/pull/353))
  - **RVO candidate evaluation is vectorized.** The per-candidate Python loop scaled with robots x neighbors x candidates; it is now array math over all candidates and modes (`rvo`, `hrvo`, `vo`), so 16 RVO robots step in 2.2 ms instead of 37 ms and the gain grows with the crowd. ([#366](https://github.com/hanruihua/ir-sim/pull/366))
  - **Per-object per-step overhead is cut.** The geometry radius is cached, `geometry_transform` goes through `shapely.transform`, validity needs no per-step GEOS check, the goal is converted once per goal instead of at every read, and the acceleration window is skipped when `acce` is unbounded, giving plain crowds a steady ~1.6x. ([#366](https://github.com/hanruihua/ir-sim/pull/366))
  - **The collision query is batched.** One spatial query of the STRtree plus one vectorized `intersects` replaces a query-and-test per object; map objects keep their own occupancy test. ([#366](https://github.com/hanruihua/ir-sim/pull/366))
  - **pynput is imported lazily.** It loads only when a pynput keyboard controller is created, saving about 85 ms of import time per process. ([#362](https://github.com/hanruihua/ir-sim/pull/362))
- Fix:
  - **Omni robots are commanded in the frame they are steered in.** ORCA, RVO, and SFM plan in the world frame, but the velocity was passed on unchanged, so a robot facing away from its goal drove away from it; the velocity is now transformed into the robot's own frame before it is applied. ([#357](https://github.com/hanruihua/ir-sim/pull/357))
  - **Lidar angle is clipped, not wrapped.** An `angle_range` or `fov` of 2\*pi was wrapped to 0, so every beam pointed forward; both are now clipped to [0, 2\*pi]. ([#360](https://github.com/hanruihua/ir-sim/pull/360))
  - **The sampling interval is exact and never zero.** Floating-point noise made 0.3 / 0.1 sample every 2 steps instead of 3, and `sample_time < step_time` divided by zero; the ratio is now rounded before truncation and is at least one step. ([#360](https://github.com/hanruihua/ir-sim/pull/360))
  - **Actions match user expectations.** `env.step([1.0, 0.5])` split a flat action over two objects and crashed, and `action_id` meant a list position rather than an object; actions now accept flat lists, tuples, and dicts keyed by robot name, `action_id` is the object id or name, surplus actions are dropped with one warning, and an unknown id raises `ValueError`. ([#360](https://github.com/hanruihua/ir-sim/pull/360))
  - **Unknown kinematics names raise.** A typo in `kinematics.name` silently produced a differential-drive robot; it now raises `NotImplementedError`. ([#360](https://github.com/hanruihua/ir-sim/pull/360))
  - **Warnings stop flooding the log.** A clipped velocity or a robot without a behavior warned on every step; such conditions now warn once and log later occurrences at DEBUG level. ([#360](https://github.com/hanruihua/ir-sim/pull/360))
  - **`end()` releases exactly its own resources.** Headless runs never closed their figure, and cleanup closed other environments' windows and reset the shared id counter; `end()` now closes only its own figure and leaves shared state alone. ([#360](https://github.com/hanruihua/ir-sim/pull/360))
  - **Object ids are per environment.** Creating or resetting a second environment rewound the global id counter, so objects added to the first one could reuse existing ids; each environment now numbers its objects from 0, `add_object` rejects duplicates, objects compare by identity, and `env.id` numbers environments. ([#362](https://github.com/hanruihua/ir-sim/pull/362))
  - **A global seed survives `make()`.** Creating an environment without a seed used to replace the shared generator with a fresh unseeded one, so `set_seed(0)` followed by `irsim.make()` was not reproducible. It is now. ([#365](https://github.com/hanruihua/ir-sim/pull/365))
  - **Plot and keyboard edge cases are fixed.** Rectangles drawn from width and height raised `TypeError` and sat off their collision geometry, a follow viewpoint showed one world-center frame first, a 3D line accepted only three points, and keys pressed without an environment raised; all of these now work or are ignored with a warning. ([#356](https://github.com/hanruihua/ir-sim/pull/356))
- Refactor:
  - **Duplicated logic and dead code are gone.** Scene setup, goal guards, RVO cone geometry, motion noise, planner setup, and the keyboard key table each live in one place; behavior is unchanged apart from the fixes above. ([#356](https://github.com/hanruihua/ir-sim/pull/356))
  - **Decorators get their own module.** `bind_env`, `plot_only`, `normalize_actions`, and the timing helpers move to `irsim/util/decorator.py` and are exported from the `irsim.util` package. ([#365](https://github.com/hanruihua/ir-sim/pull/365))
- Docs:
  - **The project gets a logo and a unified citation.** Light and dark logos, a favicon, and social previews are added, branding assets move under `docs/`, and `CITATION.cff` prefers the arXiv paper. ([#349](https://github.com/hanruihua/ir-sim/pull/349), [#351](https://github.com/hanruihua/ir-sim/pull/351), [#352](https://github.com/hanruihua/ir-sim/pull/352))

## 2.10.2 (2026-08-01)

- Fix:
  - Apply body-frame circle-center offsets consistently across collision geometry, rendering, convex `G/h` constraints, and RVO neighbor state, and clamp the HRVO inverse-sine input. Keeps offset and Ackermann circles aligned across representations and prevents math-domain failures. ([#344](https://github.com/hanruihua/ir-sim/pull/344))

- Refactor:
  - Extract object rendering from `ObjectBase` into a dedicated `ObjectPlot` class and encapsulate plotting options in dataclasses while preserving the public API and option precedence. Separates rendering responsibilities without breaking existing callers. ([#345](https://github.com/hanruihua/ir-sim/pull/345))

- Docs:
  - Move 17 documentation GIFs (~64 MB) to the dedicated IR-SIM-GIFs repository and replace local paths with remote URLs. Keeps the source tree lightweight without losing visual examples. ([#341](https://github.com/hanruihua/ir-sim/pull/341))
  - Align usage and YAML documentation with runtime defaults, expand public API docstrings, and improve API navigation in English and Chinese. Keeps documented behavior and entry points consistent with the implementation. ([#343](https://github.com/hanruihua/ir-sim/pull/343))
  - Refresh Chinese translation catalogs, clarify `world.status` semantics, remove the undocumented `"Done"` value from the documented runtime-status list, and upgrade Ruff to 0.16.0 with reformatted Markdown code blocks. Keeps bilingual documentation and linted examples synchronized. ([#347](https://github.com/hanruihua/ir-sim/pull/347))

- Tests:
  - Consolidate 25 test files into 13, raise `irsim/` coverage from 96.7% to 97.3%, and reduce the local suite runtime from 3:02 to 2:08. Route environment and world parameter module access through their bound instances to prevent leaked global state while making the suite smaller and more reliable. ([#346](https://github.com/hanruihua/ir-sim/pull/346))

## 2.10.1 (2026-07-01)

- Features:
  - Add `orca` group behavior for `diff` robots (ORCA's holonomic velocity mapped to `(linear, angular)` via `omni_to_diff`), extending reciprocal collision avoidance to differential-drive fleets; see the `19orca_world/orca_diff_world` example. ([#333](https://github.com/hanruihua/ir-sim/pull/333))
  - Add a fog-of-map overlay (`FogMap`, enabled via `world: {fog_map: true, fog_map_resolution: ...}`) revealed by each robot's lidar or `fov` sector, for modeling exploration under partial observability; see the `24fog_world` example. ([#337](https://github.com/hanruihua/ir-sim/pull/337))

- Performance:
  - Speed up the lidar step ~2x when a dynamic obstacle overlaps a static map. ([#332](https://github.com/hanruihua/ir-sim/pull/332))

- Fix:
  - Fix `dash` in-place yaw oscillation and stalling when the goal is behind the robot. ([#331](https://github.com/hanruihua/ir-sim/pull/331))
  - Fix `diff` RVO freezing when the goal is directly behind the robot. ([#331](https://github.com/hanruihua/ir-sim/pull/331))
  - Fix the headless keyboard event-queue overflow when spawning many environments. ([#331](https://github.com/hanruihua/ir-sim/pull/331))
  - Keep saved animation frames at a fixed size and pad video to even dimensions so the saved mp4/gif matches the on-screen figure. ([#330](https://github.com/hanruihua/ir-sim/pull/330))
  - Suppress the default velocity arrow on static obstacles (regression from v2.9.2's kinematics-handler refactor). ([#313](https://github.com/hanruihua/ir-sim/pull/313))

- Refactor:
  - Send warnings and errors to the logger instead of `print`. ([#326](https://github.com/hanruihua/ir-sim/pull/326))

- Docs:
  - Overhaul the documentation site for clarity and navigation, with full English/Chinese parity. ([#325](https://github.com/hanruihua/ir-sim/pull/325))
  - Add the arXiv paper citation and badge to the README. ([#320](https://github.com/hanruihua/ir-sim/pull/320))
  - Add the IRSIM-3DGS-Bridge community project link. ([#317](https://github.com/hanruihua/ir-sim/pull/317)) ([@Wayneyujie](https://github.com/Wayneyujie))

## 2.10.0 (2026-05-24)

Minor release adding two new perception/behavior capabilities — the Social Force Model (SFM) for pedestrian-style crowd avoidance and a simplified 2D FMCW LiDAR sensor with per-beam radial velocity.

- Features:
  - Add simplified 2D FMCW LiDAR sensor with range-and-velocity returns and a `22fmcw_lidar_world` usage example. ([#293](https://github.com/hanruihua/ir-sim/pull/293)) ([@KevinLADLee](https://github.com/KevinLADLee))
  - Add Social Force Model (SFM) behavior for `diff` and `omni` kinematics (anisotropic Moussaid-Helbing 2009 variant) with a `23sfm_world` cross-corridor usage example. ([#307](https://github.com/hanruihua/ir-sim/pull/307))

- Performance:
  - Cache `velocity_xy`, `rvo_neighbor_state`, and `rvo_line_segments` per-tick on `ObjectBase` — ~4× faster SFM/RVO step. ([#307](https://github.com/hanruihua/ir-sim/pull/307))

- Docs:
  - Add release dates to all version headings in `changelog.md`. ([#288](https://github.com/hanruihua/ir-sim/pull/288))
  - Refine the YAML configuration reference and keyboard/mouse control docs for clarity (en + zh_CN). ([#296](https://github.com/hanruihua/ir-sim/pull/296))
  - Document the `sfm` behavior alongside `rvo` (en + zh_CN). ([#307](https://github.com/hanruihua/ir-sim/pull/307))

- Tests:
  - Add `tests/test_sfm.py` covering the SFM algorithm and behavior registration. ([#307](https://github.com/hanruihua/ir-sim/pull/307))

## 2.9.4 (2026-04-21)

- Features:
  - Add `omni_angular` kinematics with 3-DOF body-frame control `[forward, lateral, yaw_rate]`, and refactor `omni` to body-frame `[forward, lateral]`. Body-frame velocities match how physical omni platforms are commanded, and `omni_angular` enables independent yaw control for holonomic/swerve use cases. Keyboard control is redesigned around the new axes. ([#270](https://github.com/hanruihua/ir-sim/pull/270))
  - Add `env.reset(random=True)` to re-sample randomized scenes from the cached YAML parse. Lets you quickly restart with a fresh random scene (new positions, new random shapes) without re-reading the YAML file from disk, which is useful for RL rollouts and batched experiments. ([#283](https://github.com/hanruihua/ir-sim/pull/283))
  - Add `random_uniform` sampler with pairwise min-distance, and world-derived defaults for `random` and `circle` distributions. The pairwise min-distance prevents object overlap in random sampling, and world-derived defaults make the sampling ranges adapt automatically to the world size/offset so users don't have to restate bounds per scene. ([#283](https://github.com/hanruihua/ir-sim/pull/283))
  - Add `env.refresh()` and `ObjectBase.refresh()` to sync geometry, sensors, and collision tree without advancing the simulation. Useful after mutating object states directly (e.g. `robot.set_state(...)`) so sensors and collision data are up to date before the next `env.step()`. ([#284](https://github.com/hanruihua/ir-sim/pull/284))

- Performance:
  - Replace circle-buffer obstacle-map geometry with vectorized `shapely.box` + `unary_union`. Box cells tile the grid perfectly — ~3× fewer linestrings, ~24× fewer coordinates, ~3.8× faster lidar step, and proportionally lighter obstacle-map collision queries — and close diagonal gaps in the old circle buffer that previously let lidar rays leak through walls. ([#276](https://github.com/hanruihua/ir-sim/pull/276))

- Fix:
  - Reset `ObjectBase.id_iter` at `EnvBase.__init__` so each environment starts object IDs at 0. Previously the class-level counter persisted across environments, causing index mismatches when multiple environments were created sequentially. ([#277](https://github.com/hanruihua/ir-sim/pull/277))
  - Preserve initial velocity across `env.reset()` so `set_velocity(init=True)` takes effect. Previously an internal zero-action step inside `reset` clobbered `_velocity` right after it was restored, so users could not set a non-zero starting velocity. ([#284](https://github.com/hanruihua/ir-sim/pull/284))

- Docs:
  - Fix broken cross-references across usage guides and the YAML configuration reference (Markdown `[Name](#irsim.path)` links replaced with Sphinx `{py:class/meth/func}` roles), and update omni velocity description to body-frame throughout EN + zh_CN. ([#278](https://github.com/hanruihua/ir-sim/pull/278))

## 2.9.3 (2026-04-06)

- Features:
  - Add loop mode for waypoint navigation behavior. ([#266](https://github.com/hanruihua/ir-sim/pull/266))
  - Add line obstacle support to RVO algorithm. ([#250](https://github.com/hanruihua/ir-sim/pull/250))
  - Add CBF-QP and collision-cone usage examples. ([#258](https://github.com/hanruihua/ir-sim/pull/258)) ([@Lawliet9666](https://github.com/Lawliet9666))

- Performance:
  - Vectorize lidar range/origin filter and skip `union_all`, ~48% faster lidar step on map-based arenas. ([#257](https://github.com/hanruihua/ir-sim/pull/257)) ([@williamleong](https://github.com/williamleong))
  - Use STRtree intersects predicate for lidar map segment filtering, ~26% faster lidar step on PNG-map arenas. ([#255](https://github.com/hanruihua/ir-sim/pull/255)) ([@williamleong](https://github.com/williamleong))
  - Cache geometry validity and streamline lidar map ray intersection, ~18% faster lidar step on PNG-map arenas. ([#254](https://github.com/hanruihua/ir-sim/pull/254)) ([@williamleong](https://github.com/williamleong))

- Fix:
  - Prevent infinite loop in `WrapToPi`/`WrapTo2Pi` for non-finite inputs. ([#269](https://github.com/hanruihua/ir-sim/pull/269))

- Refactor:
  - Simplify `file_check` and `find_file` in util. ([#256](https://github.com/hanruihua/ir-sim/pull/256))

## 2.9.2 (2026-03-16)

- Features:
  - Add `env.create_robot()` and `env.create_obstacle()` for programmatic object creation, and `env.add_object()` / `env.add_objects()` for adding them at runtime. ([#251](https://github.com/hanruihua/ir-sim/pull/251))
  - Add `check_arrive()` method to check if an object has reached a given goal, and initialize plot for dynamically added objects. ([#240](https://github.com/hanruihua/ir-sim/pull/240))
  - Add `set_text()` and `set_goal_text()` API for setting custom text on objects and goals. ([#239](https://github.com/hanruihua/ir-sim/pull/239))
  - Add typo detection and suggestions for invalid YAML configuration keys. ([#227](https://github.com/hanruihua/ir-sim/pull/227))

- Refactor:
  - Centralize kinematics metadata (default color, state_dim, description) in the handler registry to make the kinematics be added more easily. ([#237](https://github.com/hanruihua/ir-sim/pull/237))

- Fix:
  - Improve robustness of save animation by reading and saving frames one by one instead of loading all images into memory. ([#230](https://github.com/hanruihua/ir-sim/pull/230)) ([@williamleong](https://github.com/williamleong))

- Docs:
  - Add "Dynamic Object Management" section to the Make Environment documentation. ([#251](https://github.com/hanruihua/ir-sim/pull/251))
  - Fix and update Chinese translations.

## 2.9.1 (2026-02-16)

- Features:
  - Add Perlin noise and image-based grid map generators, new JPS (Jump Point Search) and Informed RRT* path planners, and refactor existing planners (A*, RRT, RRT*, PRM) to use the `EnvGridMap` protocol. #215 ([@KevinLADLee](https://github.com/KevinLADLee))
  - Drop Python 3.9 support, add Python 3.14 support. Raise minimum Python version to 3.10, modernize type annotations (`Optional`/`Union` to `X | Y` syntax). #216
  - Add optional `reload` parameter to `set_random_seed()` that regenerates random obstacles with the new seed when set to `True`. #210
  - Default animation filename to the world name when not explicitly specified. #221

- Fix:
  - Add grid-based collision detection for obstacle maps using grid array lookup for faster detection, cache STRtree in `ObstacleMap`. #205

- Refactor:
  - Add input validation decorators (`validate_shape`, `validate_length`, `ensure_column_vector`, `ensure_numpy`) for kinematics and utility functions. #209

- Docs:
  - Refine README. #222
  - Add grid map configuration and path planning documentation. #215

## 2.9.0 (2026-01-26)

This version adds multi-environment support with instance-based parameters, allowing multiple independent simulation environments to run simultaneously. It also introduces 1D ToF sensor support and keyboard improvements.

- Features:
  - Add 1D ToF (Time-of-Flight) sensor support by setting lidar2d sensor `number: 1` and `angle_range: 0`. ([#200](https://github.com/hanruihua/ir-sim/pull/200))
  - Add multi-environment keyboard switching support. Only one environment responds to keyboard input at a time; switching occurs via mouse click or focus events. ([#192](https://github.com/hanruihua/ir-sim/pull/192))
  - Add `y` key to toggle display render window on/off. ([#194](https://github.com/hanruihua/ir-sim/pull/194))

- Refactor:
  - Environment parameters (`env_param`, `world_param`, `path_param`) are now instance-based rather than global, enabling proper multi-environment support. ([#191](https://github.com/hanruihua/ir-sim/pull/191))

- Fix:
  - Fix `robot` property to raise `IndexError` with clear message when no robots exist. ([#188](https://github.com/hanruihua/ir-sim/pull/188))
  - Fix `save_figure` to handle filenames with multiple dots correctly. ([#188](https://github.com/hanruihua/ir-sim/pull/188))
  - Fix type annotations for `get_group_by_name`, `get_obstacle_info_list`, `get_robot_info_list`, and `random_obstacle_position`. ([#188](https://github.com/hanruihua/ir-sim/pull/188))
  - Fix `set_ax_viewpoint` to handle `None` objects parameter. ([#188](https://github.com/hanruihua/ir-sim/pull/188))
  - Add `NotImplementedError` for 3D state generation and uniform distribution (not yet implemented). ([#188](https://github.com/hanruihua/ir-sim/pull/188))

- Docs:
  - Add changelog and contributing pages to documentation. ([#203](https://github.com/hanruihua/ir-sim/pull/203))
  - Improve custom behavior tutorial and examples. ([#193](https://github.com/hanruihua/ir-sim/pull/193))
  - Fix formatting issues in documentation. ([#190](https://github.com/hanruihua/ir-sim/pull/190))

- Tests:
  - Refactor and improve test coverage from 94% to 97%. ([#189](https://github.com/hanruihua/ir-sim/pull/189))
  - Add tests for multi-env keyboard switching and display toggle.

## 2.8.2 (2026-01-05)

- Features #183:
  - Add `group_name` YAML parameter to help user manage the objects in the same group.
  - Add `show_goal_text` YAML parameter to decide whether to show the goal text on the plot.
  - Add `get_group_by_name` function to get the objects in the same group by the group name.
  - Update related documentation
  
- Fix:
  - Fix Group ID parameter conflict issue #180 #183
  - Fix group behavior warning issue e8ca7df

## 2.8.1 (2025-12-13)

Hotfix: Fix the autoapi extension issue in the documentation.

## 2.8.0 (2025-12-12)

This version add the feature of `group_behavior` to support group-level behavior for all objects within the same group, which is more efficient for coordinated behaviors (like swarm or crowd simulation) as it computes actions for all members in a single step. The chinese (中文) version documentation is also supported.

- Features:
  - Add `group_behavior` YAML parameter to support group-level behavior for all objects within the same group.
  - Integrate `GroupBehavior` class to handle group-level logic, allowing for both function-based and class-based behaviors.
  - Add ORCA (Optimal Reciprocal Collision Avoidance) behavior support implemented by `pyrvo` library, this behavior can be configured in the YAML file.
  - Update `behavior_registry` to support registration of behavior classes and group behavior classes using decorators (`@register_behavior_class`, `@register_group_behavior_class`).
  - Add `viewpoint` YAML parameter for rendering the plot with the viewpoint of the object.

- Docs:
  - Support chinese version documentation.
  - Update documentation for `group_behavior` configuration, including ORCA parameters.

- Fix:
  - rng random in generate_polygon function
  - Group index increment issue

## 2.7.5 (2025-10-26)

- Features:
  - Add features to set the seed in random environment generation for reproducibility. Simply add the seed parameter to the make function (e.g., `env = irsim.make("random_obstacle.yaml", seed=2)`) or set the seed using the `env.set_random_seed` function followed by `env.reload()`. See usage `random_obstacle_seed` for details.
  - Add ORCA example (behavior) in ir-sim, implemented by PyRVO, a Python binding of the classic ORCA algorithm (C++ version, high efficiency). See `usage orca world` for details.

- Bug fixes:
  - Fix issue where sampling time did not work.
  - Fix documentation errors.

## 2.7.4 (2025-10-06)

- Features:
  - Add state normalization and an input-checking decorator function.
  - Add new key `F5` to debug the environment. In debug mode, the environment pauses and waits for the next F5 to continue; press Space to exit debug mode.
  - Add new key `v` to save the current figure.
  - Add flags for reload, debug, and quit.

- Bug fixes:
  - Fix keyboard issues.
  - Fix goal plot issues.

- Style:
  - Organize plot function for patch plot.
  - Organize logger info.

## 2.7.3 (2025-09-20)

- Features:
  - Switch the default keyboard backend to `pynput` (global keyboard hook), with automatic fallback to Matplotlib (`mpl`) when `pynput` is unavailable. Note: `mpl` can introduce delays when plotting many objects.
  - Parity for the `pynput` keyboard backend with `mpl`:
    1) Keyboard input is handled only when the figure window is focused.
    2) Add a `global_hook` option in the keyboard config to allow input when the figure window is unfocused.
    3) Implement `reload` and `quit` for the `pynput` backend.
  - Add an environment-level `quit` function.
  - Rename keyboard handlers in `keyboard_control.py`: `_on_release` → `_on_pynput_release`, `_on_press` → `_on_pynput_press`.

- Bug fixes:
  - Correct goal plot alpha handling.
  - Set default sample time to match step time.
  - Fix random obstacle plotting.
  - Fix GUI YAML example in the usage docs.
  - Resolve LiDAR step timing for dynamic objects (LiDAR updates after all object poses are updated).
  - Fix keyboard issue on macOS.

- Docs:
  - Clarify sensor update order.
  - Document keyboard control using the `pynput` backend.

## 2.7.2 (2025-08-31)

- Features:
  - Add a new gui section to the YAML configuration for keyboard and mouse controls. see [gui configuration](https://ir-sim.readthedocs.io/en/latest/yaml_config/configuration.html#gui-configuration) 
  
  - Change the default keyboard backend to Matplotlib (`mpl`), which uses figure window key events. The `mpl` backend is active when the Matplotlib figure window is focused. The `pynput` backend, which provides a global keyboard hook, remains supported and can be selected in YAML.
  
  - Add `env.reload()` to reload the environment on the fly, enabling YAML changes to be applied without closing the Matplotlib figure window.
  
  - Add hotkeys to configure and update environment settings, available in both `auto` and `keyboard` control modes:
    - `r`: Reset the environment
    - `space`: Pause/Resume the environment
    - `esc`: Quit the environment
    - `x`: Switch between keyboard and auto control modes
    - `l`: Reload the environment and apply the updated YAML without closing the Matplotlib figure window
  
  - update corresponding documentation and usage.

## 2.7.1 (2025-08-25)

- Features:
  - Add `name` attribute for the object. It can be configured in the yaml file. The duplicate name check is added to ensure there are no duplicate names.
  - Clearify the `env.step` action order: 1st. keyboard control; 2nd. input action; 3rd. behavior control.
  - Add `env.get_object_by_name` and `env.get_object_by_id` function to get the object by name and id.

- Bug Fixes:
  - Fix error in documentation and function comments.

## 2.7.0 (2025-08-10)

This version improves the CI pipeline, GitHub Actions workflows, linting, and formatting to ensure consistent style and faster checks, with no API changes.

- Workflow improvements:
  - Adopted `uv` to manage the project and dependencies; pyproject.toml is now uv-managed.
  - Using `uv.lock` to lock the dependencies.
  - Using `Ruff` for linting and formatting (replacing `Black`).
  - Added type hint and Using `ty` for type checking.
  - Added `pre-commit` configuration (.pre-commit-config.yaml) to run linting and formatting before commits.
  - Reorganized GitHub Actions workflows to test the API and enforce code style.
  - Added issue templates; dependabot.yml; Contributing;

- Bug fixes:
  - Fixed documentation errors.
  - Fixed 3D plot title.

- Folder structure:
  - Renamed `doc/` to `docs/`.
  - Moved `irsim/usage/` to `usage/` at the repository root.

## 2.6.1 (2025-07-28)

- Bug Fixes:
  - Fix documentation error.

- Features:
  - Add WrapTo2Pi function.
  - WrapTo2Pi for lidar and fov angle range.

## 2.6.0 (2025-07-21)

This version is a major update of the documentation website. The new website is more user-friendly and easier to navigate the parameters usage and the API.

- Main Features
  - Add version switcher to the documentation.
  - Refine the documentation style.
  - Refine the comments and code style.

- Bug Fixes:
  - Extract item from ndarray
  - Fix goal orientation and traj keep length
  - Fix gif generation bug

- API Changes:
  - Rename `global_param` folder to be `config`. All the call of the `global_param` should be replaced to `config`.
  - Rename `keep_length` to `keep_traj_length` and `keep_trail_length`.

## 2.5.5 (2025-06-29)

- New Features:
  - Add environment pause and resume function. You can pause/resume the environment by pressing `space` key in the keyboard control. see [keyboard control documentation](https://ir-sim.readthedocs.io/en/stable/usage/configure_keyboard_Mouse_control.html) for detail.
  - Add environment title to show current simulation time and robots status. You can also customize the title by setting the `env.set_title` function. see [make env documentation](https://ir-sim.readthedocs.io/en/stable/usage/make_environment.html) for detail.
  - Change the default figure pixel (size) to be 1000x800.
  
- Enhancements:
  - Refine code style, log warning output, and website documentation.


## 2.5.4 (2025-06-16)

- Bug Fixes:
  - Fix the pynput import error

## 2.5.3 (2025-06-15)

- New Features:
  - Add GUI module, including keyboard and mouse control. 
  - Add mouse control documentation.
  - Make the object default goal to be None.

- Bug Fixes:
  - Fix the backend error for macos system.
  - Fix zorder issue for the object plot.
  - Fix the object collision check issue. 

- API Changes:
  - Add `mouse_left_pos`, `mouse_right_pos`, and `mouse_pos` attributes to the environment for mouse control.
  - Move keyboard_control.py to the gui folder. Thus the api of the keyboard is changed, such as from `env.alt_flag` to `env.keyboard.alt_flag`. 

## 2.5.2 (2025-06-02)

- Bug Fixes:
  - Fix the bug of the clear components.


## 2.5.1 (2025-06-02)

- Bug Fixes:
  - Fix the goal plot coordinate bug.
  - Fix grammar, format, and typos in the documentation and comments.
  - Uniform the name of `accer` to `acce` for acceleration parameter.
  - Remove state check warning for obstacles.

- New Features:
  - Add `center` for circular object.

## 2.5.0 (2025-05-26)

This version improves performance (approximately 40% speed improvement) by refactoring the object plot function and the geometry transform operation for large environments.

- New Features:
  - Refactor the object plot function using Matplotlib patch transforms.  
  - Add new object plot features and API.  
  - Refactor the geometry-transform operation.  
  - Improve test coverage.  
  - Add a set-laser-color function.  
  - Refine documentation and the to-do list.  
  - Add a UV lock file for the project.  

- Bug Fixes:
  - Fix bugs in object plot.  
  - Rename `init_vertices` to `original_vertices`.  
  - Rename `init_geometry` to `original_geometry`.  
  - Fix warning messages.

## 2.4.4 (2025-05-06)

- Bug Fixes:
  - Fix geometry tree bug
  - Fix 3D plot bug

- New Features:
  - Add rrt star path planner
  - Add neighbor_threshold parameter for the rvo behavior

- Enhancements:
  - Update the distance function to accelerate the rvo algorithm
  - Update the robot image

## 2.4.3 (2025-04-30)

- Bug Fixes:
  - Fix lidar offset plot bug.
  
- New Features:
  - Implement several classic path planner, A star, RRT, and PRM adapted from python robotics repo.
  - Add draw quiver functions
  - Add world plot parameters in yaml file.
  - Update requirements.

## 2.4.2 (2025-04-19)

- Bug Fixes:
  - Change omni robot default state dim to be 3.
  - Remove the check_collision and arrive property in the env_base.
  - Fix bugs in test cases; Remove some old features (#50).

- New Features:
  - Reorganize the logger functions.
  - Add object heading and orientation (#48).
  - Formulate the geometry tree for the collision check
  - Improve test coverage of this code (#50).
  
## 2.4.1 (2025-04-02)

- Bug Fixes:
  - Fix the polygon trail type bug.

- New Features:
  - Make sure the obstacles are valid polygons.
  - Add functions to set the laser color.
  - Env can be initialized without yaml files.
  - Add the render `mode` to select the objects to render. `static`, `dynamic`, `all`.
  - Enhance readme and Documentation.

## 2.4.0 (2025-03-20)

- New Features:
  - Add binary map generated from the 3D scene dataset (Hm3d).
  - Accelerate collision check for larger binary map.
  - Support Multiple Goal setting.
  - Add the requirement files. 
  - Set random goals call for objects.
  
- Bug Fixes:
  - Fix the bug of the collision mode, unobstructed obstacles will not be considered in the collision check.
  - Fix the typo in readme and documentation.
  - Fix the error in log message.
  - Fix the multi-object keyboard control error. 

## 2.3.6 (2025-03-12)

- Bug Fixes:
  - Lidar2d sensor pass through the unobstructed objects now, see usage: `05lidar_world` for detail.
  - Fix the matplotlib backend error when running in the headless server.
  - Fix the error of object vertices.
  - Fix the plot parameter name: edgecolor -> trail_edgecolor; linewidth -> trail_linewidth;

- New Features:
  - Add the `obj_linestyle` parameter for the object to set the line style of the object edge. see usage: `05lidar_world` for detail.
  - Update object property comments and API documentation.

## 2.3.5 (2025-02-27)

- Bug Fixes:
  - Dimension of init vertices for the polygon object

- New Features:
  - Complete the feature of show_text for the object and add abbr name for the object, run usage: 06multi_objects_world for detail.
  - Add init parameters for the set_goal function.
  - Add add_object, add_objects, delete_object, delete_objects functions for the environment to support adding or eliminating obstacles.
  - Add get_Gh function for the object.
  - Update type hint for the functions and format the code with black.
  
## 2.3.4 (2025-02-18)

- Bug Fixes:
  - omni robot dynamics
  - rvo zero division
  - python version compatibility

- New Features:
  - Update random_obstacle_position function to support selection of obstacles and non-overlapping features.
  - Support saving the animation as video.
  
## 2.3.2 (2025-01-28)

ir-sim 2.3.2 is a bug fix release with no new features compared to 2.3.1.

## 2.3.1 (2025-01-26)

- Update relevant documentation.
- Fix some bugs
- New Features:
  - Add FOV for the object, see usage 15fov_world for detail.
  - Add arguments for function WrapToPi.
  - Add the role selection for the behaviors.

## 2.3.0 (2024-12-22)

**Major Version Update:** 

- Publish the documentation for the project.
- Add coverage tests for the project.
- Refactor the kinematics handler and geometry handler to configure the robot and obstacles.
- Reorganize the lidar2d step function to improve its performance.
- Update the comments for the functions.
- Fix some bugs in the project.
- Add a 3D plotting environment.

## 2.2.6 (2024-11-22)

- Refactor the behavior library and add a custom behavior interface.
See usage: 13custom_behavior for details.
- Add a default name for YAML files, matching the Python script name.
See usage: 12dynamic_obstacle for details.
- Change the trajectory visualization style.
See usage: 02robot_world for details.
- Reconstruct the save_figure function.
See usage: 07renderw_world for details.
- Fix the 'display' bug in the env.end() function.

## 2.2.5 (2024-10-17)

- Convert the GIF file to readme links to reduce the repository size
- Modify the visualization of the arrow for the robot
- Adjust figure size by pixel
- Add reset for world time
- Change the matplotlib backend to TkAgg
- Fix some bugs on the visualization

## 2.2.4 (2024-09-17)

- Fix collision avoidance bug for obstacles
- Arrange the kinematics functions
- Add the state_shape and vel_shape for object_base
- Format all python code with black
- Complete the function comments and generate api documentation

## 2.2.3 (2024-09-01)

- Rename the module name from ir_sim to irsim, rename the package name from ir_sim to ir-sim
- Add citation for the project
- Refine the comments for the functions
- Configure the readthedoc and sphnix for documentation
- Add the attribute unobstructed for obejcts, see usage: obstace_world for detail
- Fix the state_dim bug

## 2.2.0 (2024-08-30)

- Rename the module from ir_sim to irsim, rename the package name from ir_sim to ir-sim
- Add citation for the project
- Refine the comments for the functions


## 2.1.4 (2024-08-19)

- Update function comments
- Update the readme
- Add interface to change the object distribution in the environment
- Add Feature of obstacles random in the environment

## 2.1.3 (2024-08-11)
- Fix errors in usages
- delete some old files
- Fix some bugs

## 2.1.2 (2024-08-04)

- Fix bug for omni dynamics robots
- Fix bug for rvo behavior
- Replace the diff description for the object_base


## 2.1.1 (2024-07-15)

- Update the YAML API
- Enhance features in object_base (G, h)
- Expand project development utilities
- Fix some bugs

## 2.1.0 (2024-03-29)

Big Version

- Reformulate the whole project framework, all the objects are developed by the object base
- Using shapely to construct the geometry for the robot and obstacles
- Reconstruct the YAML interface
- Add the behavior library for the objects
- Add the object factory to create the objects
- Add env logger to record and print the environment status

## 1.1.12 (2023-11-02)

Update the refresh of the show_trail
Add set robot goal method
Fix some bugs


## 1.1.11 (2023-04-28)

Add the function to change the edgecolor
Add repeat mkdirs
Fix some bugs

## 1.1.10 (2023-04-12)

- Fix some bugs
- Add the collision mode 'unobstructed'
- Add draw box function
- Add radius for obstacle


## 1.1.9 (2023-03-20)

- Fix some bugs
- Add features for obstacles.


## 1.1.8 (2023-02-27)

- Add map obstacles
- Fix bugs of reset robot
- Add different car models

## 1.1.7 (2023-01-16)

- Fix bugs of pyproject.toml
