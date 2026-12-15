# Path planning

A planner computes a path in the x-y plane. `env.draw_trajectory(path)` displays it. To move the robot along the path, pass waypoints to a controller.

## Quick example

Save the YAML as `path_planning.yaml` and run the Python script beside it. Set `show_animation=True` to watch A\* explore the grid.

::::{tab-set}

:::{tab-item} Python
```python
import irsim
from irsim.lib.path_planners import AStarPlanner

env = irsim.make("path_planning.yaml")
try:
    env_map = env.get_map(resolution=0.1)
    planner = AStarPlanner(env_map)
    start = env.robot.state[:2, 0]
    goal = env.robot.goal[:2, 0]
    path = planner.planning(start, goal, show_animation=False)

    if path is not None and path.shape[1] > 1:
        env.draw_trajectory(path)
    else:
        print("No path to draw. Check whether start and goal share a cell.")
finally:
    env.end(5)
```
:::

:::{tab-item} YAML (path_planning.yaml)
```yaml
world:
  height: 20
  width: 30
  step_time: 0.1
  obstacle_map:           # procedural occupancy grid, built at load time
    name: perlin
    resolution: 0.1
    complexity: 0.08
    fill: 0.15
    fractal: 1
    attenuation: 0.5
    seed: 56

robot:
  - kinematics: {name: 'diff'}
    shape: {name: 'circle', radius: 0.2}
    state: [2, 2, 0]
    goal: [24, 16, 0]
```
:::

:::{tab-item} Demonstration

```{image} https://raw.githubusercontent.com/IR-SIM/ir-sim-gifs/main/path_planning/path_planning.gif
:alt: A-star search expanding over an occupancy map before drawing its final path
:width: 500px
:align: center
```
:::

::::

## Read the result

A successful search returns a NumPy array of shape `(2, N)`. Each column holds one `[x, y]` point, ordered **from goal to start**. Draw the array directly. For a controller that expects one waypoint per row in travel order, use `waypoints = path[:, ::-1].T`.

Check the result before indexing it. On failure, JPS and the RRT family return `None`, PRM returns an empty `(2, 0)` array, and A\* can return the goal alone. A single point can also be valid when the start and goal share a grid cell.

You can also read the start and goal from `env.get_robot_state()` and `env.get_robot_info().goal`. Select `[:2, 0]` for the x and y coordinates. With `behavior: {name: dash}`, call `env.robot.set_goal(waypoints.tolist())` before the simulation loop to follow the route. Check clearance first because `dash` does not avoid obstacles.

## Supported algorithms

The [runnable examples](https://github.com/hanruihua/ir-sim/tree/main/usage/20path_planning) share one scene. To switch planners, change the constructor and keep the same `planning()` and `draw_trajectory()` calls.

| Planner | Search method | Example script |
| --- | --- | --- |
| `AStarPlanner` | A\* finds a shortest path on an eight-connected grid | `path_planning_astar.py` |
| `JPSPlanner` | Jump Point Search skips redundant cells on open, uniform-cost grids | `path_planning_jps.py` |
| `RRT` | Grow a tree towards random samples to find a feasible path | `path_planning_rrt.py` |
| `RRTStar` | Rewire the tree to shorten paths (RRT\*) | `path_planning_rrt_star.py` |
| `InformedRRTStar` | Focus RRT\* sampling on paths that could improve the current solution | `path_planning_informed_rrt_star.py` |
| `PRMPlanner` | Build and search a roadmap for each query | `path_planning_prm.py` |

## Planner constructors

`env.get_map()` combines the [occupancy grid](configure_grid_map.md) with Shapely obstacle geometry. A\* and JPS check grid cells, so allow extra clearance for the robot's footprint. The RRT family checks the robot's shape at a fixed heading. PRM models the robot as a disc.

```python
from irsim.lib.path_planners import (
    AStarPlanner,
    JPSPlanner,
    RRT,
    RRTStar,
    InformedRRTStar,
    PRMPlanner,
)

AStarPlanner(env_map)
JPSPlanner(env_map)
RRT(env_map, robot=env.robot, expand_dis=1.5, max_iter=5000)
RRTStar(env_map, robot=env.robot, expand_dis=1.5, max_iter=5000)
InformedRRTStar(env_map, robot=env.robot, expand_dis=1.5, max_iter=5000)
PRMPlanner(env_map, robot_radius=env.robot.radius, n_sample=500, n_knn=10)
```

:::{dropdown} Planner parameters and search statistics
- `resolution` requests the cell size in metres (default 0.1). A coarser grid retains occupied cells. A finer request cannot add detail to an existing grid.
- For the RRT family, `expand_dis` limits each extension in metres (1.0 for RRT, 1.5 for the star variants). `max_iter` limits search iterations (default 500). After success, `planner.end.cost` is the path cost and `len(planner.node_list)` counts stored nodes.
- Set `search_until_max_iter=True` to keep improving the route after finding a path. This defaults to `False` for RRT\* and `True` for Informed RRT\*.
- For PRM, `robot_radius` sets clearance in metres. `n_sample` sets the sampling target (default 500) and `n_knn` limits connections per node (default 10).
- Call `planner.planning(start, goal, show_animation=True)` to display the search. Use `False` to skip intermediate frames.
:::

See the `irsim.lib.path_planners` section of the {doc}`API Reference <../api/index>` for the full planner API.
