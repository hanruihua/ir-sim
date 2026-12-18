"""Test the same theme files and render path that contributors use."""

import os

import numpy as np
import pytest
import shapely
import yaml
from matplotlib import image, rc_context
from matplotlib import pyplot as plt
from matplotlib.colors import to_rgba
from matplotlib.patches import Arrow, Polygon

import irsim
from irsim.config import palette_param, theme
from irsim.config.palette_param import PaletteParam
from irsim.util import find_file

SCENE = """
world: {width: 10, height: 10, plot: {theme: ocean}}
robot:
  kinematics: {name: diff}
  state: [2, 4, 0]
  shape: {name: circle, radius: 0.4}
  plot: {show_trajectory: true, show_goal: true}
  sensors:
    - {name: lidar2d, number: 31, range_max: 5}
obstacle:
  shape: {name: circle, radius: 1.0}
  state: [5, 4, 0]
"""


def _write(folder, filename, text):
    path = os.path.join(folder, filename)
    with open(path, "w", encoding="utf-8") as stream:
        stream.write(text)
    return path


@pytest.fixture(autouse=True)
def isolated_themes(monkeypatch):
    monkeypatch.setattr(theme, "_loaded", {})


@pytest.fixture
def scene(tmp_path):
    return _write(tmp_path, "scene.yaml", SCENE)


@pytest.fixture
def catalog(tmp_path, monkeypatch):
    monkeypatch.setattr(theme, "_ROOT", os.path.join(tmp_path, "themes"))
    os.mkdir(theme._ROOT)
    return theme._ROOT


def test_catalog():
    files = theme.theme_files()
    built_in = {"default", "inkwash", "modern", "ocean"}
    assert built_in <= files.keys()
    assert irsim.list_themes() == sorted(files)
    for name, path in files.items():
        assert theme.get_theme(name).cycle
        data = theme.read_theme(path)
        assert data["name"] == name
        assert data["author"].strip()
        assert data["description"].strip()
        if name not in built_in:
            assert data["colors"] or data["styles"]
    assert theme.read_theme(files["inkwash"])["reference"].startswith("https://")


def test_catalog_uses_yaml_name(catalog):
    _write(catalog, "draft.yaml", "name: Blueprint\ncolors: {robot: navy}")
    assert irsim.list_themes() == ["blueprint"]


@pytest.mark.parametrize("name", ["default", "ocean", "modern", "inkwash"])
def test_export(tmp_path, name):
    path = irsim.export_theme(name, os.path.join(tmp_path, "深海Map.yaml"))
    assert isinstance(path, str)
    with open(path, encoding="utf-8") as stream:
        data = yaml.safe_load(stream)
    assert data["name"] == "深海map"
    assert set(data) == {"name", "colors", "styles"}
    assert "styles" not in data["colors"]
    assert data["styles"] == theme.get_theme(name).styles
    assert theme.get_theme(irsim.theme_load(path)) == theme.get_theme(name)
    with pytest.raises(FileExistsError):
        irsim.export_theme("modern", path)


@pytest.mark.parametrize(
    "text",
    [
        "",
        "colors: {typo: red}",
        "colors: {robot: bad-color}",
        "colors: {cycle: []}",
        "colors: {cycle: red}",
        "colors: {cycle: [red, 42]}",
        "colors: {traj_width: 0.1}",
        "colors: {arrow_style: red}",
        "colors: {}\narrow_style: modern",
        "styles: {arrow_style: unknown}",
        "styles: {outline_style: unknown}",
        "styles: {traj_style: dotted-line}",
        "styles: {keep_traj_length: -1}",
        "styles: {keep_traj_length: 1.5}",
        "styles: {keep_traj_length: true}",
        "styles: {goal_alpha: true}",
        "styles: {traj_alpha: 1.1}",
        "styles: {lidar_alpha: -0.1}",
        "styles: {obj_linewidth: -1}",
        "styles: {obj_linewidth: .inf}",
        "styles: {show_goal: true}",
        "styles: {traj_width: 0.1}",
        "styles: {arrow: gold}",
        "styles: []",
        "base: default",
        "colors: {}\nbase: modern",
        "colors: {}\nfoo: bar",
        "colors: {}\nsource: https://example.com",
        "colors: red",
    ],
)
def test_bad_theme(tmp_path, text):
    path = _write(tmp_path, "bad.yaml", "name: Bad\n" + text)
    with pytest.raises(ValueError, match=r"bad\.yaml"):
        irsim.theme_load(path)


@pytest.mark.parametrize("header", ["", "name: 42", "name: '  '", "name: MODERN"])
def test_invalid_or_reserved_name(tmp_path, header):
    path = _write(tmp_path, "custom.yaml", header + "\ncolors: {robot: red}")
    with pytest.raises(ValueError, match=r"name|Duplicate"):
        irsim.theme_load(path)


def test_theme_file_lookup(catalog, tmp_path, monkeypatch):
    _write(catalog, "blueprint.yaml", "name: blueprint\ncolors: {robot: navy}")
    _write(tmp_path, "blueprint.yaml", "name: Local\ncolors: {robot: gold}")
    monkeypatch.syspath_prepend(tmp_path)

    assert theme.read_theme("blueprint.yaml")["name"] == "local"
    assert irsim.theme_load("blueprint.yaml") == "local"
    assert theme.get_theme("blueprint").robot == "navy"
    with pytest.raises(FileNotFoundError):
        theme.read_theme("missing.yaml")


def test_theme_load_in_make(tmp_path, env_factory):
    scene = _write(tmp_path, "scene.yaml", SCENE.replace("ocean", "cobalt"))
    path = _write(tmp_path, "draft.yaml", "name: cobalt\ncolors: {robot: navy}")
    first = env_factory(scene, theme_load=path)
    assert first.robot.color == "navy"
    with pytest.raises(ValueError, match="Unknown theme"):
        theme.get_theme("draft.yaml")
    _write(tmp_path, "draft.yaml", "name: cobalt\ncolors: {robot: gold}")
    second = env_factory(scene, theme_load=path, theme="modern")
    assert second.robot.color == theme.get_theme("Modern").robot
    assert first.robot.color == "navy"
    first.reload()
    assert first.robot.color == "gold"


def test_community_theme(catalog, monkeypatch):
    _write(catalog, "sea.yaml", "name: ocean\ncolors: {robot: cyan}")
    _write(
        catalog,
        "mine.yaml",
        "name: cobalt\nauthor: contributor\ncolors: {arrow: gold}",
    )
    assert irsim.list_themes() == ["cobalt", "ocean"]
    monkeypatch.setattr(palette_param[0], "robot", "navy")
    assert theme.get_theme("cobalt") == PaletteParam(robot="navy", arrow="gold")
    assert theme.get_theme("ocean").robot == "cyan"
    with pytest.raises(ValueError, match="Unknown theme"):
        theme.get_theme("mine")


def test_modern_arrow_follows_robot(scene, env_factory):
    env = env_factory(scene, theme="modern")
    robot = env.robot
    arrow = robot.arrow_patch
    assert isinstance(arrow, Polygon)
    assert arrow.get_facecolor() == to_rgba("white")
    for _ in range(2):
        env.step(np.array([[0.5], [0.8]]))
        env.render()
        assert robot.arrow_patch is arrow
        points = arrow.get_transform().transform(arrow.get_xy())
        offsets = (
            robot.ax.transData.inverted().transform(points) - robot.position.ravel()
        )
        assert np.linalg.norm(offsets, axis=1).max() < robot.radius
        direction = np.array([np.cos(robot.heading), np.sin(robot.heading)])
        np.testing.assert_allclose(offsets[0], 0.75 * robot.radius * direction)


@pytest.mark.parametrize(
    "shape",
    [
        {"name": "polygon", "vertices": [[0, 0], [2, 0], [0, 2]]},
        {
            "name": "polygon",
            "vertices": [[0, 0], [3, 0], [3, 1], [1, 1], [1, 3], [0, 3]],
        },
        {"name": "circle", "radius": 0.4, "center": [1, 0]},
    ],
    ids=["triangle", "concave", "offset-circle"],
)
@pytest.mark.parametrize("projection", ["2d", "3d"])
@pytest.mark.parametrize("kinematics", ["diff", "omni"])
def test_modern_arrow_inside_body(tmp_path, env_factory, shape, projection, kinematics):
    data = yaml.safe_load(SCENE)
    data["robot"]["shape"] = shape
    data["robot"]["kinematics"]["name"] = kinematics
    data["robot"]["state"] = [2, 2, 0.4]
    data["robot"]["plot"]["show_arrow"] = True
    scene = _write(tmp_path, "polygon.yaml", yaml.safe_dump(data))
    env = env_factory(scene, theme="modern", projection=projection)
    robot = env.robot
    for step in range(3):
        if step:
            env.step([0.4, 0.7])
            env.render()
        arrow = robot.arrow_patch
        if projection == "3d":
            points = np.asarray(arrow._segment3d)[:, :2]
        else:
            points = robot.ax.transData.inverted().transform(
                arrow.get_transform().transform(arrow.get_xy())
            )
        polygon = shapely.Polygon(points)
        assert polygon.area > 0
        assert robot.geometry.contains(polygon)


def test_arrow_style_overrides(scene, tmp_path, env_factory):
    path = _write(
        tmp_path,
        "mine.yaml",
        "name: Gold\ncolors: {arrow: gold}\nstyles: {arrow_style: modern, traj_alpha: 0.2}",
    )
    palette = theme.get_theme(irsim.theme_load(path))
    assert palette.styles["arrow_style"] == "modern"
    assert palette.styles["traj_alpha"] == 0.2
    assert palette.robot == theme.get_theme("default").robot
    with open(scene, "w") as stream:
        stream.write(SCENE.replace("show_goal: true", "arrow_style: classic"))
    robot = env_factory(scene, theme="Gold").robot
    assert isinstance(robot.arrow_patch, Arrow)
    assert robot.arrow_patch.get_facecolor() == to_rgba("gold")


def test_theme_styles(scene, tmp_path, env_factory):
    path = _write(
        tmp_path,
        "plot.yaml",
        """
name: Plot
colors: {robot_edge: navy, trajectory: purple}
styles:
  obj_linewidth: 2
  goal_alpha: 0.7
  traj_style: "--"
  traj_alpha: 0.2
  fov_alpha: 0.1
  lidar_alpha: 0.4
""",
    )
    with open(scene, "w") as stream:
        stream.write(
            SCENE.replace("show_goal: true", "show_goal: true, show_fov: true")
        )
    env = env_factory(scene, theme_load=path, theme="Plot")
    env.step()
    env.render()
    robot = env.robot
    assert robot.object_patch.get_edgecolor() == to_rgba("navy")
    assert robot.object_patch.get_linewidth() == 2
    assert env.obstacle_list[0].object_patch.get_linewidth() == 2
    assert robot.goal_patch.get_alpha() == 0.7
    assert robot.trajectory_line[0].get_color() == "purple"
    assert robot.trajectory_line[0].get_linestyle() == "--"
    assert robot.trajectory_line[0].get_alpha() == 0.2
    assert robot.fov_patch.get_alpha() == 0.1
    assert robot.lidar.laser_LineCollection.get_alpha() == 0.4
    robot.plot_goal(robot.ax, robot.goal)
    assert robot.goal_patch.get_alpha() == 0.7
    robot.plot_goal(robot.ax, robot.goal, goal_alpha=0)
    assert robot.goal_patch.get_alpha() == 0


@pytest.mark.parametrize("sensor", ["alpha: 0", "alpha: 0.1, plot: {alpha: 0}"])
def test_scene_overrides_style_only_theme(tmp_path, env_factory, sensor):
    path = _write(
        tmp_path,
        "style.yaml",
        "name: Style\nstyles: {traj_alpha: 0.2, lidar_alpha: 0.4}",
    )
    text = SCENE.replace("show_goal: true", "traj_alpha: 0.6")
    scene = _write(tmp_path, "world.yaml", text.replace("range_max: 5", sensor))
    robot = env_factory(scene, theme_load=path, theme="Style").robot
    assert robot.color == PaletteParam().robot
    assert robot.trajectory_line[0].get_alpha() == 0.6
    assert robot.lidar.alpha == 0


def test_catalog_errors(catalog):
    _write(catalog, "a.yaml", "name: A\ncolors: {}")
    duplicate = _write(catalog, "b.yaml", "name: a\ncolors: {}")
    with pytest.raises(ValueError, match="Duplicate"):
        irsim.list_themes()
    os.remove(duplicate)
    with pytest.raises(ValueError, match="Unknown theme"):
        theme.get_theme("missing")
    _write(catalog, "Bad Name.yaml", "colors: {}")
    with pytest.raises(ValueError, match="filename"):
        irsim.list_themes()


def test_registration_and_overrides(scene, tmp_path, env_factory):
    path = _write(
        tmp_path,
        "mine.yml",
        "name: Cobalt\ncolors: {robot: navy, arrow: gold, lidar_hit: gold}",
    )
    data = yaml.safe_load(SCENE)
    assert irsim.theme_load(path) == "cobalt"
    assert "cobalt" in irsim.list_themes()
    os.remove(path)
    data["world"]["plot"]["theme"] = "COBALT"
    data["robot"]["plot"].update(goal_color="purple", traj_color="lime")
    data["robot"]["sensors"][0]["plot"] = {"color": "red", "hit_color": None}
    data["obstacle"]["color"] = "green"
    with open(scene, "w") as stream:
        yaml.safe_dump(data, stream)
    env = env_factory(scene)
    assert env.robot.color == "navy"
    assert env.robot._object_plot.options.arrow.color == "gold"
    assert env.robot._object_plot.options.goal.color == "purple"
    assert env.robot.trajectory_line[0].get_color() == "lime"
    assert env.robot.lidar.color == "red"
    assert env.robot.lidar._hits is None
    assert env.obstacle_list[0].color == "green"
    env2 = env_factory(scene, theme="ocean")
    assert env2.robot.color == theme.get_theme("ocean").robot


@rc_context({"xtick.labelcolor": "green", "axes.titlecolor": "orange"})
def test_isolated_factories_and_reload(scene, env_factory):
    original = palette_param.robot
    ocean = env_factory(scene)
    modern = env_factory(scene, theme="modern")
    for env, name in [(ocean, "ocean"), (modern, "modern"), (ocean, "ocean")]:
        p = theme.get_theme(name)
        env.step()
        env.render()
        assert env.robot.color == p.robot
        assert env.robot._object_plot.options.goal.color == p.goal
        assert env.obstacle_list[0].object_patch.get_edgecolor() == to_rgba(
            p.obstacle_edge
        )
        assert env.robot.lidar.color == p.lidar
        assert env.robot._object_plot.options.arrow.color == p.arrow
        assert env.create_robot(kinematics={"name": "diff"}).color == p.robot
        assert env.robot.ax.figure.get_facecolor() == to_rgba(p.background)
        assert env.robot.ax.title.get_color() == p.foreground
    assert palette_param.robot == original
    with open(scene, "w") as stream:
        stream.write(SCENE.replace("theme: ocean", ""))
    ocean.reload()
    ocean.render()
    ax = ocean.robot.ax
    assert ax.title.get_color() == "orange"
    assert ax.get_xticklabels()[0].get_color() == "green"
    assert ocean.robot.color == PaletteParam().robot
    assert ocean.robot.lidar._hits is None
    assert ax.figure.get_facecolor() != to_rgba(theme.get_theme("ocean").background)


def test_cycle_goals_match_each_robot(scene, env_factory):
    env = env_factory(scene)
    robots = env.object_factory.create_object(
        number=3, kinematics={"name": "diff"}, color="cycle", plot={"show_goal": True}
    )
    env.add_objects(robots)
    p = theme.get_theme("ocean")
    for robot, color in zip(robots, p.cycle[:3], strict=True):
        assert robot.color == color
        assert robot.goal_patch.get_facecolor() == to_rgba(
            color, p.styles["goal_alpha"]
        )


def test_default_overrides_yaml_theme(scene, env_factory, monkeypatch):
    monkeypatch.setattr(palette_param[0], "robot", "navy")
    env = env_factory(scene, theme="DEFAULT")
    assert env.robot.color == "navy"
    assert env.env_config.palette is None
    palette_param.robot = "gold"
    env.reload()
    assert env.robot.color == "gold"


@pytest.mark.parametrize("selection", ["", "theme: default"])
def test_unthemed_draw_defaults(scene, env_factory, selection):
    with open(scene, "w") as stream:
        stream.write(SCENE.replace("theme: ocean", selection))
    env = env_factory(scene)
    ax = env.robot.ax
    ax.set_facecolor("ivory")
    original = palette_param._current
    try:
        palette_param.bind(PaletteParam(laser_highlight="gold", marker="navy"))
        env.reset()
        assert ax.get_facecolor() == to_rgba("ivory")
        env.robot.set_laser_color([0])
        colors = env.robot.lidar.laser_LineCollection.get_colors()
        np.testing.assert_allclose(colors[0, :3], to_rgba("gold")[:3])
        env.draw_points([[1, 1]])
        np.testing.assert_allclose(
            ax.collections[-1].get_facecolor()[0], to_rgba("navy")
        )
    finally:
        palette_param.bind(original)


def test_grid_layer_on_reload(tmp_path, env_factory):
    text = SCENE.replace(
        "width: 10", "obstacle_map: {name: perlin, resolution: 0.2, seed: 7}"
    )
    scene = _write(tmp_path, "grid.yaml", text)
    env = env_factory(scene)
    grid = env.robot.ax.images[0]
    assert grid.get_zorder() == -1
    _write(tmp_path, "grid.yaml", text.replace("theme: ocean", ""))
    env.reload()
    assert env.robot.ax.images[0] is grid
    assert grid.get_zorder() == 0


def test_unthemed_alpha_and_trails(tmp_path, env_factory):
    text = SCENE.replace("theme: ocean", "").replace(
        "show_goal: true", "show_goal: true, goal_alpha: 0.7, show_trail: true"
    )
    scene = _write(tmp_path, "scene.yaml", text.replace("range_max: 5", "alpha: null"))
    with rc_context({"patch.linewidth": 1.5}):
        env = env_factory(scene)
        robot = env.robot
        assert robot.lidar.alpha is None
        assert robot.goal_patch.get_alpha() == 0.7
        robot.plot_goal(robot.ax, robot.goal)
        assert robot.goal_patch.get_alpha() == 0.5
        robot.plot_goal(robot.ax, robot.goal, goal_alpha=None)
        assert robot.goal_patch.get_alpha() is None
        env.step()
        env.step()
        env.render()
        robot.plot_trajectory(robot.ax)
        assert robot.keep_traj_length == 0
        assert not robot.object_patch.get_path_effects()
        assert robot.plot_trail_list[-1].get_linewidth() == 1.5
        robot.plot_trail(robot.ax, robot.state, trail_linewidth=0.8)
        assert robot.plot_trail_list[-1].get_linewidth() == 0.8


def test_unthemed_lidar_draws_nominal_angles(tmp_path, env_factory):
    text = SCENE.replace("theme: ocean", "").replace(
        "range_max: 5", "range_max: 5, noise: true, angle_std: 0.1"
    )
    env = env_factory(_write(tmp_path, "scene.yaml", text), seed=87)
    env.render()
    lidar = env.robot.lidar
    assert not np.array_equal(lidar.cast_angles, lidar.angle_list)
    lines = np.asarray(lidar.laser_LineCollection.get_segments())
    dx, dy = (lines[:, 1] - lines[:, 0]).T
    np.testing.assert_allclose(np.arctan2(dy, dx), lidar.angle_list)


@pytest.mark.parametrize("theme", [None, "modern"])
def test_3d_seed_matches_2_12_1(tmp_path, env_factory, theme):
    scene = _write(
        tmp_path,
        "random.yaml",
        """
world: {width: 16, height: 12}
robot:
  kinematics: {name: diff, noise: true}
  shape: {name: circle, radius: 0.2}
  distribution: {name: random}
  sensors: [{name: lidar2d, number: 9, noise: true, angle_std: 0.05}]
obstacle:
  - number: 2
    distribution: {name: random}
    kinematics: {name: omni}
    shape: {name: circle, random_shape: true}
    behavior: {name: dash, wander: true}
""",
    )
    env = env_factory(scene, projection="3d", seed=87, theme=theme, headless=True)
    env.step([0.3, 0.1])
    np.testing.assert_allclose(
        env.robot.state.ravel(),
        [9.047017856508322, 9.091914745323638, -2.0484949600996303],
        rtol=0,
        atol=1e-12,
    )


def test_3d_first_frame_uses_first_scan(tmp_path, env_factory):
    scene = _write(tmp_path, "scene.yaml", SCENE.replace("theme: ocean", ""))
    env = env_factory(scene, projection="3d")
    for refresh in (None, env.reload):
        if refresh:
            refresh()
        frame, _ = env.robot.ax.figure.axes
        beams = np.asarray(frame.collections[0].get_segments())
        lengths = np.linalg.norm(beams[:, 1] - beams[:, 0], axis=1)
        assert lengths.min() == pytest.approx(2)
        np.testing.assert_allclose(lengths, env.robot.lidar.range_data)


def test_3d_legacy_frame_on_reload(tmp_path, env_factory):
    text = SCENE.replace(
        "width: 10",
        "width: 14, offset: [1, 2], obstacle_map: {name: perlin, resolution: 0.2, seed: 7}",
    )
    legacy = text.replace("theme: ocean", "no_axis: true")
    scene = _write(tmp_path, "scene.yaml", legacy)
    env = env_factory(scene, projection="3d")
    ax = env.robot.ax
    fig = ax.figure
    frame, view = fig.axes
    assert view is ax
    assert frame.get_xlim() == ax.get_xlim() == (0, 14)
    assert frame.get_ylim() == ax.get_ylim() == (0, 10)
    assert frame.get_aspect() == 1
    assert len(frame.images) == 1
    env.reset()
    assert fig.axes == [frame, ax]
    assert len(frame.images) == 1

    _write(tmp_path, "scene.yaml", text)
    env.reload()
    assert fig.axes == [ax]
    assert frame not in env._env_plot._no_axis
    assert ax.get_xlim() == (1, 15)
    assert not ax.images  # an image would flatten and cover the 3D view

    _write(tmp_path, "scene.yaml", text.replace("ocean", "default"))
    env.reload()
    assert len(fig.axes) == 2
    assert fig.gca() is env.robot.ax is ax
    assert ax.get_facecolor() == to_rgba(plt.rcParams["axes.facecolor"])
    assert ax.get_xlim() == (0, 14)
    assert not ax.images
    assert sum(len(axis.images) for axis in fig.axes) == 1


def test_3d_reload_updates_the_same_axes(scene, env_factory, tmp_path):
    env = env_factory(scene, projection="3d")
    ax = env.robot.ax
    with open(scene, "w") as stream:
        stream.write(
            SCENE.replace(
                "plot: {theme: ocean}",
                "depth: 5, offset: [1, 2, 3], plot: {theme: modern}",
            )
        )
    env.reload()
    env.step()
    env.render()
    assert env.robot.ax is ax
    assert ax.figure.axes == [ax]
    assert ax.name == "3d"
    assert ax.get_xlim() == (1, 11)
    assert ax.get_zlim() == (3, 8)
    assert ax.get_facecolor() == to_rgba(theme.get_theme("modern").background)
    lidar = env.robot.lidar
    assert lidar._hits is None
    assert lidar.laser_LineCollection.axes is ax
    env.path_param.fig_path = os.fspath(tmp_path)
    env.save_figure("reload.png", bbox_inches=None)
    assert find_file(env.path_param.fig_path, "reload.png") is not None


def test_lidar_and_trajectory(scene, env_factory):
    env = env_factory(scene, seed=42)
    lidar = env.robot.lidar
    lidar.noise = True
    lidar.angle_std = 0.05
    hits = lidar._hits
    ax = env.robot.ax
    for _ in range(3):
        env.step(np.array([[0.2], [0.1]]))
        env.render()
        assert lidar._geometry_cache is None
        assert lidar._hits is hits
        rays = lidar.laser_LineCollection
        assert hits.get_transform() == rays.get_transform()
        assert 0 < lidar.valid.sum() < lidar.number
        np.testing.assert_allclose(
            hits.get_xydata(), np.asarray(rays.get_segments())[lidar.valid, 1]
        )
        ends = lidar._scan_origin + lidar.range_data[:, None] * lidar._scan_directions
        np.testing.assert_allclose(
            hits.get_transform().transform(hits.get_xydata()),
            ax.transData.transform(ends[lidar.valid]),
        )
        line = env.robot.trajectory_line[0]
        expected = env.robot.width * ax.bbox.height / np.diff(ax.get_ylim()).item()
        assert line.get_linewidth() * ax.figure.dpi / 72 == pytest.approx(expected)
        assert line.get_alpha() == 0.5


@pytest.mark.parametrize("projection", ["2d", "3d"])
def test_ink_outlines_without_trajectories(tmp_path, env_factory, projection):
    text = SCENE.replace("show_trajectory: true", "show_trajectory: false")
    scene = _write(tmp_path, "outline.yaml", text)
    env = env_factory(scene, theme="inkwash", projection=projection)
    robot = env.robot
    assert robot.object_patch.get_path_effects()
    assert robot.goal_patch.get_path_effects()
    assert env.obstacle_list[0].object_patch.get_path_effects()
    env.render(outline_style="classic")
    assert not robot.object_patch.get_path_effects()
    assert not robot.goal_patch.get_path_effects()


@pytest.mark.parametrize("projection", ["2d", "3d"])
def test_ink_trajectory(scene, env_factory, projection, tmp_path):
    env = env_factory(scene, theme="inkwash", projection=projection)
    env.path_param.fig_path = os.fspath(tmp_path)
    for _ in range(20):
        env.step([0.5, 0.2])
    for kwargs, length in [({}, 15), ({"keep_traj_length": 3}, 3)]:
        env.render(**kwargs)
        line = env.robot.trajectory_line[0]
        assert line.get_path_effects()
        points = line.get_data_3d() if projection == "3d" else line.get_data()
        assert len(points[0]) == length
    env.save_figure("inkwash.png", bbox_inches=None)
    env.render(traj_style="--", traj_alpha=0.3)
    line = env.robot.trajectory_line[0]
    assert not line.get_path_effects()
    assert line.get_linestyle() == "--"
    assert line.get_alpha() == 0.3


def test_ink_trajectory_overrides(tmp_path, env_factory):
    text = SCENE.replace("show_goal: true", "keep_traj_length: 0")
    scene = _write(tmp_path, "full.yaml", text)
    env = env_factory(scene, theme="inkwash")
    robot = env.robot
    for _ in range(20):
        env.step([0.5, 0.2])
    env.render()
    assert len(robot.trajectory_line[0].get_xdata()) == len(robot.trajectory) > 15
    del robot.plot_kwargs["keep_traj_length"]
    robot.plot_trajectory(robot.ax)
    assert len(robot.trajectory_line[0].get_xdata()) == 15
    robot.plot_trajectory(robot.ax, keep_traj_length=0)
    assert len(robot.trajectory_line[0].get_xdata()) == len(robot.trajectory)


def test_ink_fades_to_a_fine_line(tmp_path):
    path = _write(
        tmp_path,
        "full.yaml",
        "name: full\nstyles: {traj_style: ink, traj_alpha: 0.95, keep_traj_length: 0}",
    )
    output = irsim.preview_theme(
        irsim.theme_load(path), os.path.join(tmp_path, "inkwash.png")
    )
    pixels = image.imread(output)
    # The first scene has a dark centerline and a wash that deepens near the robot.
    assert pixels[315:319, 80, 0].min() < 0.3
    paper = pixels[0, 0, 0]
    assert pixels[307, 80, 0] == paper
    assert pixels[255, 220, 0] < pixels[290, 160, 0] < paper


def test_lidar_plot_uses_latest_scan(scene, env_factory):
    env = env_factory(scene, headless=True)
    lidar = env.robot.lidar
    _, ax = plt.subplots()
    lidar._init_plot(ax)
    env.step([0.5, 0.0])
    lidar.plot_clear()
    lidar.plot(ax)
    beams = np.asarray(lidar.laser_LineCollection.get_segments())
    np.testing.assert_allclose(beams[0, 0], env.robot.position.ravel())
    np.testing.assert_allclose(lidar._hits.get_xydata(), beams[lidar.valid, 1])


def test_preview_shows_once(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    shown = []

    def show():
        assert len(plt.get_fignums()) == 1
        shown.append(plt.gca().images[0].get_array().shape)

    monkeypatch.setattr(plt, "show", show)
    assert irsim.preview_theme("modern") is None
    assert shown == [(800, 1000, 4)]
    assert not os.listdir(tmp_path)


def test_preview_to_file(tmp_path, monkeypatch):
    monkeypatch.setattr(plt, "show", lambda: pytest.fail("Unexpected preview window"))
    monkeypatch.setattr("matplotlib.pyplot.pause", lambda _: pytest.fail("GUI wait"))
    backend = plt.get_backend()
    try:
        plt.switch_backend("svg")
        output = irsim.preview_theme("ocean", os.path.join(tmp_path, "preview.png"))
        assert plt.get_backend().lower() == "svg"
    finally:
        plt.switch_backend(backend)
    assert isinstance(output, str)
    pixels = image.imread(output)
    assert pixels.shape == (800, 1000, 4)
    p = theme.get_theme("ocean")
    # The margins around the scene should be free of titles and axes.
    assert np.allclose(pixels[:18, :500], to_rgba(p.background), atol=0.01)
    assert np.allclose(pixels[:400, :20], to_rgba(p.background), atol=0.01)
    # Sample the robot body beside its inset arrow.
    assert np.allclose(pixels[240, 267], to_rgba(p.robot), atol=0.01)
    assert pixels[82, 424, 0] > 0.4  # coral goal
    assert pixels[320, 80, 2] > 0.4  # trajectory
    assert pixels[150:200, 665:675, 1].max() > 0.8  # LiDAR returns
    assert pixels[590:610, 120:150, 0].mean() > 0.4  # group trajectory
    # Sample the border and each interior wall of the occupancy grid.
    for row, col in [(420, 750), (590, 610), (495, 700), (700, 850)]:
        assert np.allclose(pixels[row, col], to_rgba(p.obstacle_edge), atol=0.01)


def _contrast(first, second):
    """WCAG contrast ratio of two opaque colors."""

    def luminance(color):
        rgb = np.array(to_rgba(color)[:3])
        rgb = np.where(rgb <= 0.03928, rgb / 12.92, ((rgb + 0.055) / 1.055) ** 2.4)
        return rgb @ [0.2126, 0.7152, 0.0722]

    low, high = sorted((luminance(first), luminance(second)))
    return (high + 0.05) / (low + 0.05)


@pytest.mark.parametrize("name", ["inkwash", "modern", "ocean"])
def test_obstacles_stand_out(name):
    """The outline color draws lines and map cells, and arrows on the fill."""
    p = theme.get_theme(name)
    assert _contrast(p.obstacle_edge, p.background) >= 3
    assert _contrast(p.obstacle_edge, p.obstacle) >= 3


def test_direction_arrows_follow_theme(scene, env_factory):
    env = env_factory(scene)
    ax = env.robot.ax
    known = set(ax.collections)
    path = [np.array([[x], [1.0], [0.0]]) for x in (1.0, 2.0)]
    env.draw_trajectory(path, show_direction=True)
    (arrows,) = set(ax.collections) - known
    assert np.allclose(
        arrows.get_facecolor()[0], to_rgba(env.env_config.palette.quiver)
    )


def test_fog_follows_theme(tmp_path, env_factory):
    text = SCENE.replace("plot: {theme: ocean}", "fog_map: true, plot: {theme: ocean}")
    env = env_factory(_write(tmp_path, "scene.yaml", text))
    p = env.env_config.palette
    shade = 0.78 * np.array(to_rgba(p.background)) + 0.22 * np.array(
        to_rgba(p.foreground)
    )
    assert np.allclose(env._world.fog_map.to_rgba()[0, 0, :3], shade[:3])
    env.reset()
    assert np.allclose(env._world.fog_map.to_rgba()[0, 0, :3], shade[:3])

    legacy = env_factory(_write(tmp_path, "scene.yaml", text), theme="default")
    assert np.allclose(legacy._world.fog_map.to_rgba()[0, 0, :3], (0.78, 0.78, 0.80))


def test_default_theme_is_the_live_palette(tmp_path, monkeypatch):
    path = _write(
        tmp_path,
        "accent.yaml",
        "name: accent\ncolors: {arrow: w}\nstyles: {goal_alpha: 0.8}",
    )
    name = irsim.theme_load(path)
    monkeypatch.setattr(palette_param[0], "robot", "navy")
    monkeypatch.setattr(
        palette_param[0], "styles", {"goal_alpha": 0.1, "traj_alpha": 0.2}
    )
    assert theme.get_theme("default").robot == "navy"
    custom = theme.get_theme(name)
    assert (custom.robot, custom.arrow) == ("navy", "w")
    assert custom.styles == {"goal_alpha": 0.8, "traj_alpha": 0.2}
    assert palette_param.styles["goal_alpha"] == 0.1
    path = irsim.export_theme("default", os.path.join(tmp_path, "mine.yaml"))
    with open(path, encoding="utf-8") as stream:
        assert yaml.safe_load(stream)["colors"]["robot"] == "navy"


def test_3d_theme_keeps_layout_after_drawing(scene, env_factory):
    env = env_factory(scene, projection="3d")
    figure = env.robot.ax.figure
    before = env.robot.ax.get_position().bounds
    figure.canvas.draw()
    env.reset()
    assert env.robot.ax.get_position().bounds == pytest.approx(before)


def test_outline_color_draws_lines_arrows_and_goals(tmp_path, env_factory):
    text = """
world: {width: 10, height: 10, plot: {theme: ocean}}
robot:
  kinematics: {name: diff}
  plot: {show_arrow: true}
obstacle:
  - {shape: {name: circle, radius: 1.0}, state: [5, 4, 0]}
  - {shape: {name: linestring, vertices: [[1, 8], [4, 9]]}}
  - {shape: {name: linestring, vertices: [[5, 8], [6, 9]]}, color: red}
  - kinematics: {name: omni}
    state: [8, 8, 0]
    goal: [2, 8, 0]
    plot: {show_goal: true, show_arrow: true}
"""
    env = env_factory(_write(tmp_path, "scene.yaml", text))
    p = env.env_config.palette
    disk, line, red, mover = env.obstacle_list
    assert disk.object_patch.get_facecolor() == to_rgba(p.obstacle)
    assert to_rgba(line.object_patch.get_color()) == to_rgba(p.obstacle_edge)
    assert to_rgba(red.object_patch.get_color()) == to_rgba("red")
    assert mover._object_plot.options.arrow.color == p.obstacle_edge
    assert mover._object_plot.options.goal.color == p.obstacle_edge
    assert env.robot._object_plot.options.arrow.color == p.arrow


def test_style_choices_name_the_supported_values(tmp_path):
    path = _write(tmp_path, "loud.yaml", "name: loud\nstyles: {arrow_style: Modern}")
    assert theme.read_theme(path)["styles"] == {"arrow_style": "modern"}
    path = _write(tmp_path, "bad.yaml", "name: bad\nstyles: {arrow_style: bold}")
    with pytest.raises(ValueError, match=r"bad\.yaml.*'classic' and 'modern'"):
        theme.read_theme(path)


@pytest.mark.parametrize("selection", ["theme: ocean", "theme: default"])
def test_3d_bodies_follow_their_pose(tmp_path, env_factory, selection):
    text = SCENE.replace("theme: ocean", selection).replace(
        "show_goal: true", "show_goal: true, show_fov: true"
    )
    text = text.replace(
        "state: [2, 4, 0]", "state: [2, 4, 0]\n  fov: 1.5\n  fov_radius: 3"
    )
    env = env_factory(_write(tmp_path, "scene.yaml", text), projection="3d")
    ax = env.robot.ax
    assert not ax.computed_zorder  # the arrow stays above its body

    def center(patch):
        outline = np.array(patch._segment3d)[:, :2]
        return (outline.min(axis=0) + outline.max(axis=0)) / 2

    for _ in range(2):
        for body in (env.robot, env.obstacle_list[0]):
            assert center(body.object_patch) == pytest.approx(
                body.state[:2, 0], abs=1e-6
            )
        sector = np.array(env.robot.fov_patch._segment3d)[:, :2]
        assert np.abs(sector - env.robot.state[:2, 0]).max() <= env.robot.fov_radius
        assert center(env.robot.goal_patch) == pytest.approx(env.robot.goal[:2, 0])
        env.step([0.5, 0.2])
        env.render()


@pytest.mark.parametrize("selection", ["theme: modern", "theme: default"])
def test_3d_lines_keep_their_style(tmp_path, env_factory, selection):
    text = f"""
world: {{plot: {{{selection}}}}}
obstacle:
  - shape: {{name: linestring, vertices: [[4, 0], [6, 7]]}}
    plot: {{obj_linestyle: "--"}}
  - shape: {{name: linestring, vertices: [[8, 0], [8, 7]]}}
    kinematics: {{name: diff}}
    plot: {{obj_linestyle: ":"}}
"""
    env = env_factory(_write(tmp_path, "scene.yaml", text), projection="3d")
    for _ in range(2):
        styles = [line.object_patch.get_linestyle() for line in env.obstacle_list]
        assert styles == ["--", ":"]
        env.step()
        env.render()


def test_ink_centerline_stays_visible(tmp_path, env_factory):
    text = """
world: {width: 200, height: 200, plot: {theme: inkwash}}
robot:
  kinematics: {name: diff}
  state: [50, 100, 0]
  plot: {show_trajectory: true, keep_traj_length: 0}
"""
    env = env_factory(_write(tmp_path, "scene.yaml", text))
    for _ in range(150):  # leave the start far behind the body and the wash
        env.step([1.0, 0.0])
    env.render()
    figure = env.robot.ax.figure
    figure.canvas.draw()
    line = env.robot.trajectory_line[0]
    assert line.get_linewidth() * 0.05 < 0.6
    pixels = np.asarray(figure.canvas.buffer_rgba())[..., :3].min(axis=2)
    x, y = env.robot.ax.transData.transform(np.column_stack(line.get_data())[0])
    row, column = int(pixels.shape[0] - y), int(x)
    assert pixels[row - 2 : row + 3, column - 2 : column + 3].min() < 95
