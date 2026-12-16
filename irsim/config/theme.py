"""Packaged and user-provided themes for IR-SIM."""

from __future__ import annotations

import os
import re
from collections.abc import Iterator
from copy import deepcopy
from functools import cache
from tempfile import TemporaryDirectory
from typing import Any

import matplotlib.pyplot as plt
import numpy as np
import yaml
from imageio.v3 import imread
from matplotlib.colors import is_color_like

import irsim
from irsim.config.palette_param import PALETTE_FIELDS, PaletteParam
from irsim.config.path_param import path_manager
from irsim.util.util import check_number, file_check, find_duplicates, find_file

_ROOT = path_manager.root_path + "/config/themes"
_METADATA = {"name", "author", "description", "base", "source"}
_COLOR_FIELDS = PALETTE_FIELDS - {"styles"}
_STYLE_CHOICES = {
    "arrow_style": ("classic", "modern"),
    "traj_style": ("-", "--", "-.", ":", "solid", "dashed", "dashdot", "dotted"),
}
_ALPHA_FIELDS = {"goal_alpha", "traj_alpha", "lidar_alpha", "fov_alpha"}
_loaded: dict[str, PaletteParam] = {}


@cache
def _packaged_name(path: str) -> str:
    return read_theme(path)["name"]


def theme_files() -> dict[str, str]:
    """Return the paths of built-in and community themes keyed by YAML name."""
    paths = []
    for group in ("built-in", "community"):
        folder = f"{_ROOT}/{group}"
        if not os.path.isdir(folder):
            continue
        for entry in sorted(os.scandir(folder), key=lambda item: item.name):
            filename = entry.name
            if not filename.endswith(".yaml"):
                continue
            if entry.is_symlink() or not re.fullmatch(
                r"[a-z0-9]+(?:-[a-z0-9]+)*\.yaml", filename
            ):
                raise ValueError(f"Invalid theme filename: {filename}")
            paths.append(entry.path)

    duplicates = find_duplicates(os.path.basename(path) for path in paths)
    if duplicates:
        raise ValueError(f"Duplicate theme filename: {duplicates[0]}")
    names = [_packaged_name(path) for path in paths]
    duplicates = find_duplicates(name.casefold() for name in names)
    if duplicates:
        raise ValueError(f"Duplicate theme: {duplicates[0]}")
    return dict(zip(names, paths, strict=True))


def list_themes() -> list[str]:
    """List packaged themes and themes loaded in this Python process."""
    return sorted([*theme_files(), *_loaded])


def _casefolded_paths() -> dict[str, str]:
    return {name.casefold(): path for name, path in theme_files().items()}


def _valid_color(key: str, value: Any) -> bool:
    colors = value if key == "cycle" else [value]
    return (
        key in _COLOR_FIELDS
        and isinstance(colors, list)
        and bool(colors)
        and all(isinstance(c, str) and is_color_like(c) for c in colors)
    )


def _check_style(key: str, value: Any, path: str) -> None:
    if type(value) in (int, float) and (key in _ALPHA_FIELDS or key == "obj_linewidth"):
        high = 1 if key in _ALPHA_FIELDS else None
        check_number(value, f"styles.{key}", low=0, high=high, context=path)
    elif value not in _STYLE_CHOICES.get(key, ()):
        raise ValueError(f"{path}: invalid styles.{key}: {value!r}")


def read_theme(path: str) -> dict[str, Any]:
    """Read and validate a theme YAML file.

    Args:
        path (str): Theme YAML file, resolved like a world file.

    Returns:
        dict: Theme metadata and the ``colors`` and ``styles`` mappings.
    """
    file_path = file_check(os.path.expanduser(path))
    if file_path is None:
        raise FileNotFoundError(path)
    with open(file_path, encoding="utf-8") as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict) or not data.keys() & {"colors", "styles", "base"}:
        raise ValueError(f"{path}: expected colors, styles or a base theme")
    for key in data.keys() - {"colors", "styles"}:
        if key not in _METADATA or not isinstance(data[key], str):
            raise ValueError(f"{path}: invalid theme field {key!r}")
    if not data.get("name", "").strip():
        raise ValueError(f"{path}: expected a non-empty theme name")
    data["name"] = data["name"].strip()
    for section in ("colors", "styles"):
        if not isinstance(data.setdefault(section, {}), dict):
            raise ValueError(f"{path}: expected a '{section}' mapping")
    for key, value in data["colors"].items():
        if not _valid_color(key, value):
            raise ValueError(f"{path}: invalid colors.{key}: {value!r}")
    for key, value in data["styles"].items():
        _check_style(key, value, path)
    return data


def _palette(data: dict[str, Any], path: str, files: dict[str, str]) -> PaletteParam:
    colors, styles = data["colors"], data["styles"]
    seen = {path}
    while "base" in data:
        base = data["base"]
        parent = files.get(base.casefold())
        if not parent or os.path.basename(os.path.dirname(parent)) != "built-in":
            raise ValueError(f"{path}: base must be a built-in theme, got {base!r}")
        if parent in seen:
            raise ValueError(f"Circular theme inheritance: {parent}")
        seen.add(parent)
        data = read_theme(parent)
        colors = data["colors"] | colors
        styles = data["styles"] | styles
    return PaletteParam(**colors, styles=styles)


def theme_load(filename: str | os.PathLike[str]) -> str:
    """Register a local theme for use with ``irsim.make()``.

    Args:
        filename (str or os.PathLike): Theme YAML file. Relative paths are
            resolved the same way as world files.

    Returns:
        str: The ``name`` declared in the YAML file.
    """
    path = os.fspath(filename)
    data = read_theme(path)
    name = data["name"]
    files = _casefolded_paths()
    key = name.casefold()
    if key in files or any(
        registered != name and registered.casefold() == key for registered in _loaded
    ):
        raise ValueError(f"Duplicate theme: {name}")
    _loaded[name] = _palette(data, path, files)
    return name


def get_theme(name: str) -> PaletteParam:
    """Get a separate palette for each environment.

    Args:
        name (str): Case-insensitive theme name.

    Returns:
        PaletteParam: Drawing defaults for the requested theme.
    """
    key = name.casefold() if isinstance(name, str) else ""
    for registered, palette in _loaded.items():
        if registered.casefold() == key:
            return deepcopy(palette)
    files = _casefolded_paths()
    if key not in files:
        raise ValueError(
            f"Unknown theme {name!r}. Available: {', '.join(list_themes())}"
        )
    path = files[key]
    return _palette(read_theme(path), path, files)


def export_theme(theme: str, destination: str | os.PathLike[str]) -> str:
    """Export a theme to a new YAML file.

    Args:
        theme (str): Name of a packaged or loaded theme.
        destination (str or os.PathLike): Output file. Its stem becomes the
            new theme name.

    Returns:
        str: Path to the exported file.

    Raises:
        FileExistsError: If the destination already exists.
    """
    path = os.fspath(destination)
    name = os.path.splitext(os.path.basename(path))[0]
    palette = get_theme(theme)
    colors = {
        key: value
        for key, value in vars(palette).items()
        if key in _COLOR_FIELDS and value is not None
    }
    data = {"name": name, "colors": colors, "styles": palette.styles}
    with open(path, "x", encoding="utf-8") as stream:
        yaml.safe_dump(data, stream, sort_keys=False, allow_unicode=True)
    return path


def _preview_scenes(folder: str) -> Iterator[dict[str, Any]]:
    """Yield world configurations in the same order as the theme gallery."""
    world = {
        "width": 10,
        "height": 8,
        "plot": {"show_title": False, "no_axis": True, "figure_pixels": [500, 400]},
    }
    robot = {
        "kinematics": {"name": "diff"},
        "shape": {"name": "circle", "radius": 0.42},
        "state": [1.1, 1.5, 0],
        "goal": [8.7, 6.5],
        "plot": {"show_goal": True, "show_trajectory": True},
    }
    obstacles = [
        {
            "shape": {"name": "rectangle", "length": 2.5, "width": 1.3},
            "state": [2, 4],
        },
        {"shape": {"name": "circle", "radius": 0.92}, "state": [7.6, 2.1]},
        {
            "shape": {"name": "rectangle", "length": 1.7, "width": 1.4},
            "state": [5.4, 6.35],
        },
    ]
    yield {"world": world, "robot": robot, "obstacle": obstacles}

    lidar = {"name": "lidar2d", "range_max": 4.2, "number": 72, "angle_range": 6.283}
    robot_with_lidar = {**robot, "sensors": [lidar]}
    yield {"world": world, "robot": robot_with_lidar, "obstacle": obstacles}

    group = {
        **robot,
        "number": 6,
        "color": "cycle",
        "distribution": {"name": "circle", "radius": 3.25, "center": [5, 4]},
        "plot": {"show_trajectory": True},
    }
    yield {"world": world, "robot": group}

    grid = np.zeros((80, 100))
    grid[3:-3, 3:-3] = 1
    grid[36:41, :30] = 0
    grid[16:20, 26:64] = grid[20:32, 60:64] = 0
    grid[48:, 69:74] = grid[37:42, 84:] = 0
    map_file = f"{folder}/floor.png"
    plt.imsave(map_file, grid, cmap="gray")
    yield {"world": {**world, "obstacle_map": map_file}, "robot": robot_with_lidar}


def _preview_image(theme: str) -> np.ndarray:
    """Render the four scenes offscreen and combine their RGBA frames."""
    frames = []
    with plt.ioff(), TemporaryDirectory() as folder:
        world_file = f"{folder}/preview.yaml"
        env = None
        try:
            for scene in _preview_scenes(folder):
                with open(world_file, "w", encoding="utf-8") as stream:
                    yaml.safe_dump(scene, stream)
                if env is None:
                    env = irsim.make(
                        world_file, theme=theme, display=False, log_level="ERROR"
                    )
                    fig_path = env.path_param.fig_path
                    env.path_param.fig_path = folder
                else:
                    env.reload()

                actions = [[1.0, 0.19]] * env.robot_number
                steps = 19 if env.robot_number > 1 else 46
                for _ in range(steps):
                    env.step(actions)
                plt.subplots_adjust(left=0.03, right=0.97, top=0.97, bottom=0.03)
                env.render()
                env.save_figure("frame.png", bbox_inches=None)
                frames.append(imread(find_file(folder, "frame.png")))
        finally:
            if env is not None:
                env.path_param.fig_path = fig_path
                env.end()
    return np.vstack([np.hstack(frames[:2]), np.hstack(frames[2:])])


def preview_theme(
    theme: str, output: str | os.PathLike[str] | None = None
) -> str | None:
    """Preview a theme in four scenes in a single window.

    Args:
        theme (str): Name of a packaged or loaded theme.
        output (str or os.PathLike, optional): Save the preview to this PNG
            file without opening a window.

    Returns:
        str or None: The output path when saving, or ``None`` when displaying.
    """
    # Offscreen environments can switch Matplotlib to Agg.
    backend = plt.get_backend()
    try:
        pixels = _preview_image(theme)
    finally:
        if plt.get_backend() != backend:
            plt.switch_backend(backend)

    if output is not None:
        plt.imsave(output, pixels, format="png")
        return os.fspath(output)

    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_axes((0, 0, 1, 1))
    ax.imshow(pixels)
    ax.set_axis_off()
    plt.show()
    return None
