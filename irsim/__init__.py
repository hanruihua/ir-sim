import os
import sys
from collections.abc import Callable
from typing import Any, Literal, Optional

from irsim.env import EnvBase, EnvBase3D

from . import msg
from .config.theme import export_theme, list_themes, preview_theme, theme_load
from .version import __version__


class _EnvFactory:
    """
    Internal object-oriented factory that creates IR-SIM environments.

    Create an environment by the given world file and projection.

    Env candidates:
        - EnvBase (2D default)
        - EnvBase3D (3D)
    """

    def __init__(
        self, default_projection: str | None = None, **default_kwargs: Any
    ) -> None:
        self.default_projection = default_projection
        self.default_kwargs = default_kwargs

        self._registry: dict[str, Callable[..., EnvBase]] = {
            "2d": EnvBase,
            "3d": EnvBase3D,
        }

    def _resolve_world_name(self, world_name: str | None) -> str:
        return world_name or os.path.basename(sys.argv[0]).split(".")[0] + ".yaml"

    def register(self, key: str, ctor: Callable[..., EnvBase]) -> None:
        self._registry[key.strip().lower()] = ctor

    def create(
        self,
        world_name: str | None = None,
        projection: str | None = None,
        **kwargs: Any,
    ) -> EnvBase:
        resolved_world = self._resolve_world_name(world_name)
        options: dict[str, Any] = {**self.default_kwargs, **kwargs}
        key = (projection or self.default_projection or "2d").strip().lower()
        try:
            ctor = self._registry[key]
        except KeyError as e:
            raise ValueError(
                f"Unknown projection {projection!r}. Allowed: {', '.join(self._registry)}"
            ) from e
        theme_file = options.pop("theme_load", None)
        if theme_file is not None:
            theme_load(theme_file)
        return ctor(resolved_world, **options)


_env_factory = _EnvFactory()


def make(
    world_name: str | None = None,
    projection: str | None = None,
    step_mode: Literal["internal", "external"] | None = None,
    theme: str | None = None,
    theme_load: str | os.PathLike[str] | None = None,
    **kwargs: Any,
) -> EnvBase:
    """
    Create an environment by the given world file and projection.

    This function serves as the main entry point for creating simulation environments.
    It automatically selects between 2D and 3D environments based on the projection parameter.

    Args:
        world_name (str, optional): The name of the world YAML configuration file.
            If not specified, the default name of the current Python script with
            '.yaml' extension will be used.
        projection (str, optional): The projection type of the environment.
            Default is None for 2D environment. If set to "3d", creates a 3D
            plot environment.
        step_mode ({"internal", "external"}, optional): Override the
            ``world.step_mode`` value from YAML. ``internal`` lets IR-SIM
            integrate object states. ``external`` expects callers to update
            object states before each :py:meth:`.EnvBase.step` call. If None,
            the YAML value is used (defaulting to ``internal``).
        theme (str, optional): Override ``world.plot.theme`` with a theme name.
        theme_load (str or os.PathLike, optional): Load a theme YAML file
            before resolving the theme name.
        **kwargs: Additional keyword arguments passed to :py:class:`.EnvBase`
            or :py:class:`.EnvBase3D`. Common options include:

            - display (bool): Whether to display the environment visualization
            - save_ani (bool): Whether to save animation
            - log_level (str): Logging level for the environment
            - seed (int, optional): Seed for IR-SIM's random number generator
              to make runs reproducible when using IR-SIM randomness.

    Returns:
        EnvBase: The created environment object. Returns :py:class:`.EnvBase3D`
        if projection is "3d", otherwise returns :py:class:`.EnvBase`.

    Example:
        >>> # Create a 2D environment with default world file
        >>> env = make()
        >>>
        >>> # Create a 3D environment with custom world file
        >>> env = make("my_world.yaml", projection="3d")
        >>>
        >>> # Create environment with additional options
        >>> env = make("world.yaml", display=True, save_ani=False)
        >>> # Override the YAML state-advancement mode
        >>> env = make("world.yaml", step_mode="external")
    """
    if step_mode is not None:
        kwargs["step_mode"] = step_mode
    if theme is not None:
        kwargs["theme"] = theme
    if theme_load is not None:
        kwargs["theme_load"] = theme_load
    return _env_factory.create(world_name=world_name, projection=projection, **kwargs)
