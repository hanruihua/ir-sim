from typing import Any

from irsim.lib import GeometryFactory
from irsim.util.util import convert_list_length, random_point_range
from irsim.world.object_factory import ObjectFactory
from irsim.world.world3d import World3D

from .env_base import EnvBase
from .env_config import EnvConfig
from .env_plot3d import EnvPlot3D


class _EnvConfig3D(EnvConfig):
    world_type = World3D
    plot_type = EnvPlot3D
    plot_after_scan = True


class EnvBase3D(EnvBase):
    """Use a 3D world and renderer throughout the environment lifecycle."""

    _config_type = _EnvConfig3D

    def __init__(self, world_name: str | None = None, **kwargs: Any) -> None:
        super().__init__(world_name, **kwargs)
        self._advance_initial_rng()

    def _advance_initial_rng(self) -> None:
        """Preserve the 2.12.1 random stream after the first sensor scan.

        The original constructor sampled a second scene using the factory's
        default bounds. Repeat only the draws for poses, shapes and wander goals.
        """
        factory = ObjectFactory()
        objects = iter(self.objects)
        for role in ("robot", "obstacle"):
            groups = self.env_config.parse[role]
            if isinstance(groups, dict):
                groups = [groups]
            for group in groups or []:
                number = group.get("number", 1)
                distribution = group.get("distribution") or {}
                if distribution.get("name") == "random":
                    factory.generate_state_list(number, distribution)
                for shape in convert_list_length(group.get("shape"), number):
                    obj = next(objects)
                    if shape and (
                        shape.get("random_shape")
                        or any(
                            part.get("random_shape") for part in shape.get("parts", [])
                        )
                    ):
                        GeometryFactory.create_geometry(**shape)
                    if obj.wander:
                        random_point_range(obj.rl, obj.rh)
