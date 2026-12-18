from typing import Any

from irsim.world.world import World


class World3D(World):
    """3D world wrapper that extends :class:`~irsim.world.world.World` with z range."""

    def __init__(
        self,
        name: str,
        depth: float = 10.0,
        offset: list[float] | None = None,
        **kwargs: Any,
    ) -> None:
        """Initialize a 3D world extending the 2D world with depth.

        Args:
            name (str): World name or YAML file path.
            depth (float): Z-depth of the world (range in z). Default 10.0.
            offset (list[float] | None): [x, y, z] world offset. If a 2D
                [x, y] is provided, z defaults to 0.
            **kwargs: Forwarded to the base ``World`` constructor.
        """
        super().__init__(
            name=name, offset=None if offset is None else offset[:2], **kwargs
        )
        self.depth = depth
        z = offset[2] if offset is not None and len(offset) == 3 else 0
        self.offset = [*self.offset, z]
        self.z_range = [z, z + depth]
