from typing import Any

import numpy as np

from irsim.util.util import points_to_xy_list, traj_to_xy_list

from .env_plot import EnvPlot


class EnvPlot3D(EnvPlot):
    """Matplotlib 3D renderer for IR-SIM worlds and objects."""

    def _init_plot(self, world: Any, objects: list[Any], **kwargs: Any) -> None:
        """Keep the original XY frame for scenes without a theme."""
        ax3d = self.ax if self.world is not None else None
        if ax3d is None:
            self._frame = self.ax
        # A themed view that is drawn again keeps its layout: tight_layout
        # places 3D axes differently once they have been rendered.
        themed = getattr(world, "palette", None) is not None
        pars = self.fig.subplotpars
        layout = (
            {k: getattr(pars, k) for k in ("left", "bottom", "right", "top")}
            if themed and ax3d is not None and self._frame is None
            else None
        )

        if not themed:
            if self._frame is None:
                # Restore the 3D colors and move the map back to the XY frame.
                self._apply_palette(world)
                self.draw_grid_map(None)
                self._frame = self.fig.add_subplot(zorder=-1)
            self.ax = self._frame
            super()._init_plot(world, objects, **kwargs)
        elif self._frame is not None:
            self.draw_grid_map(None)
            self._no_axis.discard(self._frame)
            self._frame.remove()
            self._frame = None

        self.ax = ax3d if ax3d is not None else self.fig.add_subplot(projection="3d")
        self.fig.sca(self.ax)
        super()._init_plot(world, objects, **kwargs)
        if layout is not None:
            self.fig.subplots_adjust(**layout)

    @property
    def x_range(self):
        """The original 3D view starts at zero even for an offset world."""
        if self._frame is not None and hasattr(self.world, "width"):
            return [0, self.world.width]
        return super().x_range

    @property
    def y_range(self):
        if self._frame is not None and hasattr(self.world, "height"):
            return [0, self.world.height]
        return super().y_range

    def draw_points(
        self,
        points: list | np.ndarray | None,
        s: int = 10,
        c: str | None = None,
        refresh: bool = True,
        **kwargs: Any,
    ) -> None:
        """
        Draw points on the plot.

        Args:
            points (list): List of points, each point as [x, y, z].
            s (int): Size of the points.
            c (str): Color of the points.
            refresh (bool): Whether to refresh the plot.
            kwargs: Additional plotting options.
        """

        if points is None:
            return

        x_coordinates, y_coordinates, z_coordinates = points_to_xy_list(
            points, three_d=True
        )

        if c is None:
            c = self.palette.marker

        points = self.ax.scatter(
            x_coordinates, y_coordinates, z_coordinates, "z", s, c, **kwargs
        )

        if refresh:
            self.dyna_point_list.append(points)

    def draw_quiver(
        self, point: np.ndarray | None, refresh: bool = False, **kwargs: Any
    ) -> None:
        """
        Draw a quiver plot on the plot.

        Args:
            points (6*1 np.ndarray): List of points, each point as [x, y, z, u, v, w]. u, v, w are the components of the vector.
            kwargs: Additional plotting options.
        """

        if point is None:
            return

        ax_point = self.ax.scatter(
            point[0],
            point[1],
            point[2],
            color=kwargs.get("point_color", self.palette.marker),
            label="Points",
        )

        ax_quiver = self.ax.quiver(
            point[0],
            point[1],
            point[2],  # starting positions
            point[3],
            point[4],
            point[5],  # vector components (direction)
            length=0.2,
            normalize=True,
            color=kwargs.get("quiver_color", self.palette.quiver),
            label="Direction",
        )

        if refresh:
            self.dyna_quiver_list.append(ax_quiver)
            self.dyna_point_list.append(ax_point)

    def draw_quivers(
        self, points: list | np.ndarray, refresh: bool = False, **kwargs: Any
    ) -> None:
        """
        Draw a series of quiver plot on the plot.

        Args:
            points (list or np.ndarray): List of points, each point as [x, y, z, u, v, w]. u, v, w are the components of the vector.

        """

        for point in points.T if isinstance(points, np.ndarray) else points:
            self.draw_quiver(point, refresh, **kwargs)

    def draw_trajectory(
        self,
        traj: list | np.ndarray,
        traj_type: str = "g-",
        label: str = "trajectory",
        show_direction: bool = False,
        refresh: bool = False,
        **kwargs: Any,
    ) -> None:
        """
        Draw a trajectory on the plot.

        Args:
            traj (list or np.ndarray): List of points or array of points [x, y, z].
            traj_type (str): Type of trajectory line (e.g., 'g-').
                See https://matplotlib.org/3.1.1/api/_as_gen/matplotlib.pyplot.plot.html for details.
            label (str): Label for the trajectory.
            show_direction (bool): Whether to show the direction of the trajectory.
            refresh (bool): Whether to refresh the plot.
            kwargs: Additional plotting options for ax.plot()
        """

        path_x_list, path_y_list, path_z_list = traj_to_xy_list(traj, three_d=True)

        line = self.ax.plot(
            path_x_list, path_y_list, path_z_list, traj_type, label=label, **kwargs
        )

        if show_direction and self.logger is not None:
            self.logger.warning("show_direction is not supported in 3D plot")

        if refresh:
            self.dyna_line_list.append(line)

    def update_title(self) -> None:
        """
        Override the parent's update_title method to handle 3D plots properly.
        """
        if not self.show_title:
            return

        # The figure title follows the theme's foreground like the 2D title.
        color = self.ax.title.get_color()
        if self.title is not None:
            self.fig.suptitle(self.title, fontsize=12, color=color)
        else:
            self.fig.suptitle(
                f"Simulation Time: {self.world.time:.2f}s, Status: {self.world.status}",
                fontsize=12,
                color=color,
            )
