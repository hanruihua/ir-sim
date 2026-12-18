Themes
======

Choose ``modern`` for teal robots with white arrows on light gray, ``ocean`` for a dark background or ``inkwash`` for ink blue, muted teal and ochre on a warm paper background. Each environment loads its own theme when it starts or reloads. Set ``theme: default`` or omit ``theme`` to use the original IR-SIM defaults and any changes you make to ``palette_param``.

For a given scene, projection and ``seed``, changing the theme preserves the simulated motion and sensor readings. In 3D, ``env.reload()`` keeps the same figure and updates its colors and axis limits from the world file.

With the default settings, the 3D view keeps the original XY frame and starts both axes at zero by default. Other themes show only the 3D axes and apply the world's XY offset to the view. In both cases, the first frame shows the initial LiDAR scan.

.. code-block:: python

   import irsim

   print(irsim.list_themes())
   env = irsim.make("world.yaml", theme="modern")

.. code-block:: yaml

   world:
     plot:
       theme: modern

IR-SIM lists and exports theme names in lowercase. You can select a theme using any capitalization. The Python argument ``theme`` takes precedence over ``world.plot.theme``. Use ``irsim.make("world.yaml", theme="default")`` to ignore the theme selected in the world file. Explicit object, plot and sensor settings override the theme.

Use ``color: cycle`` to give each robot and its goal the same color. Set ``plot.goal_color`` to choose a separate goal color.

The ``modern`` arrow fits inside the robot. For polygons, it uses the centroid if it lies inside the body, or another interior point otherwise. Set ``robot.plot.arrow_style`` to ``classic`` or ``modern`` to change the shape independently of the theme.

Make a theme
------------

Save :download:`cobalt.yaml <../../usage/28theme_world/cobalt.yaml>` beside your Python script. Choose a unique ``name``, preferably one lowercase word. The ``author`` is optional for local use. You can specify ``colors``, ``styles`` or both. Quote hex colors.

.. literalinclude:: ../../usage/28theme_world/cobalt.yaml
   :language: yaml

Only specify the colors and styles you want to change. When an environment starts or reloads, any settings you omit use the ``default`` theme's current values from ``palette_param``.

``irsim.theme_load()`` resolves relative paths the same way as world files. It registers the theme in the current Python process and returns its YAML ``name`` in lowercase, here ``cobalt``. Use that name in Python or set ``theme: cobalt`` under ``world.plot``.

.. code-block:: python

   import irsim

   irsim.theme_load("cobalt.yaml")
   env = irsim.make("world.yaml", theme="cobalt")

You can also pass ``theme_load`` to ``irsim.make()`` to load the file before the scene selects its theme. Loading a file alone leaves the scene's theme choice unchanged.

.. code-block:: python

   env = irsim.make("world.yaml", theme_load="cobalt.yaml")

Use ``irsim.export_theme("modern", "starter.yaml")`` to save an editable copy of a built-in theme. It returns the path as a string and refuses to overwrite an existing file.

**Colors** use the names in :mod:`irsim.config.palette_param`. For objects with the default fill, ``robot_edge`` and ``obstacle_edge`` set outlines and ``trajectory`` sets the trajectory color. ``obstacle_edge`` also colors line obstacles, occupied map cells and the arrows and goals of moving obstacles with the default fill. An explicit object ``color``, including ``cycle``, also colors its goal and trajectory unless you set ``plot.goal_color`` or ``plot.traj_color``.

**Styles** control arrows, outlines, trajectories and opacity. Choose ``classic`` or ``modern`` for ``arrow_style``. Set ``outline_style`` to ``ink`` for a soft wash around robots, obstacles and goals, or ``classic`` for sharp edges. ``obj_linewidth`` sets the width of object outlines and line segments in points. Set ``goal_alpha``, ``traj_alpha``, ``lidar_alpha`` and ``fov_alpha`` between 0 (transparent) and 1 (opaque).

With ``show_trajectory: true``, the ``inkwash`` theme displays the last 15 points. Set ``keep_traj_length`` in the theme’s ``styles`` or override it in the object’s ``plot``. Use ``0`` for the full path. Choose a solid (``-``), dashed (``--``), dash-dot (``-.``) or dotted (``:``) line for ``traj_style``, or use ``ink`` for a fine line with a wash that tapers and fades over the most recent 30 steps or fewer.

Keep visibility and dimensions in the scene file. For example, ``traj_alpha`` affects only visible trajectories. A ``lidar2d`` sensor can override ``lidar_alpha`` with ``plot.alpha`` or hide return dots with ``plot.hit_color: null``.

Preview a theme
---------------

Save :download:`theme_preview.py <../../usage/28theme_world/theme_preview.py>` beside :download:`cobalt.yaml <../../usage/28theme_world/cobalt.yaml>` and run ``python theme_preview.py``. A single window shows cobalt in the four gallery scenes. The script leaves no files behind.

.. literalinclude:: ../../usage/28theme_world/theme_preview.py
   :language: python

To save a PNG without opening a window, pass an output path to ``irsim.preview_theme("cobalt", "cobalt.png")``.

.. image:: _static/themes/preview_cobalt.png
   :alt: Preview of cobalt showing navigation, LiDAR, a robot group and a grid map.
   :width: 720px

Share a theme
-------------

.. tip::

   Made a theme you like? `Share it on GitHub <https://github.com/hanruihua/ir-sim/issues/new?template=theme_submission.yml>`_ by pasting your YAML. A screenshot is optional. We credit you in the gallery if we include your theme.

Include a lowercase ``name``, your preferred ``author`` credit and a short ``description``. Add a ``reference`` if you adapted another palette.

You can also submit a single file under ``irsim/config/themes/`` in a pull request. Use a unique filename such as ``indigo.yaml`` with lowercase letters, digits and optional hyphens between words. Choose a name other than ``cobalt`` so the gallery can load the local example. The pull request workflow generates a preview automatically.

Gallery
-------

Each preview shows navigation, LiDAR, a multi-robot color cycle and a grid map in reading order.

.. include:: _static/themes/gallery.inc

Try a theme
-----------

Run ``python usage/28theme_world/theme_world.py`` from the repository root to try inkwash. The script also registers the custom theme in ``cobalt.yaml``. You can also save :download:`theme_world.py <../../usage/28theme_world/theme_world.py>`, :download:`theme_world.yaml <../../usage/28theme_world/theme_world.yaml>` and :download:`cobalt.yaml <../../usage/28theme_world/cobalt.yaml>` in the same folder and run ``python theme_world.py`` there.

The robot scans three circular obstacles and a grid map with LiDAR. The shaded sector shows its field of view. A fixed ``seed`` keeps the map the same when you switch themes.

To switch to the custom theme, change ``theme: inkwash`` to ``theme: cobalt`` in ``theme_world.yaml`` and run the script again. Edit ``colors.obstacle`` in ``cobalt.yaml`` to recolor the circles, and ``colors.obstacle_edge`` to recolor their outlines and the occupied cells.

.. tab-set::

   .. tab-item:: Python Script

      .. literalinclude:: ../../usage/28theme_world/theme_world.py
         :language: python

   .. tab-item:: YAML Configuration

      .. literalinclude:: ../../usage/28theme_world/theme_world.yaml
         :language: yaml
         :emphasize-lines: 10

   .. tab-item:: Custom Theme

      .. literalinclude:: ../../usage/28theme_world/cobalt.yaml
         :language: yaml

   .. tab-item:: Demonstration
      :selected:

      .. grid:: 1 1 2 2

         .. grid-item::
            :class: sd-text-center

            ``theme: inkwash``

            .. image:: _static/themes/animation_inkwash.gif
               :alt: The inkwash theme shows a dark robot scanning circles and a grid map on warm paper, leaving a fading ink trail.

         .. grid-item::
            :class: sd-text-center

            ``theme: cobalt``

            .. image:: _static/themes/animation_cobalt.gif
               :alt: The cobalt theme shows the same route with a blue robot and orange LiDAR beams.
