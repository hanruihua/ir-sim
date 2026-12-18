Configuration
=============

An IR-SIM scenario can contain up to five top-level YAML blocks.

- ``world``: the simulation space, clock, coordinate frame, and obstacle map.
- ``robot``: one or more controllable robots (kinematics, shape, goal, behavior, sensors).
- ``obstacle``: static or dynamic obstacles. Robots and obstacles share the **same object schema**, so any key valid for one is valid for the other.
- ``gui``: optional rendering and interaction options.
- ``custom``: application settings available unchanged through ``env.config["custom"]``.

For integration with another simulator, these blocks may instead be nested under
an optional ``irsim`` top-level block. When present, IR-SIM reads and validates
only that mapping; sibling blocks remain available to the other simulator.
``irsim.make("combined.yaml")`` and ``env.reload()`` continue to use the same
YAML filename.

.. code-block:: yaml

   irsim:
     world: {}
     robot: []

   habitat:
     scene: example.glb

The full reference below documents every key, with its default, and includes an interactive schema explorer.

.. toctree::
   :maxdepth: 2

   configuration
   ../themes
