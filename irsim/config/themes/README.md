# IR-SIM themes

Share a theme through the [issue form](https://github.com/hanruihua/ir-sim/issues/new?template=theme_submission.yml) or add one YAML file to this directory in a pull request. Use a unique filename such as `indigo.yaml` with lowercase letters, digits and optional hyphens between words. The example in `usage/28theme_world` uses the name `cobalt`, so choose a different name for submissions.

Include a lowercase theme name (`name`), `author` and `description` in your submission.

Keep `obstacle_edge` at a contrast of at least 3:1 against both `background` and `obstacle`. It outlines obstacles and draws line obstacles, occupied map cells and the arrows of moving obstacles.

```yaml
name: indigo
author: "@your-handle"
description: Blue robots on white
colors:
  background: "#FFFFFF"
  obstacle: "#A9BEDC"
  obstacle_edge: "#4C6690"
  robot: "#285490"
  arrow: "#FFFFFF"
  path: "#285490"
styles:
  arrow_style: modern
  traj_alpha: 0.4
```

For a local file, run `irsim.theme_load("indigo.yaml")` first. Packaged themes are already registered. Use the YAML name in `irsim.preview_theme("indigo")` to view all four scenes in one window. To save a PNG, use `irsim.preview_theme("indigo", "preview.png")`. Include the source if you adapted another palette.
