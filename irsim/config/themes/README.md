# IR-SIM themes

Share a theme through the [issue form](https://github.com/hanruihua/ir-sim/issues/new?template=theme_submission.yml) or add one YAML file to this directory in a pull request. Use a unique lowercase filename such as `cobalt.yaml`. Load your file locally with `irsim.theme_load("cobalt.yaml")`. Select it by its YAML name with `theme="cobalt"`. Packaged themes are already registered.

Include a lowercase theme name (`name`), `author` and `description` in your submission.

Keep `obstacle` at a contrast of at least 3:1 against `background`, and `arrow` against `obstacle`. Line obstacles, map cells and arrows on moving obstacles are drawn in these colors.

```yaml
name: cobalt
author: "@your-handle"
description: Blue robots on white
colors:
  background: "#FFFFFF"
  robot: "#285490"
  arrow: "#FFFFFF"
  path: "#285490"
styles:
  arrow_style: modern
  traj_alpha: 0.4
```


Run `irsim.preview_theme("cobalt")` to view all four scenes in one window. To save a PNG for your submission, use `irsim.preview_theme("cobalt", "preview.png")`. Include the source if you adapted another palette.
