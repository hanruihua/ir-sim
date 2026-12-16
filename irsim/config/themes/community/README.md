# Community themes

Share a theme through the [issue form](https://github.com/hanruihua/ir-sim/issues/new?template=theme_submission.yml) or add one YAML file to this directory in a pull request. Use a unique lowercase filename such as `cobalt.yaml`. Load your file locally with `irsim.theme_load("cobalt.yaml")`. Select it by its YAML name with `theme="Cobalt"`. Packaged themes are already registered.

Include a title (`name`), `author` and `description` in your submission.

```yaml
name: Cobalt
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


Run `irsim.preview_theme("Cobalt")` to view all four scenes in one window. To save a PNG for your submission, use `irsim.preview_theme("Cobalt", "preview.png")`. Include the source if you adapted another palette.
