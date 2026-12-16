"""Build the same gallery for Sphinx and contributor PRs."""

import os
import re
import shutil
from tempfile import TemporaryDirectory

from irsim import make, preview_theme, theme_load
from irsim.config.theme import read_theme, theme_files


def build_gallery(output: str) -> None:
    os.makedirs(output, exist_ok=True)
    sections = []
    for name, path in theme_files().items():
        data = read_theme(path)
        author = data.get("author", "IR-SIM")
        # Contributor metadata must stay plain text in generated reStructuredText.
        if not all(re.fullmatch(r"[\w @.-]+", s) for s in (name, author)):
            raise ValueError(f"{path}: use plain text for name and author")
        filename = os.path.basename(path)
        slug = filename.removesuffix(".yaml")
        preview_theme(name, os.path.join(output, f"{slug}.png"))
        shutil.copyfile(path, os.path.join(output, filename))
        sections.append(
            f"**{name}**   ·   {author}   ·   :download:`{filename} </_static/themes/{filename}>`\n\n"
            f".. image:: /_static/themes/{slug}.png\n   :alt: {name}\n   :width: 720px\n"
        )
    with open(os.path.join(output, "gallery.inc"), "w", encoding="utf-8") as stream:
        stream.write("\n".join(sections))


if __name__ == "__main__":
    source = os.path.dirname(__file__)
    output = os.path.join(source, "_static", "themes")
    build_gallery(output)
    example = os.path.join(source, "../../usage/28theme_world")
    world = os.path.join(example, "theme_world.yaml")
    custom = theme_load(os.path.join(example, "cobalt.yaml"))
    preview_theme(custom, os.path.join(output, "preview_cobalt.png"))
    for theme, name in ((None, "cobalt"), ("modern", "modern")):
        with TemporaryDirectory() as buffer:
            env = make(world, theme=theme, display=False, save_ani=True)
            env.path_param.ani_buffer_path = buffer
            env.path_param.ani_path = output
            for _ in range(200):
                env.step()
                env.render()
                if env.done():
                    break
            env.end(ani_name=f"animation_{name}")
