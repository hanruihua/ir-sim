import irsim

# Register the custom theme so theme_world.yaml can select it by name.
irsim.theme_load("cobalt.yaml")
env = irsim.make("theme_world.yaml")

for _ in range(200):
    env.step()
    env.render()

    if env.done():
        break

env.end()
