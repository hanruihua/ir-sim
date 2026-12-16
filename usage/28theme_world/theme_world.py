import irsim

irsim.theme_load("cobalt.yaml")
env = irsim.make("theme_world.yaml")

for _ in range(200):
    env.step()
    env.render()

    if env.done():
        break

env.end()
