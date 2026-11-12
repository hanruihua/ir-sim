"""Opt-in device-resident batched world (PyTorch).

Nothing here is imported by :func:`irsim.make`; users create the batched world
explicitly, e.g. ``TorchBatchWorld.from_env(irsim.make("world.yaml"), num_envs=1024)``.
Requires ``torch`` (and a CUDA build for ``device="cuda"``); ``device="cpu"`` works
without a GPU and is what the tests use.
"""

from irsim.gpu.batch_world import TorchBatchWorld

__all__ = ["TorchBatchWorld"]
