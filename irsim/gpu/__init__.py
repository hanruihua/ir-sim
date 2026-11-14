"""Opt-in device-resident batched IR-SIM (PyTorch).

Nothing here is imported by :func:`irsim.make`. The scenario is built once by the CPU
IR-SIM and then transferred::

    env = irsim.make("world.yaml", display=False)
    genv = env.to_gpu(num_envs=1024, device="cuda")      # irsim.gpu.BatchEnv

:class:`BatchEnv` is the general environment (mixed kinematics and shapes, goals,
behaviours, LiDAR, collision modes); :class:`TorchBatchWorld` is the earlier minimal
world (identical circular robots among rectangles and circles). Both require ``torch``
(and a CUDA build for ``device="cuda"``); ``device="cpu"`` works without a GPU.
"""

from irsim.gpu.batch_env import BatchEnv, spec_from_env
from irsim.gpu.batch_world import TorchBatchWorld

__all__ = ["BatchEnv", "TorchBatchWorld", "spec_from_env"]
