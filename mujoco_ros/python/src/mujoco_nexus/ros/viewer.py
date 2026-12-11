"""MuJoCo Studio's window is the viewer of a :class:`mujoco_nexus.ros.MujocoEnv`.

Construct the MujocoEnv with ``headless=False`` to see it; the GLFW viewer of earlier releases is gone.
"""

_NO_VIEWER = (
    "mujoco_nexus.ros.viewer.{} is not available: MuJoCo Studio owns the simulation and its window is the viewer. "
    "Construct the MujocoEnv with headless=False instead."
)


def launch(env):
    raise NotImplementedError(_NO_VIEWER.format("launch()"))


def launch_passive(env, auto_sync=False):
    raise NotImplementedError(_NO_VIEWER.format("launch_passive()"))
