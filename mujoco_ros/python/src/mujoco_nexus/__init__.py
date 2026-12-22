"""MuJoCo Nexus: a MuJoCo Studio host with a control API, without a middleware.

The ROS flavor lives in `mujoco_nexus.ros`, installed by `mujoco_ros` into this same package.
"""

import pkgutil

# `mujoco_nexus` is split over install prefixes (this core, a ROS flavor); every prefix ships this same __init__.
__path__ = pkgutil.extend_path(__path__, __name__)

_ENV_NAMES = ("MujocoEnv", "load_model_from_description", "__mujoco_version__")


def __getattr__(name):
    # The ROS-free module needs the `_mujoco_nexus` extension, which exists only when the core was built with
    # BUILD_PYTHON_BINDINGS=ON; importing the package alone must keep working for `mujoco_nexus.ros`.
    if name in _ENV_NAMES:
        from . import env

        return getattr(env, name)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
