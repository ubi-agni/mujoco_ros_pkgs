"""A Studio-hosted Simulation Server in this process, with no middleware.

Studio owns model, data and stepping and runs on a worker thread; MujocoEnv drives it through the Simulation
Middleware Core. The model is fixed at construction.
"""

import os
from pathlib import Path

from _mujoco_nexus import _StudioHost
from _mujoco_nexus import __mujoco_version__
from _mujoco_nexus import load_model_from_description  # noqa: F401

import mujoco

from ._env_base import EnvBase

if mujoco.__version__ != __mujoco_version__:
    raise Exception(
        f"mujoco_nexus ({__mujoco_version__}) and mujoco (python module: {mujoco.__version__}) version mismatch!"
    )


class MujocoEnv(EnvBase):
    """A Studio-hosted Simulation Server in this process, started paused on `model_path`.

    Only one MujocoEnv may run per process at a time. The constructor returns once the model is operational and
    raises when Studio cannot start it. ``headless=False`` shows Studio's window, which then is the viewer.
    This flavor loads no plugins and publishes no sensors; use ``mujoco_nexus.ros.MujocoEnv`` for those.
    """

    def __init__(
        self,
        model_path,
        admin_hash=None,
        runtime_options=None,
        headless=False,
        unpause=False,
        eval_mode=False,
        gfx_mode="",
        startup_timeout=30.0,
    ):
        self._env = None
        self._ensure_none_running()
        model_path = os.fspath(model_path)
        if not Path(model_path).is_file():
            raise FileNotFoundError(f"model_path '{model_path}' is not a file")
        self._adopt(
            _StudioHost(
                admin_hash=admin_hash or "",
                runtime_options=runtime_options,
                model_path=model_path,
                startup_timeout=float(startup_timeout),
                headless=bool(headless),
                gfx_mode=gfx_mode,
                unpause=bool(unpause),
                eval_mode=bool(eval_mode),
            )
        )
