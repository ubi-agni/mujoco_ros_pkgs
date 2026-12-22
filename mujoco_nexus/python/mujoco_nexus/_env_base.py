"""The part of MujocoEnv that does not depend on a middleware: everything a Studio-hosted Simulation Server in this
process offers through its host object (stepping, pause, attach, reset, live ``model``/``data``, runtime options).
Flavors subclass `EnvBase`, start their host and hand it over with `_adopt`."""

import os

import mujoco


def _studio_owned(feature, instead):
    return NotImplementedError(
        f"{feature} is not available: MuJoCo Studio owns the model and data of a MujocoEnv. {instead}"
    )


_NEW_ENV = (
    "Shut this MujocoEnv down and construct a new one with model_path= or from_description()."
)


class RuntimeSettings:
    """Live view on the settings a MujocoEnv can change."""

    def __init__(self, env):
        object.__setattr__(self, "_env", env)

    def __setattr__(self, name, value):
        if name in ("running", "rt_factor", "gravity"):
            object.__setattr__(self, name, value)
            return
        raise AttributeError(f"'{name}' is not a writable runtime setting")

    @property
    def running(self):
        return self._env.is_running

    @running.setter
    def running(self, value):
        self._env.toggle_paused(not bool(value))

    @property
    def rt_factor(self):
        return self._env.binding.rt_factor

    @rt_factor.setter
    def rt_factor(self, value):
        self._env.set_rt_factor(float(value))

    @property
    def gravity(self):
        return self._env.get_gravity()

    @gravity.setter
    def gravity(self, value):
        self._env.set_gravity(value)

    @property
    def eval_mode(self):
        return self._env.binding.eval_mode


_ENABLE_FLAG_FIELDS = {
    int(mujoco.mjtEnableBit.mjENBL_OVERRIDE): 'override_contacts',
    int(mujoco.mjtEnableBit.mjENBL_ENERGY): 'energy',
    int(mujoco.mjtEnableBit.mjENBL_FWDINV): 'fwd_inv',
    int(mujoco.mjtEnableBit.mjENBL_INVDISCRETE): 'inv_discrete',
}

_DISABLE_FLAG_FIELDS = {
    int(mujoco.mjtDisableBit.mjDSBL_CONSTRAINT): 'constraint_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_EQUALITY): 'equality_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_FRICTIONLOSS): 'frictionloss_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_LIMIT): 'limit_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_CONTACT): 'contact_disabled',
    # Passive is exposed as one option that covers both bits, so either bit maps to it.
    int(mujoco.mjtDisableBit.mjDSBL_SPRING): 'passive_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_DAMPER): 'passive_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_GRAVITY): 'gravity_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_CLAMPCTRL): 'clampctrl_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_WARMSTART): 'warmstart_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_FILTERPARENT): 'filterparent_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_ACTUATION): 'actuation_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_REFSAFE): 'refsafe_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_SENSOR): 'sensor_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_MIDPHASE): 'midphase_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_EULERDAMP): 'eulerdamp_disabled',
    int(mujoco.mjtDisableBit.mjDSBL_ISLAND): 'island',
    int(mujoco.mjtDisableBit.mjDSBL_MULTICCD): 'multiccd',
}

# Runtime option fields that hold the opposite sense of their MuJoCo disable bit.
_INVERTED_DISABLE_FIELDS = frozenset({'island', 'multiccd'})


class EnvBase:
    """Python handle on a Studio-hosted Simulation Server in this process. Only one may run per process at a time,
    whichever flavor started it."""

    _running = False
    _env = None

    @staticmethod
    def _ensure_none_running():
        if EnvBase._running:
            raise RuntimeError(
                "only one MujocoEnv may run per process at a time; shut the other one down first"
            )

    def _adopt(self, host):
        """Takes the started host; the env is running from here on."""
        self._env = host
        EnvBase._running = True
        self._settings = RuntimeSettings(self)

    def _release_resources(self):
        """What a flavor holds besides the host (ROS core, parameters); called by shutdown after the host quit."""

    def _shutdown_host(self):
        error = None
        if getattr(self, "_env", None) is not None:
            try:
                self._env.shutdown()
            except BaseException as exc:
                error = exc
            finally:
                self._env = None
                EnvBase._running = False
        return error

    def shutdown(self):
        """Quits Studio and releases the flavor's resources. Raises when Studio does not quit in time."""
        native_error = self._shutdown_host()
        try:
            self._release_resources()
        except RuntimeError as exc:
            if native_error is None:
                raise
            raise native_error from exc
        if native_error is not None:
            raise native_error

    def step(self, num_steps=1, blocking=True):
        """Advances a paused env by `num_steps`; with `blocking` it returns once they ran.

        A blocking step cannot run while physics is held: inside `with env.lock():`, or while another thread
        holds it, it raises RuntimeError at once instead of waiting."""
        return self._env.step(num_steps, blocking)

    def pause(self, admin_hash=""):
        return self.toggle_paused(True, admin_hash)

    def unpause(self, admin_hash=""):
        return self.toggle_paused(False, admin_hash)

    def toggle_paused(self, paused, admin_hash=""):
        return self._env.toggle_paused(paused, admin_hash)

    def set_rt_factor(self, rt_factor, admin_hash=""):
        """Run at `rt_factor` times real time; values above 1.0 run faster than real time and 0.0 is unbound
        (as fast as possible). A negative, non-finite or below-minimum (0.001) factor raises ValueError.
        """
        return self._env.set_rt_factor(rt_factor, admin_hash)

    def get_gravity(self):
        return self._env.get_gravity()

    def set_gravity(self, gravity, admin_hash=""):
        return self._env.set_gravity(list(gravity), admin_hash)

    def attach_from_string(self, mjcf, parent_name, admin_hash=""):
        """Attaches an MJCF string under a body or frame (or "world") and returns the attached root body name.

        Compile/stage refusals raise RuntimeError and leave the running model unchanged. A plugin Load failure
        after the model swap also raises, but the installed model stays (every Attach restarts all plugins).
        """
        return self._env.attach_from_string(mjcf, parent_name, admin_hash)

    def attach_from_path(self, path, parent_name, admin_hash=""):
        """Like attach_from_string, loading the MJCF from a file; its assets resolve next to the file."""
        return self._env.attach_from_path(os.fspath(path), parent_name, admin_hash)

    def attach_from_spec(self, spec, parent_name, admin_hash=""):
        """Like attach_from_string, for a mujoco.MjSpec. Studio attaches a copy; the caller keeps the spec."""
        return self._env.attach_from_spec(spec, parent_name, admin_hash)

    def detach_body(self, body_name, admin_hash=""):
        """Removes a body and its subtree. Raises RuntimeError when the body is unknown (prior model kept) or when
        a plugin Load fails after the detach swap (installed model stays; all plugins restart)."""
        self._env.detach_body(body_name, admin_hash)

    def reset(self, admin_hash=""):
        """Resets the simulation to the selected keyframe, or the model defaults, as Studio's Reset does.

        Blocks until Studio ran it. Raises RuntimeError when refused (wrong admin hash, no running host).
        """
        self._env.reset(admin_hash)

    def reload(self, admin_hash=""):
        """Reloads the model file Studio loaded; the running state is discarded and `model` / `data` retarget.

        Blocks until the new model is bound. Raises RuntimeError when refused or when the file no longer loads;
        Studio is then left on an empty model (`model.nq == 0`) until a later reload succeeds. Studio takes the
        speed from the model again. After a timeout error a reload that already started may still complete.
        """
        self._env.reload(admin_hash)

    def reload_world(self, admin_hash=""):
        """Recomposes only the world of a description-bundle model, keeping the robot and the running dynamics.

        A model without a description-bundle session (for example a plain .mjb) gets a stock reload() plus a warning
        in the host log. Raises RuntimeError when refused or failed; the prior model is kept where possible,
        and, for a description-bundle model, while a model edit made in `lock()` is still pending (use `reload()`
        to discard it).
        """
        self._env.reload_world(admin_hash)

    @property
    def runtime_options(self):
        return self._env.runtime_options

    def apply_runtime_options(self, values):
        return self._env.apply_runtime_options(values)

    @property
    def model_valid(self):
        return self._env.model_valid

    @property
    def settings(self):
        return self._settings

    @property
    def sim_info(self):
        return self._env.sim_info

    @property
    def plugin_stats(self):
        return self._env.plugin_stats

    @property
    def plugin_names(self):
        return self._env.plugin_names

    @property
    def handle_namespace(self):
        return self._env.handle_namespace

    @property
    def is_running(self):
        return self._env.is_running

    def load_from_path(self, path):
        raise _studio_owned("Loading another model", _NEW_ENV)

    def load_from_string(self, model_xml, filename=''):
        raise _studio_owned("Loading another model", _NEW_ENV)

    def load_model_from_string(self, model_or_path):
        raise _studio_owned("Loading another model", _NEW_ENV)

    def lock(self):
        """Context manager that holds Studio's physics thread for the whole ``with`` body.

        Nothing steps and no model is swapped meanwhile, so ``data.time`` stays put and ``model.nq``
        and ``len(data.qpos)`` always come from the same Model Generation. Inside the body, assigning
        a whole attribute of ``env.data`` or ``env.model`` writes it at once, on the physics thread
        (``data.qpos = values``). The value must have the live field's exact shape and finite numbers.
        Only the state and input arrays of ``env.data`` and the documented parameters of ``env.model``
        (masses, inertias, sizes, friction, gains, ...) are writable; ``env.model.opt`` is not (use
        ``apply_runtime_options``), and neither are derived arrays, indices, types or sizes.
        Arrays you read stay read-only copies, so ``data.qpos[0] = x`` raises ValueError even here.
        ``env.step()`` inside the block raises RuntimeError, and leaving the block from another thread
        raises RuntimeError and keeps the hold. A model edit stays pending until the next recompile,
        so ``reload_world()`` of a description-bundle model refuses until then; ``reload()`` discards it.
        A held lock also freezes Studio's own window and every other Control API call, which fail
        with RuntimeError ("Timed out") after 2 s: keep the body short. Nested ``lock()`` blocks of one
        thread share the outermost hold; a second thread's ``lock()`` raises RuntimeError.
        ``shutdown()`` ends a hold that is still open."""
        return self._env.lock()

    def batch_edit(self):
        """Context manager that stages ``env.data`` writes and applies them together on a clean exit.

        Inside the ``with`` body, assigning a whole attribute of ``env.data`` (``data.qpos = values``)
        is only recorded: ``env.data`` still shows the live values until the body ends. Each write is
        checked when staged (writable field, exact shape, finite numbers, integers in range). A clean exit applies every
        staged write in one call on the physics thread; they are all checked against the live model
        first, so a failing apply (for example a recompile that changed a size) changes nothing and
        raises. An exception in the body drops everything staged. If the apply itself fails (physics
        wait timeout, host shut down) the batch is consumed and its edits are lost. Physics is not held: the simulation
        may step between staging and the apply. Item or slice assignment still raises, as in
        ``lock()``. Only ``env.data`` can be staged (use ``lock()`` for model edits); ``batch_edit()``
        does not nest and cannot be combined with ``lock()``: both raise RuntimeError."""
        return self._env.batch_edit()

    @property
    def model(self):
        """Live view of Studio's mjModel, resolved against the current Model Generation on every
        attribute access, so it stays usable across recompiles and attaches.

        Each read takes the physics hold and returns a detached copy (arrays are read-only). Stores
        raise RuntimeError outside ``with env.lock():``, where they apply immediately; only the
        documented parameters (masses, inertias, sizes, friction, gains, ...) are writable, and they
        reach the next recompile. ``opt`` and ``stat`` are read-only: use ``apply_runtime_options``.
        The view is not a ``mujoco.MjModel`` and cannot be passed to ``mujoco.mj_*``. Not exposed yet: names and named accessors, ``vis``, and the
        contact, solver, warning and timer statistics (``contact`` raises NotImplementedError). Reads
        of different attributes outside ``lock()`` are separate snapshots: a recompile between ``nq``
        and ``qpos`` can yield sizes from two generations (``env.binding.model_generation`` tells
        them apart); inside ``lock()`` they agree."""
        return self._env.model

    @property
    def data(self):
        """Live view of Studio's mjData, resolved against the current Model Generation on every
        attribute access, so it stays usable across recompiles and attaches.

        Each read takes the physics hold and returns a detached copy (arrays are read-only). Stores
        raise RuntimeError outside ``with env.lock():``, where they apply immediately; only ``time``,
        the state (``qpos``, ``qvel``, ``act``), the inputs (``ctrl``, ``qfrc_applied``, ``xfrc_applied``,
        ``mocap_*``, ``eq_active``, ``userdata``) and ``qacc_warmstart`` are writable. The view is not a
        ``mujoco.MjData`` and cannot be passed to ``mujoco.mj_*``. Not exposed yet: names and named
        accessors, ``vis``, and the contact, solver, warning and timer statistics (``contact`` raises
        NotImplementedError). Reads of different attributes outside ``lock()`` are separate
        snapshots: a recompile between ``nq`` and ``qpos`` can yield sizes from two generations
        (``env.binding.model_generation`` tells them apart); inside ``lock()`` they agree."""
        return self._env.data

    def attach_viewer(self, active=True):
        raise _studio_owned(
            "attach_viewer()", "Construct the MujocoEnv with headless=False to see Studio."
        )

    def set_enableflag(self, bit: int, enable: bool):
        if isinstance(bit, mujoco._enums.mjtEnableBit):
            bit = bit.value
        field = _ENABLE_FLAG_FIELDS.get(int(bit))
        if field is None:
            raise ValueError(f'unsupported enable flag bit: {bit}')
        current = getattr(self.runtime_options, field)
        if current == enable:
            return
        self.apply_runtime_options({field: enable})

    def set_disableflag(self, bit: int, disable: bool):
        if isinstance(bit, mujoco._enums.mjtDisableBit):
            bit = bit.value
        field = _DISABLE_FLAG_FIELDS.get(int(bit))
        if field is None:
            raise ValueError(f'unsupported disable flag bit: {bit}')
        value = not disable if field in _INVERTED_DISABLE_FIELDS else disable
        current = getattr(self.runtime_options, field)
        if current == value:
            return
        self.apply_runtime_options({field: value})

    def toggle_enableflag(self, bit: int):
        if isinstance(bit, mujoco._enums.mjtEnableBit):
            bit = bit.value
        field = _ENABLE_FLAG_FIELDS.get(int(bit))
        if field is None:
            raise ValueError(f'unsupported enable flag bit: {bit}')
        current = getattr(self.runtime_options, field)
        self.apply_runtime_options({field: not current})

    def toggle_disableflag(self, bit: int):
        if isinstance(bit, mujoco._enums.mjtDisableBit):
            bit = bit.value
        field = _DISABLE_FLAG_FIELDS.get(int(bit))
        if field is None:
            raise ValueError(f'unsupported disable flag bit: {bit}')
        current = getattr(self.runtime_options, field)
        self.apply_runtime_options({field: not current})

    @property
    def binding(self):
        return self._env

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.shutdown()

    def __del__(self):
        self.shutdown()
