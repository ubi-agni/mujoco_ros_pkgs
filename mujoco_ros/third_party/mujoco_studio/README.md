# MuJoCo Studio overlay (MuJoCo 4.0.1)

MuJoCo releases ship the `mujoco_studio` executable but no Studio library, and
Studio's `App` keeps its `StepControl` private. This overlay patches the 4.0.1
sources so our own executables can embed Studio and drive the same pause,
speed, and single-step state the Studio GUI uses.

Carry the patches until upstream has an equivalent; then delete this directory
and use the upstream API.

## Patches (`patches/series`)

1. `0001` — `mujoco::studio::SimControl` (`studio/sim/sim_control.h`): pause
   get/set, `RequestSingleStep`, speed get/set. `SetSpeed` snaps to the GUI's
   speed presets so the GUI shows the effective speed. `App::sim_control()`
   returns it; `LauncherConfig::on_app_ready` hands it to the `LaunchStudio`
   caller. `launcher.h` no longer pulls in `app.h` (C++20, Filament headers).
2. `0002` — `MUJOCO_BUILD_STUDIO_LIBRARY=ON` builds `libmujoco_studio.so` with
   Studio's static dependencies linked in and only `mujoco::studio` symbols
   exported. Install component `studio_library` installs the library, its
   assets (`lib/assets`, found relative to the library), and the Studio headers.
3. `0003` — `LaunchStudio` returns 1 and prints the error when the initial
   `model_file` fails to load. Studio itself falls back to an empty model after
   a failed load (`App::SetLoadError`), which an embedding executable cannot tell
   apart from an intended empty scene; `App::load_failed()` exposes the
   distinction.
4. `0004` — Headless graphics modes create the SDL window with
   `SDL_WINDOW_HIDDEN`, so local test runs do not pop up or steal focus.
5. `0005` — `LauncherConfig::on_app_created` hands out the `SimControl` right
   after the App is created, before the initial load. Embedders that decide the
   pause state before the first step (start paused) attach there.
6. `0006` — `LauncherConfig::on_app_quitting` runs on the main thread after
   the main loop exits, before the App is destroyed and joins the physics
   thread. Embedders wake anything that can block the physics thread there.
7. `0007` — `ModelPlugin::post_reset` runs after Studio resets the physics
   state in place (Reset, keyframe load, automatic reset after divergence),
   before the reset state enters the history. The reset of a newly loaded
   model does not call it; `post_model_loaded` covers that. Embedders keep
   state derived from `mjData`, such as the published sim time, consistent
   with the reset there.
8. `0008` — `LauncherConfig::quit_requested` is polled every frame of the main
   loop; true quits like closing the window. `handle_signals = false` sets
   `SDL_HINT_NO_SIGNAL_HANDLERS`, so SDL leaves SIGINT/SIGTERM to the embedding
   process (e.g. a Python interpreter running Studio on a worker thread).

## Install

```bash
MUJOCO_DIR=$HOME/.mujoco/mujoco-4.0.1 ./install_studio_library.sh [work_dir]
```

`MUJOCO_DIR` must hold the MuJoCo 4.0.1 release. The script clones the 4.0.1
tag, applies the series, builds the library against the release
`libmujoco.so`, and installs it into `MUJOCO_DIR`. Pass `work_dir` to keep the
build tree for fast reruns. CI images (`.docker/Dockerfile.ros2`, Noble) run the
same script.

`mujoco_ros` picks the library up through `WITH_STUDIO` (`AUTO` by default,
`ON` fails when the library is missing) and builds the Studio adapter library
`mujoco_ros_studio`. The `mujoco_sim` package builds the plain `mujoco_server`
against it when configured with `-DBUILD_MIDDLEWARE_FREE=ON`.

## Using the port

```cpp
std::atomic<mujoco::studio::SimControl*> port{nullptr};

mujoco::studio::LauncherConfig config;
config.on_app_ready = [&](mujoco::studio::SimControl& p) { port.store(&p); };
// Register ModelPlugins, then:
mujoco::studio::LaunchStudio(argc, argv, config);
```

- `on_app_ready` runs on the main thread after the initial model load, while
  the physics thread is already running: store the reference only.
  `on_app_created` hands out the same reference before the initial load, so
  no step has run yet.
- Call `SimControl` methods only from `ModelPlugin` callbacks. They run on the
  physics thread while the App holds its physics lock, which is the lock the
  GUI takes too.
- The reference is valid until `LaunchStudio` returns.

## Rebasing on a new MuJoCo release

Bump `MUJOCO_VERSION` in `install_studio_library.sh`, apply the series on the
new tag (`git am patches/*.patch`), resolve conflicts, and regenerate the series
with `git format-patch --no-signature --zero-commit -o patches <tag>..HEAD`
(update `patches/series` if file names change).
