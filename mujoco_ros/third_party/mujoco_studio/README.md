# MuJoCo Studio (vendored, MuJoCo 4.0.1)

MuJoCo releases ship the `mujoco_studio` executable but no Studio library, and
Studio's `App` keeps its `StepControl` private. This directory is our own copy
of the Studio sources from MuJoCo **4.0.1**, changed so our executables can
embed Studio and drive the same pause, speed, and single-step state the Studio
GUI uses.

The tree is ours, not a live upstream mirror. It builds only
`libmujoco_studio.so` and links it against the MuJoCo release in `MUJOCO_DIR`
(imported `mujoco::mujoco`); it never builds or installs `libmujoco`.

## Layout

- `CMakeLists.txt` — our root project: imports the release `libmujoco` from
  `MUJOCO_DIR`, fetches Abseil, then adds the two subdirectories below.
- `studio/` — Studio sources minus tests, the `mujoco_studio` executable, the
  WASM client, and the macOS/Windows platform files. Linux only.
- `src/render/filament/` — the Filament renderer Studio links statically.
- `src/engine/`, `src/user/` — the private engine headers Studio and the
  renderer include. The functions they declare are exported by the release
  `libmujoco.so`; no engine source is compiled here.
- `cmake/` — `FindOrFetch` and the Studio dependency fetchers (Filament, SDL2,
  Dear ImGui, ImPlot, libwebp, fonts) with their upstream pins and patches.
- `LICENSE` — upstream Apache-2.0 license. DeepMind headers stay on every file;
  files we changed carry a `Modified by NEURA Robotics` notice.

## Neura changes

1. `mujoco::studio::SimControl` (`studio/sim/sim_control.h`): pause get/set,
   `RequestSingleStep`, speed get/set. `SetSpeed` snaps to the GUI's speed
   presets so the GUI shows the effective speed. `App::sim_control()` returns
   it; `LauncherConfig::on_app_ready` hands it to the `LaunchStudio` caller.
   `launcher.h` no longer pulls in `app.h` (C++20, Filament headers).
2. The build produces `libmujoco_studio.so` with Studio's static dependencies
   linked in and only `mujoco::studio` symbols exported
   (`studio/studio_library.lds`). Install component `studio_library` installs
   the library, its assets (`lib/assets`, found relative to the library), and
   the Studio headers.
3. `LaunchStudio` returns 1 and prints the error when the initial `model_file`
   fails to load. Studio itself falls back to an empty model after a failed
   load (`App::SetLoadError`), which an embedding executable cannot tell apart
   from an intended empty scene; `App::load_failed()` exposes the distinction.
4. Headless graphics modes create the SDL window with `SDL_WINDOW_HIDDEN`, so
   local test runs do not pop up or steal focus.
5. `LauncherConfig::on_app_created` hands out the `SimControl` right after the
   App is created, before the initial load. Embedders that decide the pause
   state before the first step (start paused) attach there.
6. `LauncherConfig::on_app_quitting` runs on the main thread after the main
   loop exits, before the App is destroyed and joins the physics thread.
   Embedders wake anything that can block the physics thread there.
7. `ModelPlugin::post_reset` runs after Studio resets the physics state in
   place (Reset, keyframe load, automatic reset after divergence), before the
   reset state enters the history. The reset of a newly loaded model does not
   call it; `post_model_loaded` covers that. Embedders keep state derived from
   `mjData`, such as the published sim time, consistent with the reset there.
8. `LauncherConfig::quit_requested` is polled every frame of the main loop;
   true quits like closing the window. `handle_signals = false` sets
   `SDL_HINT_NO_SIGNAL_HANDLERS`, so SDL leaves SIGINT/SIGTERM to the embedding
   process (e.g. a Python interpreter running Studio on a worker thread).

## Install

```bash
MUJOCO_DIR=$HOME/.mujoco/mujoco-4.0.1 ./install_studio_library.sh [work_dir]
```

`MUJOCO_DIR` must hold the MuJoCo 4.0.1 release. The script configures and
builds this directory against the release `libmujoco.so` and installs
`lib/libmujoco_studio.so`, `lib/assets/`, `include/mujoco/studio/`, and
`lib/mujoco_studio.stamp` into `MUJOCO_DIR`. Pass `work_dir` to keep the build
tree for fast reruns. The first build fetches the dependencies (Filament is the
large one) and needs network access.

The stamp records `pin=4.0.1` and a `source_hash` of this directory (all files
except `README*`, `install_studio_library.sh`, and `build/`).
`mujoco_ros/cmake/ConfigureStudio.cmake` recomputes the hash at configure time
and rejects a library built from another tree; rerun the script after any edit
here. A consumer that does not see this directory at
`<ConfigureStudio.cmake dir>/../third_party/mujoco_studio` (for example from a
non-symlinked install space) sets `-DMJR_STUDIO_SOURCE_DIR=<this directory>`.

`mujoco_ros` picks the library up through `WITH_STUDIO` (`AUTO` by default,
`ON` fails when the library is missing) and builds the Studio adapter library
`mujoco_ros_studio`. The `mujoco_sim` package builds the plain `mujoco_server`
against it when configured with `-DBUILD_MIDDLEWARE_FREE=ON`.

## ROS-free use

In a ROS workspace only `mujoco_ros` stages `libmujoco_studio.so`. The plain
`mujoco_server` (`mujoco_sim` with `-DBUILD_MIDDLEWARE_FREE=ON`) belongs in a
separate workspace; do not enable it in the same overlay as a ROS
`mujoco_ros` build. It still finds package `mujoco_ros` for code, so a pure
ROS-free install root is not available yet.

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

## Bumping MuJoCo

There is no patch series to rebase. Port the upstream changes into this tree:

1. Diff upstream `studio/`, `src/render/filament/`, the vendored engine
   headers, and the Studio dependency pins in `cmake/` between the old and the
   new tag (`git diff 4.0.1 <new> -- studio src/render/filament ...`).
2. Apply that diff here, keeping the Neura changes above and our
   `CMakeLists.txt` files. Pull in any new private header the sources include.
3. Bump `MUJOCO_VERSION` in `install_studio_library.sh`, `VERSION` in
   `CMakeLists.txt`, and `MJR_MUJOCO_PIN` in `ConfigureStudio.cmake`.
4. Run the install script against the new release and rebuild `mujoco_ros`.
