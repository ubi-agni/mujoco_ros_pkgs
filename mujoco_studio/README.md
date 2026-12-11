# mujoco_studio (MuJoCo Studio 4.0.1)

MuJoCo releases ship the `mujoco_studio` executable but no Studio library, and
Studio's `App` keeps its `StepControl` private. This package holds our own copy
of the Studio sources from MuJoCo **4.0.1**, changed so our executables can
embed Studio and drive the same pause, speed, and single-step state the Studio
GUI uses.

The tree is ours, not a live upstream mirror, and follows the repository's
formatting hooks like any other source. It builds only `libmujoco_studio.so`
and links it against the MuJoCo release in `MUJOCO_DIR` (imported
`mujoco::mujoco`); it never builds or installs `libmujoco`.

The package itself compiles nothing and depends on no ROS client library. Its
colcon build installs the tree and the `ConfigureStudio` CMake module that
consumers (`mujoco_ros`, `mujoco_nexus_sim`) use to build, verify, and link the
library. Not to be confused with `mujoco_ros_studio`, the
`mujoco_ros` library that hosts the ROS server on Studio.

## Layout

- `cmake/ConfigureStudio.cmake` — checks `MUJOCO_DIR`, compares the stamp in it
  with `library/`, builds the library when the stamp does not match, imports
  `mujoco::studio`, and stages the library into the install space of the stage
  owner. Consumers call `find_package(mujoco_studio)` (ROS 1: a `catkin`
  component) and then `include(ConfigureStudio)`.
- `cmake/BuildStudioLibrary.cmake` — the configure-time build and install of
  `library/` into `MUJOCO_DIR` that `ConfigureStudio` runs on a stamp mismatch.
- `test/` — CMake `-P` contracts for `ConfigureStudio` and the package layout.
- `library/CMakeLists.txt` — the Studio root project: imports the release
  `libmujoco` from `MUJOCO_DIR`, fetches Abseil, then adds the two
  subdirectories below.
- `library/studio/` — Studio sources minus tests, the `mujoco_studio`
  executable, the WASM client, and the macOS/Windows platform files. Linux
  only.
- `library/src/render/filament/` — the Filament renderer Studio links
  statically.
- `library/src/engine/`, `library/src/user/` — the private engine headers
  Studio and the renderer include. The functions they declare are exported by
  the release `libmujoco.so`; no engine source is compiled here.
- `library/src/web/` — the web viewer's UI wire codec and headless UI session,
  vendored from mujoco-studio 4.0.1 (`mujoco/studio/web/`).
- `library/cmake/` — `FindOrFetch` and the Studio dependency fetchers
  (Filament, SDL2, Dear ImGui, ImPlot, libwebp, fonts) with their upstream
  pins and patches.
- `library/LICENSE` — upstream Apache-2.0 license. DeepMind headers stay on
  every file; files we changed carry a `Changed by us (David P. Leins)` notice.

## Changed by us

Maintainer / author: David P. Leins.


1. `mujoco::studio::SimControl` (`studio/sim/sim_control.h`): pause get/set,
   `RequestSingleStep`, speed get/set, `RequestReset` and `RequestReload`.
   `SetSpeed` snaps to the GUI's speed presets so the GUI shows the effective
   speed; `SetExactSpeed` applies a speed as given (above 100% or infinity for
   unbound) and moves the GUI index only onto an exact preset. The reset and
   reload run through hooks the `App` installs (`App::RunSimReload`), not gated
   by the viewer role. `App::sim_control()` returns it;
   `LauncherConfig::on_app_ready` hands it to the `LaunchStudio` caller.
   `launcher.h` no longer pulls in `app.h` (C++20, Filament headers).
1a. `kPercentRealTime` (`studio/ux/gui.h`): presets include speeds above 100% and
   unbound (`Inf`), so the speed slider, toolbar combo, and shortcuts can match
   Control-API / Python RTF > 1 and unbound. Default App index stays at 100%.
2. The build produces `libmujoco_studio.so` with Studio's static dependencies
   linked in and only `mujoco::studio` symbols exported
   (`studio/studio_library.lds`). Install component `studio_library` installs
   the library, its assets (`lib/assets`, found relative to the library), and
   the Studio headers.
3. `LaunchStudio` returns 1 and prints the error when the initial `model_file`
   fails to load. Studio itself falls back to an empty model after a failed
   load (`App::SetLoadError`), which an embedding executable cannot tell apart
   from an intended empty scene; `App::load_failed()` exposes the distinction.
4. Headless graphics modes never show an SDL UI (including Wayland/`DISPLAY=:20`
   auto-offscreen fallback). `hide_window` also hides a non-headless window.
   Neither flag force-shows a window. Tests that set explicit headless or
   `hide_window=true` stay hidden; Present never blits or swaps in those cases.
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
9. Filament feature tier defaults to the maximum supported level (clamped by
   the backend). Override with `MUJOCO_FILAMENT_FEATURE_LEVEL=0|1|2|3`
   (`unset`/empty = max; `0` = lowest compatibility tier). Invalid values abort
   startup.
10. `mujoco::studio::WebUiPort` (`studio/web/web_ui_port.h`) draws Studio's
   UI in its own headless Dear ImGui and ImPlot context for one web viewer and
   hands out Studio UI wire messages as bytes. The wire codec and session it
   wraps (`library/src/web/`) are vendored from mujoco-studio 4.0.1
   `mujoco/studio/web/`, reformatted to repository style. They include Dear
   ImGui, which stays private to the library, so they are not installed. The
   version script also exports their `mujoco::studio::netui` symbols; those are
   not API.

11. `SpecEditorPlugin::take_model_swap` is polled every update; a plugin that
   hands over a compiled `.mjb` replaces the live model, which takes over the
   running qpos/qvel/ctrl/act/time under the same safety check as a SpecEditor
   compile (`StateMapMismatch`). Nothing is reset, `post_model_loaded` is not
   called and `post_editor_compile` follows. Embedders use it to swap in a
   model they composed and compiled outside Studio (Reload world); a throw or
   an unmappable state keeps the prior model and records a load error;
   `model_swap_done` reports each decision to the embedder. A swap that
   installed also becomes what a later Studio reload loads.

12. `SpecEditorPlugin::take_spec_swap` is polled every update; a plugin that
   hands over a new `mjSpec` (typically an edited copy of the live spec it
   receives) replaces the live model, even when the new spec adds or removes
   joints and actuators. The spec is compiled first; the running
   qpos/qvel/ctrl/act of every joint and actuator both models have are carried
   over by name (unnamed joints by body name and joint position), new degrees
   of freedom start at the model defaults and the time is kept. A spec that
   does not compile, or a live joint or actuator without a counterpart, keeps
   the prior model and records a load error. Nothing is reset,
   `post_model_loaded` is not called, `post_editor_compile` follows and the
   SpecEditor restarts from the new spec; `model_swap_done` reports each
   decision. Unlike the `take_model_swap` check, this does not refuse a changed
   state size. A plugin whose spec deletes bodies names them in `removed_bodies`:
   the joints and actuators of those subtrees (and actuators on tendons through
   them) may vanish, every other live joint and actuator still needs a
   counterpart.

13. `StepControl` (`studio/sim/step_control.*`) no longer clamps the speed to
   100%: it is at least 0.1%, and infinity means unbound, which steps as fast
   as the per-call CPU budget allows with no sync target. Studio's own GUI
   still offers presets up to 100% only.

14. `ux::SetSpeedIndex` (`studio/ux/gui.cc`) skips a request only when the index
   matches and `StepControl::GetSpeed()` already equals the preset. After an
   exact or unbound speed from an embedder the index can match a preset the
   speed does not, and a click on that preset (or the model's default speed on
   load) must still apply it.

15. `ModelHolder::PostInit` (`studio/sim/model_holder.cc`) sets a load error when
   a compiled (`.mjb`) model fails to load, instead of dereferencing a null
   model.

## Install

There is nothing to install by hand. `include(ConfigureStudio)` runs at
configure time and needs `MUJOCO_DIR` (CMake variable or environment variable)
to hold the MuJoCo 4.0.1 release (`lib/libmujoco.so.4.0.1` and
`include/mujoco/mujoco.h`); it stops with an error otherwise. Studio is always
required: `-DWITH_STUDIO=OFF` (or any value but `ON`) is rejected.

The stamp `lib/mujoco_studio.stamp` in `MUJOCO_DIR` records `pin=4.0.1` and a
`source_hash` of `library/` (all files except `README*` and `build/`).
`ConfigureStudio` recomputes the hash at configure time:

- **Stamp matches** (library, headers, pin and hash all current): nothing is
  compiled, and `MUJOCO_DIR` is not written to. Editing a file under
  `library/` re-runs configure, so the next build notices.
- **Anything else** (first configure, another MuJoCo pin, an edited tree, a
  missing library): the library is configured, built and installed into
  `MUJOCO_DIR` (`lib/libmujoco_studio.so`, `lib/assets/`,
  `include/mujoco/studio/`), then the stamp is written. `MUJOCO_DIR` must be
  writable for this; configure stops before compiling when it is not. A failing
  dependency fetch or build stops the configure and leaves no stamp.

The first build fetches the dependencies (Filament is the large one) and needs
network access. These settings (CMake variable or environment variable) steer
the build:

- `MJR_STUDIO_DEPS_DIR` — the `_deps` directory of an earlier Studio build.
  Each `<name>-src` tree in it replaces its download
  (`FETCHCONTENT_SOURCE_DIR_<NAME>`). FetchContent skips the patch step and the
  generated dependency `CMakeLists.txt` copy for such a tree, so it must be
  one that an earlier Studio build already patched and populated; a tree taken
  from anywhere else builds unpatched or fails. A `MUJOCO_CMAKE_DEP_CACHE`
  tarball is unpacked and patched like a download.
- `MJR_STUDIO_BUILD_DIR` — where the Studio build tree lives (default
  `<build dir>/mujoco_studio_build`). Keep it between runs for incremental
  rebuilds.
- `MUJOCO_CMAKE_DEP_CACHE`, `FETCHCONTENT_BASE_DIR`,
  `FETCHCONTENT_FULLY_DISCONNECTED` — passed to the Studio build unchanged.

`ConfigureStudio` hashes the `library/` directory next to its own `cmake/`
directory, in the source tree and in the install space alike. A consumer that
needs another tree sets `-DMJR_STUDIO_SOURCE_DIR=<dir>`.

`mujoco_nexus` builds the Studio host library `mujoco_nexus_studio` and is the
only package that stages `libmujoco_studio.so` into its install space
(`MJR_STAGE_STUDIO_LIBRARY`). `mujoco_ros` adds the ROS flavor
`mujoco_ros_studio` on top of it. The `mujoco_nexus_sim` package builds the plain
`mujoco_server` against it when configured with `-DBUILD_MIDDLEWARE_FREE=ON`.
Build the packages that include `ConfigureStudio` one after another, not in
parallel, so two configures never rebuild the same `MUJOCO_DIR` at once.

## ROS-free use

In a ROS workspace only `mujoco_nexus` stages `libmujoco_studio.so`. The plain
`mujoco_server` (`mujoco_nexus_sim` with `-DBUILD_MIDDLEWARE_FREE=ON`) belongs in a
separate workspace; do not enable it in the same overlay as a ROS
`mujoco_ros` build. `mujoco_nexus_sim` depends only on `mujoco_nexus` and
`mujoco_studio`, so a ROS-free overlay needs just those three packages.
"ROS-free" here means no ROS middleware (`rclcpp`, `roscpp`, `rmw`,
`pluginlib`). The packages still build with catkin or ament and need
`ROS_VERSION`, and `mujoco_nexus` resolves `package://` URIs through `roslib`
or `ament_index_cpp`.

## Using the port

```cpp
std::atomic<mujoco::studio::SimControl*> port{nullptr};

mujoco::studio::LauncherConfig config;
config.on_app_ready = [&](mujoco::studio::SimControl& p) { port.store(&p); };
// Viewer mutations are denied unless a guard allows them:
config.may_mutate = mujoco::studio::AllowAllMutations();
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

There is no patch series to rebase. Port the upstream changes into
`library/`:

1. Diff upstream `studio/`, `src/render/filament/`, the private engine
   headers, and the Studio dependency pins in `cmake/` between the old and the
   new tag (`git diff 4.0.1 <new> -- studio src/render/filament ...`).
2. Port that diff into `library/`, keeping the changes above and our
   `CMakeLists.txt` files. Pull in any new private header the sources include.
   The sources use this repository's clang-format style, not upstream's, so
   upstream hunks do not apply verbatim; port them by hand and let the hooks
   reformat.
3. Bump `VERSION` in `library/CMakeLists.txt` and `MJR_MUJOCO_PIN` in
   `cmake/ConfigureStudio.cmake`.
4. Point `MUJOCO_DIR` at the new release and rebuild `mujoco_ros`; configure
   rebuilds the Studio library against it.
