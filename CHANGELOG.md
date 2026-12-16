<a name="unreleased"></a>
## Unreleased

### Added
* [minor] `launch_server` (ROS 2 Python/XML and ROS 1) exposes optional `attach_prefix` and `world_frame` launch arguments that forward to `description.attach_prefix` / `description.world_frame` only when non-empty; empty keeps defaults (no prefix, `spawn_frame`) (feat/mujoco-4)
* [minor] `description.world_frame` on the description bundle selects the world MJCF frame/body for compose attach (default `spawn_frame`; empty string attaches to `worldbody`) (feat/mujoco-4)
* [minor] `launch_server` (ROS 2 Python/XML and ROS 1) exposes optional `generate_actuators` and `base_mode` launch arguments that forward to `description.generate_actuators` and `description.base_mode` only when non-empty (feat/mujoco-4)
* [major] New package `mujoco_nexus` holds the transport-free core: the Middleware Core, the Studio host adapter, the robot description bundle and converter, the Control API handlers, the web viewer listener, and the render core. It has no ROS middleware (no `rclcpp`, `roscpp`, `rmw` or `pluginlib`); `package://` lookup uses `roslib` or `ament_index_cpp`, and the build needs `ROS_VERSION` and catkin or ament. It is the only package that stages `libmujoco_studio.so`. `mujoco_ros` is now the ROS 1 / ROS 2 flavor built on it (feat/mujoco-4)
* [major] New package `mujoco_nexus_sim` replaces the unreleased `mujoco_sim`: a plain `mujoco_server` with ordered initial load that depends on `mujoco_nexus` only (no ROS middleware; opt in with `BUILD_MIDDLEWARE_FREE=ON`) (feat/mujoco-4)
* [major] New packages `mujoco_nexus_dds` and `mujoco_nexus_dds_msgs` serve the Simulation Control API over plain FastDDS 3 with no ROS in the process. `mujoco_nexus_dds_server` runs the Studio host and answers request/reply topics under `mujoco/<sim_name>/` for pause, reset, shutdown, reload, `reload_world`, real-time factor, gravity, body/geom/equality-constraint state, sim info, loading state, plugin stats, Runtime Options, `attach_model` and `detach_body`, each through the same handlers as the ROS services. DDS has no actions, so the `step` action is `step/goal`, `step/result`, `step/cancel` and a `step/feedback` topic. `shutdown` and `reset` carry an `admin_hash` that `eval_mode` checks; `apply_runtime_options` applies one patch whole or not at all. Sensors, cameras and pluginlib plugins stay ROS-only. The types come from hand-written IDL (`fastddsgen`), and a standalone `mujoco_nexus_dds_client` shows what a third-party client needs. The packages are opt-in with `BUILD_FASTDDS=ON` (without it they build nothing), and need a plain FastDDS 3.6 install that never mixes with the ROS 2 FastRTPS build in one process (feat/mujoco-4)
* [major] MuJoCo Studio host ownership (`mujoco_studio` package, configure-time stamp-gated `libmujoco_studio.so` build into `MUJOCO_DIR`, Studio host adapter in `mujoco_nexus`, and standalone `mujoco_nexus_sim` server) (feat/mujoco-4)
* [major] Transport-neutral `MiddlewareCore` hosting Simulation Control API, Runtime Options, Plugin Host recompile/rebind hooks, and `ServerContext` for plugins (feat/mujoco-4)
* [minor] Active/Passive multi-viewer roles with vacant-only Take control, per-operation Active leases, and Filament role bar gating (feat/mujoco-4)
* [minor] Plugins submit name-keyed compiled-`mjModel` DOF/actuator edit batches via `ServerContext::SubmitModelEditBatch`; Core applies them on the physics thread between steps (including while paused) (feat/mujoco-4)
* [minor] Plugins edit body mass, COM, principal inertia and inertia quaternion, and geom friction, through `ModelEditBatch::body_edits` / `geom_edits` (partial edits allowed; any invalid field rejects the whole batch; `simple` bodies reject COM/inertia-quat edits) (feat/mujoco-4)
* [minor] Plugins read the resolved robot description through `ServerContext::description()`: a `DescriptionSnapshot` with the URDF and SRDF text after the inject handlers and the applied `attach_prefix`, available from `Load`, also on a robot-cache hit; null for a model not from a description bundle (feat/mujoco-4)
* [minor] Plugins change a joint's damping or frictionloss every step through `ServerContext::claim_dof_param` and `DofParamWriter::set`, a claimed writer legal only in `Load` and the last-stage callback and exclusive with batch edits on the same key. A `frictionloss` of `0` is not floored and can drop the friction row (feat/mujoco-4)
* [minor] `PluginControlApi::RequestShutdown(admin_hash)` lets a plugin shut down the Studio host; it needs the same admin hash as pause (feat/mujoco-4)
* [minor] `OffscreenCameraHandle::SetVisualOptions` / `SetVisualFlag` / `SetGeomGroup` set visuals per consumer; all open consumers of one camera must share one option set, and a second distinct set throws `std::logic_error` (feat/mujoco-4)
* [minor] `MUJOCO_FILAMENT_FEATURE_LEVEL` override (`0..3`, unset/empty = max supported tier) and verbose Studio diagnostic breadcrumbs (feat/mujoco-4)
* [minor] Opt-in `sim_time_rewind` launch policy (default `false`: reset/reload keeps sim time monotonic) (feat/mujoco-4)
* [minor] Opt-in web viewer: the Studio host serves the stock MuJoCo Studio browser client (`web_viewer.enable`, default off; `bind_address` default `127.0.0.1`, `port` default `8080`, `dist_dir` and `assets_dir` overrides). Launch args `web_viewer` / `web_viewer_port` map to enable and port. Once bound, the server logs `Web viewer ready: open <url> in a browser to watch the simulation` (wildcard binds use the machine hostname). It needs pip `mujoco-studio==4.1.0` and `mujoco-studio-wasm==4.1.0` and fails startup on another host MuJoCo version. One browser holds the UI slot; other browsers spectate until they take that slot with **Force control**. WebSocket upgrades from another origin get HTTP 403, and HTTP responses carry no CORS grant. Builds need Boost (Beast) and zlib (feat/mujoco-4)
* [minor] Plugins may register one `IGeomPairConsumer` to observe or replace native geom-pair contacts via `mjCOLLISIONFUNC`; `CanSuppress` is refused when speculative CCD is enabled. Studio closes plugin-handle admission and drains in-flight leases before host teardown (feat/mujoco-4)
* [minor] A browser may hold the Active role, so a headless or remote `mujoco_server` can be operated from the web viewer. Without a visible native window the first browser that gets the UI slot becomes Active; otherwise a browser takes a vacant slot with **Take control**. Only the browser that holds the one UI slot is Active. Another browser can take that slot with **Force control**: the prior holder's UI closes and the stealer becomes Active. The native window can take control from an Active browser, and a browser never takes it from the native window. An Active browser UI gets the SpecEditor, GuiPlugin windows, threads, keyframe index, unload and quit, file drop (`.xml`, `.urdf`, `.mjb`, `.mjz`, `.zip`) and **Save XML** / **Save MJB** as browser downloads. An Active browser can perturb a body by mouse drag under the same Active lease as the native window, and browser state views show the Active viewer's visualization options. Active and Passive browsers capture a **Save Screenshot** of the local 3D canvas in the browser (Ctrl+P or the on-page control); the host never opens zenity or pushes a still. Picture-in-picture, the graphics mode menu, host file dialogs and the host Studio config files stay unavailable to browsers. The listener has no authentication: anyone who can reach the port may take control, so keep the default loopback bind or use an SSH tunnel. Launch arg `web_viewer_allow_active:=false` (parameter `web_viewer.allow_active`, `web_viewer/allow_active` on ROS 1) keeps every browser Passive (feat/mujoco-4)
* [minor] Studio **Reload world** (Simulation menu; Active viewer only, Passive viewers are disabled) re-reads the world MJCF and composes the session's already converted robot into it, then swaps the model in with SpecEditor-style state carry-over (`qpos`, `qvel`, `time`, `ctrl`, `act`). A failed world parse, compose, compile, or state-map check keeps the prior model live and reports the error. The Control API and the ROS `reload_world` service expose the same action (feat/mujoco-4)
* [minor] Studio SpecExplorer and SpecEditor work on description-bundle scenes: the first time either panel is shown, the host rebuilds one shared `mjSpec` from the cached robot and the world file and attaches it without replacing the running model. If the robot cache or world file changed since the model was loaded, no spec is attached and the panel shows why; **Reload world** (or a model reload) composes a fresh model and the next panel opens a fresh spec (feat/mujoco-4)
* [minor] Runtime model attach and detach: attach an MJCF string, MJCF file, or (Python/C++ only) in-process `mjSpec` under a body, frame, or `world`, and detach any body by name, in the Studio host, `MujocoEnv` (`attach_from_string`, `attach_from_path`, `attach_from_spec`, `detach_body`), and ROS services `attach_model` / `detach_body`. Detaching original robot bodies is allowed and can break what depended on them. Size-changing edits carry `qpos`, `qvel`, `ctrl`, `act` by joint/actuator name and keep time; new DOFs start at defaults. Attached content is objects only (no plugins). Eval mode needs the admin hash (feat/mujoco-4)
* [minor] Python `env.model` / `env.data` return as live, write-gated views of Studio's model and data (reads are copies; stores need `lock()` or `batch_edit()`); new `lock()` (hold physics) and `batch_edit()` (stage, then apply together) context managers (feat/mujoco-4)
* [minor] Python `reset()`, `reload()` and `reload_world()` run through the Core Control API; `reload_world()` on a model without a description-bundle session falls back to a stock reload with a warning (feat/mujoco-4)
* [minor] Python `set_rt_factor` accepts values above 1 (faster than real time) and `0.0` (unbound) (feat/mujoco-4)
* [major] The Studio-hosted ROS `mujoco_server` advertises the full simulation service surface (pause, reset, `reload`, shutdown, `set_rt_factor`, initial joint states, loading state, sim info, body/geom/equality-constraint/gravity state, plugin stats) and the `step` action, backed by the Simulation Control API (feat/mujoco-4)
* [minor] New `reload_world` service (`mujoco_ros_msgs/ReloadWorld`), separate from `reload`: an empty `model` runs Reload world; a non-empty `model` is a filesystem world path (not raw MJCF) whose world is recomposed with the cached robot, with optional `set_pose` / `pose` replacing the world's `spawn_frame`. A successful call updates the session so later empty calls reuse the new world and pose (feat/mujoco-4)
* [minor] Studio Control API loads a model string or path and reports operational status; `PluginControlApi` gains `SetRealTimeFactor` / `RealTimeFactor`. Body, geom and equality-constraint getters/setters are on `MiddlewareCore` and reach clients through the ROS services. A successful full-model load ends the Reload world session, so a later empty Reload world does a stock reload of the loaded model (feat/mujoco-4)
* [minor] On the Studio host, `reset`, `shutdown` and `load_initial_joint_states` (`std_srvs/Empty`) cannot carry a refusal: the host logs it (for example an `eval_mode` admin-hash refusal), and the caller sees a normal response on ROS 2 while the call fails on ROS 1. An unknown joint in the initial joint maps fails the call instead of being skipped. The Studio host applies initial joint states only when `load_initial_joint_states` is called, not on load, reset or reload (feat/mujoco-4)
* [major] Headless Studio needs no display server: it uses Vulkan software rendering, and with offscreen cameras off it starts no render backend. Offscreen `mjrf` uses Vulkan with a pre-flight probe (no `DISPLAY`). The visible Graphics Mode menu never offers headless or software modes. ROS Docker images install a Vulkan ICD (`libvulkan1` + `mesa-vulkan-drivers`) (feat/mujoco-4)

### Changed
* [major] **BREAKING:** Replace CMake `OFFSCREEN_BACKEND` (`ANY`/`GLFW`/`EGL`/`OSMESA`/`DISABLE`) with `OFFSCREEN=ON|OFF`. Offscreen cameras always use mjrf (Filament/Vulkan); CPU vs GPU is a runtime device choice (same code path). CI axes are `gui` × `offscreen`; `ci.egl.yaml` is removed; Docker images drop `libosmesa6-dev` (feat/mujoco-4)
* [major] **BREAKING:** Drop ROS 2 Humble and ROS One-on-Jammy as supported CI/Docker platforms. The Studio host builds Filament, which needs GCC >= 13 (Ubuntu 24.04 / Noble, ROS 2 Jazzy, ROS One Noble). Humble and Jammy images and matrix legs are removed (feat/mujoco-4)
* [major] C++ namespaces and include roots move with the code. Core: `mujoco_ros` → `mujoco_nexus`, `mujoco_ros/...` → `mujoco_nexus/...`. ROS flavor: `mujoco_ros` → `mujoco_nexus::ros`, `mujoco_ros/...` → `mujoco_nexus/ros/...`. ROS package names stay `mujoco_ros*` (feat/mujoco-4)
* [major] Pluginlib lookup names move to a `mujoco_nexus_ros_*` prefix (for example `mujoco_nexus_ros/TestPlugin`, `mujoco_nexus_ros_sensors/MujocoRosSensorsPlugin`). ROS package names stay `mujoco_ros*`. Update `MujocoPlugins` YAML `type:` values and any hard-coded pluginlib lookups (feat/mujoco-4)
* [major] Python primary import is now `mujoco_nexus`, with the ROS flavor under `mujoco_nexus.ros` (for example `from mujoco_nexus.ros import MujocoEnv`); plugin entry points use the group `mujoco_nexus.ros.plugins`. `pymujoco_ros` is removed with no compatibility shim (feat/mujoco-4)
* [major] Migration for plugin authors: (1) change includes from `mujoco_ros/...` to `mujoco_nexus/ros/...` (Core headers: `mujoco_nexus/...`); (2) change the namespace `mujoco_ros` to `mujoco_nexus::ros` (Core: `mujoco_nexus`); (3) change the plugin XML `type=` / `base_class_type=` to `mujoco_nexus::ros::...` and the pluginlib lookup `name=` / YAML `type:` to `mujoco_nexus_ros_*` (for example `mujoco_nexus_ros/TestPlugin`); (4) rebuild with `--clean` so stale `install/*/include/mujoco_ros/` trees from earlier builds do not shadow the new headers; (5) update Python imports from `pymujoco_ros` to `mujoco_nexus.ros` (feat/mujoco-4)
* [minor] Converted GLB visuals keep glTF `metallicFactor` / `roughnessFactor` on an MJCF material (Filament PBR path); parts of one GLB split by colour also split by metallic/roughness. A material with a PBR block that omits the factors takes the glTF defaults (metallic 1, roughness 1, fully metallic), so factor-only assets that never authored them no longer render as Phong; primitives with no material leave both unset. The GLB conversion cache is invalidated (feat/mujoco-4)
* [minor] Robot description model cache is keyed on the URDF, SRDF, mesh, and conversion inputs only, so a world MJCF edit no longer forces the robot to be converted again; startup and Reload world compose the cached robot into the world (feat/mujoco-4)
* [minor] Studio SpecEditor compile (**Compile and Reload**) keeps `qpos`, `qvel`, `time`, `ctrl`, and `act` across the new model, re-applies the full last Runtime Options snapshot (a conflicting SpecEditor `<option>` edit loses), and no longer auto-pauses on compile warnings. A compile that changes the joint or actuator counts (`nq`, `nv`, `nu`, `na`) or fails the state-map check (joint type, DOF address, or name; actuator transmission, dynamics type, or name) fails loud and keeps the prior model; use **Reload** for those edits (feat/mujoco-4)
* [major] Passive viewers, native included, can no longer unload the model, quit, change threads, write the keyframe index, open file dialogs, save the Studio config, or single-step while paused; pause, resume and speed stay available (feat/mujoco-4)
* [major] Bump MuJoCo dependency pin to `4.1.0` across CMake, Docker, CI, and docs (feat/mujoco-4)
* [major] Python `MujocoEnv` attaches in-process to a Studio-owned host (`BUILD_PYTHON_BINDINGS=ON` requires Python >= 3.11 / MuJoCo 4.1.0; Studio builds on supported CI legs with pre-seeded Filament) (feat/mujoco-4)
* [minor] Run host offscreen submits with one in-flight render turn (feat/mujoco-4)
* [major] Offscreen cameras render only through the Filament-based `mjrf` backend; the classic `mjr_*` offscreen path is removed. RGB is not bit-identical. Depth stays float32 metres under the classic near/far contract. Segmentation uses upstream `mjDRAW_MODE_SEGMENTATION_BY_ID` (RGB8 lower 24 bits = `r+(g<<8)+(b<<16)`, same packing as classic `mjRND_IDCOLOR` / `use_segid=true`); model object ids come from Studio `ModelRenderables` (geom index + 1, then sites/flexes/skins/tendons/actuators). Plugin/decor geometry may read as background id 0. RGB Phong vs Filament PBR appearance may differ (feat/mujoco-4)
* [minor] Launch `mujoco_threads` / node `num_mj_threads` seeds Studio's engine thread count at server start (overrides Studio ini `nthread`); the Active viewer can still change it later in the UI (feat/mujoco-4)
* [chore] Document Runtime Model Edit Batches, Studio-hosted runtime, Filament feature tiers, and prune/sort `mujoco_ros/test/` (feat/mujoco-4)

### Removed
* [major] Remove the legacy C++ `MujocoEnv` owner and its test-only `mujoco_ros_test_env` library, the `mujoco_ros::mujoco_ros_test_env` imported target, and `mujoco_ros_testing_utils/mujoco_env_fixture.hpp`. Extension and core e2e suites run against the Studio host in-process (`mujoco_ros::mujoco_ros_studio_test_support`). The `render_backpressure_policy` setting no longer has any effect, because only that owner honored it; it is also dropped from `SimParams.cfg` (feat/mujoco-4)
* [major] Remove owner-only Python `MujocoEnv` APIs (`load_*`, `mujoco_ros.viewer.launch*`, `attach_viewer()`, `mujoco_ros.rendering`, `render_backpressure_policy`, `python_reload_service`) and the manual `install_studio_library.sh` / `WITH_STUDIO=OFF` build path (feat/mujoco-4)

### Fixed
* [patch] Honor `cam_config.<camera>.width` / `height` on Studio host offscreen cameras (fallback remains model `offwidth` × `offheight`) so cameras can publish at different resolutions (feat/mujoco-4)
* [patch] ObjectLauncher Launch refreshes the Web model after recompile so Web state slots match the new model size (no `BuildStatePayload: the state does not fit the model` abort) (feat/mujoco-4)
* [patch] ObjectLauncher expiry recompile keeps surviving projectile poses instead of snapping them back to Spec spawn (feat/mujoco-4)
* [patch] A failed Studio recompile keeps the prior model live and does not bump the model generation (feat/mujoco-4)
* [patch] Restore Filament main-view RGB by disabling MSAA subpasses (`disable_subpasses = true`) (feat/mujoco-4)
* [patch] Bound spec element ids (`mjs_getId`) before `mjModel`/`mjData` table indexing, reset `perturb_` state on model load, and keep interactive windows visible on automatic offscreen fallback (feat/mujoco-4)
* [patch] Reject runtime actuator `gaintype`/`biastype` values outside FIXED/AFFINE and NONE/AFFINE, and reject `ctrllimited=1` when `ctrlrange` is not lo < hi (feat/mujoco-4)

<a name="2.2.0"></a>
## [2.2.0] - 2026-11-23

### Added
* [minor] Env-owned sensor hub and typed native sensor streams; Python `plugin.sensors[name].config` / `.data` / `.gt_data` (feat/mujoco-ros-compound-sensors)
* [minor] Compound sensors (`Wrench` / `Twist` / `Accel` / `Pose` / `IMU` / `Odometry`) via `compound_sensors`; claimed parts demoted; optional `update_rate`; role noise as `<compound>.<role>` (feat/mujoco-ros-compound-sensors)
* [minor] `CamProjectionStamped` and `GeomFromToStamped` msgs with native stream coverage (feat/mujoco-ros-compound-sensors)

### Changed
* [patch] Laser publishes through the sensor stream hub on a custom hub (feat/mujoco-ros-compound-sensors)
* [chore] Document compounds, CamProjection, GeomFromTo, native `update_rate`, and subscriber-gated publish in `docs/plugins/sensors.rst` (feat/mujoco-ros-compound-sensors)
* [chore] Call docker workflows with a no-op refresh on PRs so reusable-job skips do not empty the ROS CI matrix (hybrid-devel)

### Fixed
* [patch] Block on pause (`TogglePaused(blocking)` / `pauseBlocking()`) so free-run sensor, laser, and mocap publish counts stay exact (hybrid-devel)

<a name="2.1.0"></a>
## [2.1.0] - 2026-11-05

### Changed
* [patch] Gate `mujoco_ros_control` Jazzy `hardware_interface` APIs behind `RCLCPP_VERSION_GTE(28,0,0)` so Humble keeps `HardwareInfo` call sites and both distros build from one tree.
* [patch] Render RGB and depth in one `mjr_render` / `mjr_readPixels` pass when both planes are demanded, so RGB+D offscreen capture no longer pays for two full render+readback cycles (segmentation stays a separate pass).
* [patch] Publish `/clock` with a stack `rosgraph_msgs::msg::Clock` every physics step and stop gating clock setup/publish on `EnvSettings::use_sim_time` (ROS `use_sim_time` remains for graph consumers), removing a per-step heap allocation on the clock path.
* [minor] Pin MuJoCo 3.3.6 (from 3.3.5) across CMake, Docker, CI, and docs; building against an older MuJoCo is no longer supported.
* [minor] Enable constraint islands by default through the inverted `mjDSBL_ISLAND` disable bit (runtime option `island`), and split the passive disable into `mjDSBL_SPRING` and `mjDSBL_DAMPER` (`passive_disabled` still covers both).
* [minor] Pin MuJoCo 3.17.0 (from 3.3.6) across CMake, Docker, CI, and docs; building against an older MuJoCo is no longer supported.
* [minor] Enable multi-CCD by default through the inverted `mjDSBL_MULTICCD` disable bit (runtime option `multiccd`).
* [patch] Cast all laser rays with one serial `mj_multiRay` call per scan instead of one `mj_ray` per ray. The cast excludes the laser's mount body, and range noise is drawn once per ray from a shared generator.
* [patch] Create the MuJoCo engine threadpool only when `num_mj_threads` is at least 2; the default runs single-threaded without a pool.
* [minor] Route the MuJoCo log handler to the ROS log; a `mju_error` is logged at error level and exits the process. `MujocoEnv` installs that handler on the ROS copy of libmujoco (including in Python sessions). Calls through the pip `mujoco` module keep raising, because that module loads its own libmujoco.
* [minor] `SetBodyInertialProperties` rejects `ipos`/`iquat` edits on `simple` bodies instead of silently applying them.
* [minor] The URDF converter reuses MuJoCo's native mimic equality for URDF `<mimic>` joints (requires MuJoCo 3.13 or newer).
* [minor] Accept the `discrete` integrator (`mjINT_DISCRETE`) in runtime option validation, the ROS 2 `integrator` parameter, the ROS 1 `integrator` enum, and the viewer integrator list.
* [chore] Document the ROS 2 MuJoCo server `use_sim_time=false` + rcl ros-time override workaround in `docs/ros_api/mujoco_server_options/mujoco_server_options.rst` (fix-ros-time-update)
* [chore] Always run the CI push-skip gate on pull requests (emit `skip=false`) so matrix job outputs propagate; Format runs unconditionally with no skip gate. (fix-ros-time-update)

### Removed
* [minor] Remove the unused viewer `apirate` and control-noise sliders.

### Fixed
* [patch] Surface save-XML failures in the ROS log and as a viewer notice.
* [patch] Keep a runtime-set weld `relpose` across `mj_setConst` (mass and inertia edits) on MuJoCo 3.17, which otherwise re-derives it.
* [patch] Runtime option patches write only the flags they model, so model flags such as `autoreset=disable`, or a spring-only or damper-only passive disable, no longer revert to the default.
* [patch] Take the physics lock in `GetEqualityConstraintParameters` / `SetEqualityConstraintParameters` so equality edits no longer race the physics step. Both calls fail when no model is loaded.
* [patch] Read exactly the 7 weld `relpose` values in `GetEqualityConstraintParameters` instead of 10, and stop the debug log from reading past the caller buffer.
* [patch] Resize the offscreen framebuffer when a camera is wider/taller than the model `offwidth`/`offheight` default, so `mjr_readPixels` past the FBO is no longer garbage on the image edge.
* [patch] Render and publish only planes that currently have ROS subscribers (intersected with `stream_type`), so unused RGB/depth/segmentation work is skipped and missing unsubscribed planes no longer spam ERROR logs each step.
* [patch] Push sim time into in-process ROS clocks each step without `/clock` yield-wait (ROS 1 `setNow` + re-assert; ROS 2 ros-time override). `/clock` remains an outbound mirror. Fixes #20. (fix-ros-time-update)
* [patch] Stamp sensors, laser, and ROS 1 control from `data->time` instead of ROS `now()`. (fix-ros-time-update)
* [patch] Exit `mujoco_node` on SIGTERM via the same shutdown path as SIGINT. (fix-ros-time-update)
* [patch] Keep the ROS 2 Step action server on a system clock so per-step ros-time override does not wake the executor. (fix-ros-time-update)

<a name="2.0.0"></a>
## [2.0.0] - 2026-09-24

### Added
* [major] Load robot descriptions from URDF/SRDF bundles into MuJoCo worlds through ROS 1, ROS 2, and Python APIs. URDF-only bundles are supported, with optional world MJCF composition. Python: `MujocoEnv.from_description_topic()` loads from latched ROS topics, mirroring `from_description()`'s file-path API.
* [minor] Resolve relative, file://, and package:// mesh URIs through the MuJoCo VFS without modifying source descriptions. Add ASCII STL OBJ fallback and optional cached conversion.
* [minor] Generate MuJoCo actuators from ros2_control command interfaces, including position, velocity, and torque modes with URDF-derived limits and mimic-joint validation.
* [minor] Convert textured GLB visuals into cached OBJ assets with UV/material handling and fallbacks for missing textures or UVs.
* [minor] Python entry-points can set verbose mode or a specific ROS log level when constructing `MujocoEnv`.
* [major] Typed Runtime Options seam with atomic transactions across ROS 1, ROS 2, and Python (`runtime_options` / `apply_runtime_options`); rejected patches leave effective options unchanged.
* [major] ROS-free shared RenderCore and transport-neutral Frame Boundary for offscreen capture; ROS and Python share one capture path with lease-backed borrowed frames.
* [minor] Generation-safe plugin host; plugin handles are bound to a Plugin Generation and reject use across reload.
* [minor] Configurable `render_backpressure_policy` (`drop` default, opt-in `wait_for_slot`) for bounded frame-slot exhaustion.
* [minor] Architecture and configuration docs for Runtime Options, RenderCore, Plugin Host, and offscreen frame leases.
* [minor] Plugins and Python open an offscreen camera by name, change geom groups and visual flags, and borrow frame leases without subscribing to image topics.
* [major] Python interactive viewer module (`mujoco_ros.viewer`): blocking `launch()` and passive `launch_passive()` with optional auto-sync, generation-checked handles, and deprecated `MujocoEnv.attach_viewer()` mapping.

### Changed
* [major] Simulation control commands now route through SimulationControlState; remove legacy lifecycle/control fields and settings synchronization from EnvSettings (breaking). Use MujocoEnv or Python control APIs.
* [major] SRDF <extended_params> is now the only Extended Params input. Remove standalone XML compatibility, extended_params_path APIs/fields/ROS parameters, and legacy standalone fixtures (breaking).
* [major] Rename built-in Extended Params tags actuator and gravcomp to mujoco_actuator and mujoco_gravcomp; unregistered custom tags now warn and skip instead of entering core parsing (breaking).
* [major] Description launch sources use topics for URDF/SRDF delivery. modelfile is the optional composition world; empty selects the built-in default world.
* [major] Replace `RENDER_BACKEND` with separate `WITH_GUI` (ON|OFF) and `OFFSCREEN_BACKEND` (ANY|EGL|OSMESA|DISABLE); with `WITH_GUI=ON`, `OFFSCREEN_BACKEND=ANY` resolves to a hidden GLFW offscreen context (EGL only on a proven hardware device) and `WITH_GUI=ON` + `OFFSCREEN_BACKEND=OSMESA` fails at configure time (breaking).
* [major] Offscreen RenderCore owns a hidden GLFW window/context on its render thread when `WITH_GUI=ON` and the offscreen backend resolves to GLFW; the visible viewer context is never shared.

> [!IMPORTANT]
> #### Breaking Changes
> * Simulation control no longer uses EnvSettings lifecycle/control fields or settings synchronization. Route control through SimulationControlState / MujocoEnv / Python control APIs.
> * Extended Params accept only SRDF `<extended_params>`. Standalone XML, `extended_params_path` APIs/fields/ROS parameters, and legacy standalone fixtures are removed.
> * Built-in Extended Params tags `actuator` and `gravcomp` are renamed to `mujoco_actuator` and `mujoco_gravcomp`. Unregistered custom tags warn and skip instead of entering core parsing.
> * Description launch sources deliver URDF/SRDF via topics. `modelfile` is the optional composition world; empty selects the built-in default world.
> * CMake `RENDER_BACKEND` is replaced by `WITH_GUI` (ON|OFF) and `OFFSCREEN_BACKEND` (ANY|EGL|OSMESA|DISABLE). `WITH_GUI=ON` with `OFFSCREEN_BACKEND=OSMESA` is rejected at configure time; use `ANY` (hidden GLFW offscreen context) or `EGL`. `WITH_GUI=ON` plus `ANY` needs an X display at runtime unless a hardware EGL device is found.
> * With `WITH_GUI=ON`, `OFFSCREEN_BACKEND=ANY` now selects GLFW offscreen instead of OSMesa/EGL unless a hardware EGL device is detected. That GLFW offscreen path needs `DISPLAY` or Xvfb.

### Fixed
* [patch] Fixed Python viewer rendering on hybrid-GPU systems by preparing the GLFW viewer context before offscreen rendering initializes.
* [patch] Apply the ROS `realtime` factor on every completed model load (`LoadWithModelAndData`), not only during `InitModelFromQueue`, so reloads and non-queue load paths no longer keep a stale speed index.
* [patch] Keep the process EGL display across offscreen backend teardown (do not `eglTerminate`) and skip `glfwTerminate` when a visible GLFW viewer shares the process with an EGL RenderCore, so later EGL initialize/reload does not fail.
* [patch] Fixed equality constraint array services returning strings with embedded null characters when individual requests fail.
* [patch] Fixed ROS 2 runtime parameter sync reapplying stale pause state and causing flaky reset/step action tests.
* [patch] Clear process-wide MuJoCo control/passive callbacks when their owning environment is destroyed, preventing dangling-instance crashes on later loads or steps.
* [patch] Refcount the shared pluginlib ClassLoader so overlapping MujocoEnv lifetimes cannot destroy it while plugins are still loaded (fixes double-free crashes under rapid construct/destroy).
* [patch] Fixed `mujoco_env_test` suite hang: test fixture now uses a bounded SingleThreadedExecutor poll loop with an explicit shutdown flag so constructor exception cleanup cannot deadlock on `join()`.

### Known limitations
* GLB conversion still has unresolved scaling differences across some robot descriptions. Textured visuals are stable for the tested descriptions; cross-description scale normalization remains follow-up work.

<a name="1.0.0"></a>
## [1.0.0] - 2026-06-27

### Added
* Hybrid ROS 1 / ROS 2 package structure with a shared MuJoCo core and ROS-specific adapter layers.
* ROS 2 Humble support for the core server, ROS API, rendering, services/actions, and bundled plugins.
* Shared `mujoco_ros_testing_utils` package for reusable hybrid test fixtures and assets.
* Hybrid sensors, laser, mocap, and control plugin packages with ROS 1 and ROS 2 examples. (thanks to @tenfoldpaper for preliminary ROS 2 control integration work)
* Python bindings for the core `MujocoEnv` wrapper, runtime status structures, plugin stats, viewer attachment, offscreen camera buffers, and Python-owned model/data loading.
* Python plugin bindings for sensors, laser, mocap, and control plugin packages.
* ROS 2 runtime parameter callbacks mirroring ROS 1 dynamic reconfigure names.
* Version reporting with package version, Git description, dirty state, MuJoCo version, and render backend.
* Versioned Sphinx documentation workflow for publishing.

### Fixed
* Unnamed cameras don't cause crashes anymore, instead they are named `unnamed_cam_X` where `X` is a counting variable.
* Fixed segfault when changing settings in the option panel of the GUI (caused by a wrong conditional assignment).
* Fixed deadlock when reloading viewers from outside the viewer (not clicking Ctrl-L but using the ROS service).
* Fixed offcam rendering after reset.
* Occasional startup hiccups with GUI mode where the rendered environment would remain empty have been fixed (race condition with loading on separate threads).
* Fixed ROS 1 devel/install launch-file ambiguity between ROS 1 and ROS 2 launch files.
* Fixed header install layout issues in core and testing utility packages.
* Hardened flaky render, sensor noise, control, and Python binding tests.
* Fixed ROS 2 render/offscreen shutdown races and Python binding shutdown behavior.

### Changed
* Enforced codestyle naming convention for functions (CamelCase) with exception of accessors.
* Updated all active packages to version `1.0.0`.
* Renamed public headers to `.hpp` where practical for hybrid consistency.
* Merged ROS 2 control functionality into the active `mujoco_ros_control` package and retired separate active ROS 2 control packages.
* Clarified control actuator semantics: ROS controllers own commands, matching MuJoCo actuators are used by default, and generalized-force fallback is available through missing actuators or `ignore_actuators`.
* CI now supports reduced `dev/**` branch matrices and manual full matrix / coverage runs.
* Documentation now describes the hybrid release state rather than the early Humble migration state.

Contributors: @DavidPL1

<a name="0.10.0"></a>
## [0.10.0] - 2025-07-13

### Added
* Now it's possible to use MuJoCos intenal threadpool to speed up simulation. The number ob threads can be set with either `mujoco_threads` in the server launchfile or directly with `num_mj_threads` for the server node.
If a number above 1 is used, multithreading is enabled. MuJoCo will then use the threadpool for parallel computations in the engine itself, but also plugins may use the threadpool to dispatch tasks (via (mjTask)[https://mujoco.readthedocs.io/en/3.3.5/APIreference/APItypes.html#mjtask] and (mju_threadPoolEnqueue)[https://mujoco.readthedocs.io/en/3.3.5/APIreference/APIfunctions.html#mju-threadpoolenqueue]).
The default is `min(#available_threads - 1, 4)`.
* Added profiling of plugin load and callback execution times. For each callback an EMA with sensitivity of 1000 steps is computed. In case a plugin has lower frequency than simulation step size, the callback should set `skip_ema_ = true` when skipping computations.
Loading and reset times are reported in the server debug log. All plugin stats can be retrieved by the `get_plugin_stats` service call.
* Added ros laser plugin.
* Added dynamic reconfigure for all MuJoCo settings for fast model testing.

### Fixed
* Added missing call to render callbacks in viewer. While the callbacks were still being run for offscreen rendering, the viewer did not render additional geoms added by plugins.
* *mujoco_ros_control*: fixed sometimes using wrong joint id in default hardware interface (would only be correct, if the joints appear first and in the same order in the compiled MuJoCo model).
* *mujoco_ros_sensors*: now skipping user sensors, as they should be handled in separate, dedicated plugins.
* When loading takes more than 0.25 seconds the simulation is no longer automatically paused.
* Fixed fetching of body quaternion in `get_body_state` service.
* *tests*: PendulumEnvFixture now makes sure `mj_forward` has been run at least once. This ensures the data object is populated with correct initial positions and velocities.
* Re-added services for getting and setting gravity, that somehow vanished.
* Fixed flaky tests that did not consider control callbacks being called in paused mode, too (#40).
* Fixed bug that would not allow breaking out of *as fast as possible* stepping in headless mode without shutting down the simulation.
* Fixed occasional segfault when offscreen context was freed on shutdown.
* Fixed segmented image never being rendered/published.
* Fixed thread synchronization between MujocoEnv and Viewer.
* Fixed copyright notice dates.

### Changed
* Moved `mujoco_ros::Viewer::Clock` definition to `mujoco_ros::Clock` (into common_types.h).
* Increased test coverage of `mujoco_ros_sensors` plugin.
* Split monolithic ros interface tests into more individual tests.
* Added sleeping at least until the next lowerbound GUI refresh when paused to reduce cpu load.
* Removed `no_x` launchparameter in favor of using `no_render`, as offscreen rendering now is also available without X.
* Optimized camera render configurations where RGB, Segmented and Depth streams are active, but only Segmented and Depth are subscribed. Previously, this would result in two separate low-level render calls, now it's done in one.
* Upgraded MuJoCo library version to 3.3.5
* * SceneState was removed in 3.3.3 in favor of using `mjv_copyModel` and `mjv_copyData` which only copy arrays that are needed for visualization. The offscreen rendering pipeline was changed accordingly.

Contributors: @DavidPL1

<a name="0.9.0"></a>
## [0.9.0] - 2024-07-31

### Added
* Mocap plugin to programmatically control mocap bodies.
* Services to alter equality constraints. Note that by MuJoCo's design no new constraints can be added, though.
* The Server node now gives a more verbose error message on failure due to mismatched header and library versions.
* Service to get basic simulation state info (loaded model path, model valid, load counter, loading state, paused, pending manual steps, measured rt factor, and rt factor setting).
* Service to set the real-time factor (applies the closest available factor found in the settings).

### Fixed
* Repaired SIGINT handler callback. `C-c` in the roslaunch terminal now shuts down the MuJoCo ROS node instead of escalating to SIGTERM.
* Added actionlib to the list of mujoco_ros' dependencies.
* Updated CI actions (#33).
* Fixed linking order for mujoco_ros_mocap tests (#33).
* Fixed glx BadAccess error on exit when running with GUI.
* Fixed bug where stepping multiple times to get up to speed with the desired realtime factor would only happen if a viewer was attached.
* Enabling and disabling model flags in the GUI's 'Physics' tab is now applied to the attached environment.

### Changed
* replaced `boost::shared_ptr` with `std::shared_ptr` or `std::unique_ptr` wherever possible (ROS 1 fast intra-process message-passing requires boost::shared_ptr).
* replaced `shared_ptr` with `unique_ptr` wherever possible.
* replaced smart pointer constructor initialization with `make_shared` or `make_unique` wherever possible.
* Updated to MuJoCo library version 3.2.0.
* * VFS now only saves models provided as strings. Model loading and caching might change once the `mjSpec` API is more stable and better documented.
* * Added [jointactuatorfrc](https://mujoco.readthedocs.io/en/2.3.7/XMLreference.html#sensor-jointactuatorfrc) support in `mujoco_ros_sensors`.
* Updated to clang-tidy-14 (default on jammy).
* Added catkin_lint to pre-commit (i.e. format workflow).
* Introduced helper function to validate service call permissions in evaluation mode.

Contributors: @DavidPL1, @acodeodyssey

<a name="0.8.0"></a>
## [0.8.0] - 2023-10-23

### Added
* Manual steps now run as fast as possbile. I.e., if a viewer is connected, stepping is interrupted to render the UI at 30Hz. (This now also applies to running with unbound real-time, which previously was interrupted at 30Hz regardless if any viewer was connected).
* Added GitHub Actions for building docker images, CI, and formatting based on MoveIt's configuration (#30).

### Fixed
* re-added setting realtime settings via ros param or in the mujoco model xml.
* Add missing install of mujoco_ros's `config` and `assets` directories (#28).
* Added missing example config for `mujoco_ros_sensors`.
* Fixed catkin lint errors (#31).
* Resolved clang-tidy warnings.

### Changed
* Reduced sensor noise std in tests to reduce wrongful fails due to too stochasticity.
* Updated toplevel README to be more informative.
* mujoco_ros_control & mujoco_ros_sensors have a Sanitize build type (#31).

> [!IMPORTANT]
> #### Breaking Changes
> * `MujocoPlugin::node_ptr_` now is a NodeHandle instead of a NodeHandlePtr.
> * MujocoPlugin callbacks now use raw pointers to mjModel and mjData instead of shared pointers in their callbacks (mjModel is even const, thus calls to functions like `mj_id2name` that expect a non-const mjModel pointer need a `const_cast<mjModel *>` to not throw compile errors).

Contributors: @DavidPL1, @LeroyR, @rhaschke

<a name="0.7.0"></a>
## [0.7.0] - 2023-08-15

### Added
* Updated to MuJoCo library version 2.3.6.
* Added a `step(num_steps=1, blocking=true)` public function.
* Unit tests for plugin loading and resetting and running callbacks correctly.
* Now automatically building with AVX instructions, if possible.
* CMake tooling borrowed from deepminds MuJoCo repo and https://github.com/osjacky430/ros_pkg_template/.

### Changed
* Moved from static namespace to object oriented application model.
* `get_load_requeststate` service topic changed to `get_load_request_state`.
* Renamed namespaces:
* * `mujoco_ros_sensors` -> `mujoco_ros::sensors`.
* * `mujoco_ros_control` -> `mujoco_ros::control`.
* * `MujocoSim` -> `mujoco_ros`.
* * `MujocoSim::detail` -> moved mostly to private access members, namespace is not necessary anymore.
* * `MujocoSim::jointName2id` -> `mujoco_ros::util::jointName2id`.
* Node launchfile arg changed from `visualize` to `headless` for consistency.
* Moved most contents of `MujocoSim::rendering::VisualStruct` into `mujoco_ros::MujocoEnv::offscreen`.
* Renamed `MujocoSim::rendering::CameraStream` -> `mujoco_ros::rendering::OffscreenCamera`.
* `env_id` members were removed from messages, since env_ids are no longer used.
* Added more compiler warnings (see [CompilerWarnings.cmake](./cmake/CompilerWarnings.cmake)).

Contributors: @DavidPL1

<a name="0.6.0"></a>
## [0.6.0] - 2023-06-30

### Added
* Signal handling to gracefully exit on SIGINT and SIGTERM.
* **docs**: Contribution guideline along with commit template.
* Service call to load initial joint states from parameter server.

### Changed
* Set GUI default to show info overlay and hide UI1.

### Fixed
* Fixed publish rate of camera images (#22).
* Now publishing clock on reload.
* Fixed memory leak caused by missing deallocation of opengl contexts on reload.
* Cameras now publish their first image at timestep 0 instead of waiting for `t = 1/pub_frequency`.

### Refactored
* Deprecated `getEnv`, `getEnvById`, and `unregisterEnv` functions.

Contributors: @DavidPL1, @lbergmann

<a name="0.5.0"></a>
## [0.5.0] - 2023-03-24

### Added
* Reload service call to either reload current model or supply a new model to load.
* Camera parameters are now available via camera info topics.
* Camera frames are now available in the TF trees.

### Changed
* Updated UI functionalities to match simulate version 2.3.3.
* Removed parallel env mode
* Bump MuJoCo required version to 2.3.3

### Fixed
* Stepping action server is now sensitive to preemts caused by reload/reset/shutdown and will inform clients in time instead of just severing the connection.
* Missing roll back of collision functions to default on reload caused calling unloaded code.
* An invalid model will not result in trying to reload indefinitely anymore.

Contributors: @DavidPL1, @fpatzelt

<a name="0.4.0"></a>
## [0.4.0] - 2023-03-16

### Added
* NO_OPTIM and ENABLE_SANITIZER cmake options for valgrind/asan dev build optimization.
* Central launchfile for the server to include from other packages.
* `no_x` parameter to completely disable OpenGL.
* Service calls to set and get gravity.
* Service call to fetch loadrequest state over ROS.
* Option to disable offscreen rendering.
* Made camera stream resolutions configurable.
* Callback to notify plugins of a geom change at runtime.

### Changed
* Use same package version for all packages in mujoco_ros_pkgs, following common versioning conventions.

### Fixed
* Time reset issue caused by delayed ros clock message processing.
* Out of bounds quaternion array access in debug print.
* Make sure env name is not an empty string.
* Memory leaks caused by wrong mjModelPtr and mjDataPtr deallocation.
* Sensor tests.
* Disable x usage in tests.
* Now reusing offscreen buffer glfw window on reset.
* Freeing textures from GPU manually causing an error.
* Stopping simulation on model compilation warning if in headless mode.
* Not setting ctrl signal when loading a keyframe.
* Render callbacks using the wrong scene (#17).

### Refactored
* Updated and improved tests.
* More thorough memory deallocation.

Contributors: @DavidPL1, @fpatzelt

<a name="0.3.1"></a>
## [0.3.1] - 2023-01-17

### Added
* Service call for reset.
* Unit tests for single environment library functions.
* Added support for multi-DoF for initial positions and velocities (#3).
* Added support for supplying a model as rosparam (generated e.g. by urdf2mjcf).
* Ensures compatibility with MuJoCo 2.2.2.
* Adds interprocedural optimization compile policy.
* Service call to get/set bodys with freejoints.
* Service call to set geom properties (mass, friction, size, geom_type).
* Allows using wall time instead of ROS time (set `/use_sim_time` to false).
* Adds additional "unbound" speed mode to run as fast as possbile.
* Adds offscreen rendering RGB, depth, and/or segmentation mask images.
* Added `eval/train` mode settings.
* Added `admin_hash` for permission checks in eval mode.


### Changed
* `SINGLE` and `PARALLEL` mode are distinguished by a mode variable in shared code instead of requiring separate lib function calls.
* Step service call changed to be an action call.
* **cmake**: Renamed mujoco_INCLUDE_DIR -> mujoco_INCLUDE_DIRS.
* Time is set to 0 on reset.
* Adds more general debug info.


### Fixed
* Not counting multiple steps in CPU sync.
* Step counting depending on `num_sim_steps` enabled or disabled.
* Wrong declaration of `publishSimTime`.
* Pose quaternion is now normalized before application to prevent setting invalid quaternions in `SetModelState`.
* catkin_lint / cmake issues.
* Missing package.xml dependencies.
* Set clock publisher queue to 1 (#7).
* Internal ROS time updates (#8).
* Transitive dependency propagation with catkin.
* Avoid publishing /clock twice per cycle.
* Makes sure destructors of plugins and envs are called on shutdown (#12).
* Instantly replacing a rosparam loaded xml.
* `get_geom_properties` service not being advertised (#16).
* Cross-thread ints and bools are now atomic.
* slow_down not being applied.
* Missing test world.


### Performance Improvements
* Improved multi-threading concept for `PARALLEL` mode.


### Refactored
* Init function improvement and cleanup.
* Improved `Get/SetModelState` service:
  - Flags are now used to specify which parts of the state message are used to update the state.
* Mutex usage.
* Rendering functionallity making it much more runtime efficient.

Contributors: @DavidPL1, @rhaschke, @fpatzelt, @lbergmann

<a name="0.3.0"></a>
## [0.3.0] - 2022-06-10

### Added
* Added configurable initial joint velocities.
* `MujocoEnv` uses namespacing coherent with ROS namespaces.
* Added `lastStageCallback` to define behavior for plugins at the very end of a simulation step.

### Fixed
* Moved mjENABLED_ros/mjDISABLED_ros definitions to non-static context (#2).
* Removed `collision_function` typedef (duplicate of `mjfCollision`).

### Removed
* Removed `runContactFilterCbs` since setting a contact filter callback fully overrides default behavior.


Contributors: @DavidPL1, @balandbal

<a name="0.2.0"></a>
## 0.2.0 - 2022-05-30

### Added
* Plugin loading.
* Service call to shutdown.
* Service call to pause/unpause.
* Headless mode and number of steps to run before termination as optional argument.
* Safety wrappers for plugin loading and execution.
* Exporting mujoco_ros as library for external usage.
* Introduced parallel environments.

### Changed
* Now using boost::shared_ptr for mjModel and mjData instances.
* Added licensing information.
* Added build instructions.
* How plugins are retrieved from the parameter server.

### Fixed
* Several bugs related to ROS time publishing.
* Disabled backward stepping (impractical with ROS time).
* Setting initial joint positions.

Contributors: @DavidPL1

[unreleased]: https://github.com/ubi-agni/mujoco_ros_pkgs/compare/1.0.0...HEAD
[1.0.0]: https://github.com/ubi-agni/mujoco_ros_pkgs/compare/0.10.0...1.0.0
[0.10.0]: https://github.com/ubi-agni/mujoco_ros_pkgs/compare/0.9.0...0.10.0
[0.9.0]: https://github.com/ubi-agni/mujoco_ros_pkgs/compare/0.8.0...0.9.0
[0.8.0]: https://github.com/ubi-agni/mujoco_ros_pkgs/compare/0.7.0...0.8.0
[0.7.0]: https://github.com/ubi-agni/mujoco_ros_pkgs/compare/0.6.0...0.7.0
[0.6.0]: https://github.com/ubi-agni/mujoco_ros_pkgs/compare/0.5.0...0.6.0
[0.5.0]: https://github.com/ubi-agni/mujoco_ros_pkgs/compare/0.4.0...0.5.0
[0.4.0]: https://github.com/ubi-agni/mujoco_ros_pkgs/compare/0.3.1...0.4.0
[0.3.1]: https://github.com/ubi-agni/mujoco_ros_pkgs/compare/0.3.0...0.3.1
[0.3.0]: https://github.com/ubi-agni/mujoco_ros_pkgs/compare/0.2.0...0.3.0
[0.2.0]: https://github.com/ubi-agni/mujoco_ros_pkgs/compare/6c8bbe2...0.2.0
