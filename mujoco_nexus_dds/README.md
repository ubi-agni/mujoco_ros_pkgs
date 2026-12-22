# mujoco_nexus_dds

Check | Status
----- | ----:
Build and tests (`dds` job of CI ROS 2, FastDDS built into the CI image) | [![CI ROS 2](https://github.com/ubi-agni/mujoco_ros_pkgs/actions/workflows/ci.ros2.yaml/badge.svg?branch=hybrid-devel)](https://github.com/ubi-agni/mujoco_ros_pkgs/actions/workflows/ci.ros2.yaml?query=branch%3Ahybrid-devel) |

The FastDDS flavor of the Simulation Server. `mujoco_nexus_dds_server` runs
the Studio host from `mujoco_nexus` and serves the Control API over plain
FastDDS 3 request/reply topics, with no ROS in the process. Each request runs
through the same flavor-neutral bodies the ROS services use, so pause, step,
reset, reload, the body, geom and constraint edits, attach/detach and the
Runtime Options behave the same on both flavors.

Not served over DDS: sensors, cameras, `ros2_control` and pluginlib plugins.

The types come from `mujoco_nexus_dds_msgs` (hand-written IDL, generated with
`fastddsgen`).

## Build

The package is opt-in. Without `BUILD_FASTDDS=ON` it builds nothing, so a ROS
workspace that finds it is unaffected. Build it in a ROS-free overlay on top of
`mujoco_nexus`, with the plain FastDDS 3.6.2 install first on
`CMAKE_PREFIX_PATH`:

```bash
export CMAKE_PREFIX_PATH=<fastdds-3.6.2>:$CMAKE_PREFIX_PATH
ndev build --packages-up-to mujoco_nexus_dds --cmake-args -DBUILD_FASTDDS=ON
```

> **Do not put `<fastdds-3.6.2>/lib` on `LD_LIBRARY_PATH`.**
> The DDS binaries find it through RPATH.
> On `LD_LIBRARY_PATH` it shadows ROS 2's FastRTPS, so every ROS 2 test in the same shell
> (e.g. `studio_server_embed_test`) throws in `rclcpp::init` and the next one hangs until the ctest timeout.

The binaries never load ROS FastRTPS or `rmw_fastrtps`: the two FastDDS builds
cannot share a process. A test (`DdsTargetDoesNotLinkRmwFastrtps`) guards this.

## Run

```bash
mujoco_nexus_dds_server --headless --domain_id=0 --sim_name=mujoco_server <model.xml>
```

- `--domain_id` (default `0`) and `--namespace` (default `mujoco/<sim_name>/`)
  place the topics. ROS 2 mangles its own topic names, so the two do not
  collide on one domain; a non-zero domain is still the safer choice in a lab
  that runs several stacks.
- The simulation starts paused unless `--unpause` is given.
- `--eval_mode --admin-hash <hash>` makes every mutating request check the
  request's `admin_hash`.
- Sim time is published on `<namespace>clock` (best effort, latest only).

Run `mujoco_nexus_dds_server --help` for the full list.

## Topics

Every service `<svc>` uses `<namespace><svc>/Request` and
`<namespace><svc>/Reply` (reliable, volatile, keep last 10). Each request
starts with a `RequestHeader`: a 16-byte `requester_id`, random per client,
and a `sequence_number` the client increments. The server copies the header
into the reply and answers every request it receives. All clients share one
reply topic, so a client reads it through a content filter on its own
`requester_id`. The filter only saves bandwidth: the client must still check
both the `requester_id` and the `sequence_number` of every reply it takes.

Services: `set_pause`, `reset`, `shutdown`, `reload`, `reload_world`,
`set_rt_factor`, `load_initial_joint_states`, `set_gravity`, `get_gravity`,
`set_body_state`, `get_body_state`, `set_geom_properties`,
`get_geom_properties`, `set_eq_constraint_parameters`,
`get_eq_constraint_parameters`, `get_sim_info`, `get_loading_request_state`,
`get_plugin_stats`, `get_runtime_options`, `apply_runtime_options`,
`attach_model`, `detach_body`, and the step action below.

Differences from the ROS services:

- `shutdown` and `reset` carry an `admin_hash`. In eval mode a wrong or empty
  hash is refused; outside eval mode an empty hash is fine.
- `set_pause` checks the hash only when pausing, as on ROS.
- `get_runtime_options` needs no hash. `apply_runtime_options` takes one patch
  and applies all of it or none of it; the reply names the rejected field.
- Poses and twists are world frame and quaternions are `x y z w`, as the ROS
  services take them.

## Step action

DDS has no actions, so the ROS `step` action is three services and a topic:

- `step/goal` takes a client-chosen 16-byte `goal_id` and `num_steps`. It is
  accepted only while the simulation is paused and no other goal runs.
- `step/feedback` (topic, keyed by `goal_id`, reliable, keep last 32) reports
  the steps left.
- `step/result` answers once the goal has ended: `success`, `steps_left` and a
  `status_message`. Ask for it right after the goal is accepted, with a
  timeout that covers the steps, or after the last feedback.
- `step/cancel` ends a running goal; `canceled` is false for a goal that has
  already ended or is unknown.

Cancel, unpause, reset, reload and shutdown preempt a goal, as on ROS: its
result then has `success = false` and the steps that were left. The goal runs
on a thread of its own, so the other services stay responsive while it steps.

## Timeouts: do not retry mutating requests blindly

The server answers every request it receives, but a client can still time out:
the reply was lost, the server was busy, or it went away. A timeout does not
tell you whether the request was applied. None of the requests are idempotent.
A repeated `reset`, `reload`, `step/goal`, `attach_model` or body edit can act
twice and move the robot again.

After a timeout on a mutating request:

1. Do not send it again.
2. Re-query the state (`get_sim_info`, `get_body_state`,
   `get_runtime_options`, ...) and decide from what you read.
3. Send a new request only if the state shows the first one did not apply.

Queries (`get_*`) are safe to repeat. Watch the reply writer's liveliness
(lease 3 s) to tell a dead server from a slow one.

## Standalone client

`mujoco_nexus_dds_client` is a small client that links only plain FastDDS and
the generated types, with no ROS and no `mujoco_nexus`. It shows what a
third-party program needs, and the interop test (`InteropClientGetSimInfo`)
runs it against a live server:

```bash
mujoco_nexus_dds_client --domain_id=0 --sim_name=mujoco_server --timeout_s=2 get_sim_info
```

It prints the sim info one field per line. The exit status is `0` on a reply,
`1` when no server answered in time and `2` on a usage error.

## Security

There is no DDS Security. `admin_hash` is the only access control, so run the
server on a trusted network only.
