#pragma once

/// The ROS services the Studio host serves, one entry per service, for both ROS flavors.
///
/// X(msg_package, Type, "name", ServiceBodies method): ROS 1 spells the type `package::Type`, ROS 2
/// `package::srv::Type`, and each flavor's `StudioServices` expands the table once with its own registration.
/// The DDS drift test reads this file to prove the IDL serves the same services, so keep one entry per line.
/// The Step action is not listed: its goal lifecycle differs per flavor.
#define MJR_STUDIO_SERVICES(X)                                                                           \
	X(mujoco_ros_msgs, AttachModel, "attach_model", Attach)                                               \
	X(mujoco_ros_msgs, DetachBody, "detach_body", Detach)                                                 \
	X(mujoco_ros_msgs, SetPause, "set_pause", SetPause)                                                   \
	X(std_srvs, Empty, "reset", Reset)                                                                    \
	X(std_srvs, Empty, "shutdown", Shutdown)                                                              \
	X(mujoco_ros_msgs, Reload, "reload", Reload)                                                          \
	X(mujoco_ros_msgs, ReloadWorld, "reload_world", ReloadWorld)                                          \
	X(mujoco_ros_msgs, SetFloat, "set_rt_factor", SetRtFactor)                                            \
	X(std_srvs, Empty, "load_initial_joint_states", LoadInitialJointStates)                               \
	X(mujoco_ros_msgs, SetGravity, "set_gravity", SetGravity)                                             \
	X(mujoco_ros_msgs, GetGravity, "get_gravity", GetGravity)                                             \
	X(mujoco_ros_msgs, SetBodyState, "set_body_state", SetBodyState)                                      \
	X(mujoco_ros_msgs, GetBodyState, "get_body_state", GetBodyState)                                      \
	X(mujoco_ros_msgs, SetGeomProperties, "set_geom_properties", SetGeomProperties)                       \
	X(mujoco_ros_msgs, GetGeomProperties, "get_geom_properties", GetGeomProperties)                       \
	X(mujoco_ros_msgs, SetEqualityConstraintParameters, "set_eq_constraint_parameters", SetEqConstraints) \
	X(mujoco_ros_msgs, GetEqualityConstraintParameters, "get_eq_constraint_parameters", GetEqConstraints) \
	X(mujoco_ros_msgs, GetSimInfo, "get_sim_info", GetSimInfo)                                            \
	X(mujoco_ros_msgs, GetStateUint, "get_loading_request_state", GetLoadingState)                        \
	X(mujoco_ros_msgs, GetPluginStats, "get_plugin_stats", GetPluginStats)
