#pragma once

#include <mujoco_ros/description_bundle.hpp>
#include <mujoco_ros/middleware/i_config_source.hpp>
#include <mujoco_ros/middleware/i_time_publisher.hpp>

#include <optional>
#include <string>

namespace mujoco_ros::studio {

struct StudioServerOptions
{
	/// Studio graphics mode; empty selects Studio's default.
	std::string gfx_mode;
	/// Initial load inputs, resolved by ResolveInitialLoad.
	std::string modelfile;
	std::optional<DescriptionBundle> bundle;
	/// Pause state applied before Studio's first step; unset keeps Studio's own choice.
	std::optional<bool> start_paused;
	bool eval_mode = false;
	std::string admin_hash;
	/// Flavor ports; both must outlive the call.
	middleware::IConfigSource *config_source   = nullptr;
	middleware::ITimePublisher *time_publisher = nullptr;
	/// Prefix of the server's own log lines.
	std::string log_prefix = "[mujoco_server]";
};

/**
 * Runs a Simulation Server: Studio owns model, data and stepping, and the Simulation Middleware Core is attached
 * through the Studio adapter. Blocks until Studio quits (window closed, SIGINT or SIGTERM).
 *
 * Prints "<log_prefix> ready" once the initial model is loaded. A paused start also publishes sim time 0 then.
 * Returns non-zero, without "ready", when the initial load fails; nothing falls back to an empty scene.
 */
int RunStudioServer(const StudioServerOptions &options);

} // namespace mujoco_ros::studio
