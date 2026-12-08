#pragma once

#include <mujoco_ros/runtime_options.hpp>
#include <mujoco_ros/simulation_control_state.hpp>

#include <string>
#include <vector>

namespace mujoco_ros {

namespace middleware {
class MiddlewareCore;
} // namespace middleware

/**
 * The Simulation Control API and Runtime Options as plugins see them. Only requests that never wait for their effect,
 * so every call is safe from inside a plugin callback on the physics thread, and none throws for a request the host
 * does not support. Pause and steps are taken up by the physics loop after the current step. Runtime Options reads
 * and writes run under the physics lock, inline when the caller already is a physics callback, and follow the Loading
 * Window rules.
 *
 * RequestReset(), RequestReload() and RequestReloadWorld() are the exception on the Studio host: they wait for the
 * physics thread, so from inside a physics callback they log an error and return false without queuing anything.
 *
 * Plugin Host lifecycle and dispatch (rebind, quiesce, attach, dispatch, plugin access) are not reachable from here.
 */
class PluginControlApi
{
public:
	explicit PluginControlApi(middleware::MiddlewareCore &core) : core_(core) {}

	PluginControlApi(const PluginControlApi &)            = delete;
	PluginControlApi &operator=(const PluginControlApi &) = delete;

	SimulationControlSnapshot GetControlSnapshot() const;
	/// Pausing requires the admin hash; false when it is rejected.
	bool RequestPause(bool paused, const std::string &admin_hash = std::string());
	/// Steps a paused simulation `num_steps` times; false when the request is not admitted.
	bool RequestManualSteps(int num_steps);
	/// Queues a reset; false when the host rejects it (always on the Studio host, see above).
	bool RequestReset();
	/// Queues a model reload; false when the host rejects it (always on the Studio host, see above).
	bool RequestReload();
	/// Reloads the world file of a Studio description-bundle session, keeping robot and dynamics. Composes on the
	/// calling thread and waits for the host to install it, so unlike the other requests it must not be called from a
	/// physics callback (refused with false). False when the host has no such session, the world cannot be composed
	/// or the install is refused (the prior model stays).
	bool RequestReloadWorld();
	/// Requires the admin hash like pausing; false when it is rejected.
	bool RequestShutdown(const std::string &admin_hash = std::string());

	RuntimeOptionsTransactionResult GetRuntimeOptions();
	RuntimeOptionsTransactionResult ApplyRuntimeOptions(const std::vector<RuntimeOptionInput> &input);

private:
	middleware::MiddlewareCore &core_;
};

} // namespace mujoco_ros
