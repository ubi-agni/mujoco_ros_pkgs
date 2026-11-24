#include <mujoco_ros/plugin_control_api.hpp>

#include <mujoco_ros/middleware/middleware_core.hpp>

namespace mujoco_ros {

SimulationControlSnapshot PluginControlApi::GetControlSnapshot() const
{
	return core_.GetControlSnapshot();
}

bool PluginControlApi::RequestPause(bool paused, const std::string &admin_hash)
{
	return core_.TogglePaused(paused, admin_hash, false);
}

bool PluginControlApi::RequestManualSteps(int num_steps)
{
	return core_.RequestManualSteps(num_steps);
}

void PluginControlApi::RequestReset()
{
	core_.RequestReset();
}

void PluginControlApi::RequestReload()
{
	core_.RequestReload();
}

RuntimeOptionsTransactionResult PluginControlApi::GetRuntimeOptions()
{
	return core_.GetRuntimeOptions();
}

RuntimeOptionsTransactionResult PluginControlApi::ApplyRuntimeOptions(const std::vector<RuntimeOptionInput> &input)
{
	return core_.ApplyRuntimeOptions(input);
}

} // namespace mujoco_ros
