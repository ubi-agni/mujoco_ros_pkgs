#include <mujoco_nexus/plugin_control_api.hpp>

#include <mujoco_nexus/middleware/middleware_core.hpp>

namespace mujoco_nexus {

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

bool PluginControlApi::RequestReset()
{
	return core_.RequestReset();
}

bool PluginControlApi::RequestReload()
{
	return core_.RequestReload();
}

bool PluginControlApi::RequestReloadWorld()
{
	return core_.RequestReloadWorld();
}

bool PluginControlApi::RequestShutdown(const std::string &admin_hash)
{
	return core_.RequestShutdown(admin_hash);
}

void PluginControlApi::SetRealTimeFactor(double factor)
{
	core_.SetRealTimeFactor(factor);
}

double PluginControlApi::RealTimeFactor() const
{
	return core_.RealTimeFactor();
}

RuntimeOptionsTransactionResult PluginControlApi::GetRuntimeOptions()
{
	return core_.GetRuntimeOptions();
}

RuntimeOptionsTransactionResult PluginControlApi::ApplyRuntimeOptions(const std::vector<RuntimeOptionInput> &input)
{
	return core_.ApplyRuntimeOptions(input);
}

} // namespace mujoco_nexus
