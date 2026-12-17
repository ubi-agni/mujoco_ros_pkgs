#pragma once

#include <functional>
#include <string>

namespace mujoco_nexus {

enum class CoreLogLevel
{
	Debug,
	Info,
	Warn,
};

using CoreLogSink = std::function<void(CoreLogLevel level, const std::string &message)>;

/// Routes Middleware Core and Robot Description Converter log lines to `sink`. An empty sink restores the
/// stderr default. The sink runs on whichever thread logs, so it must be thread-safe and must not call
/// SetCoreLogSink.
void SetCoreLogSink(CoreLogSink sink);

/// Debug lines are only formatted and delivered while enabled. Off by default.
void SetCoreLogDebugEnabled(bool enabled);
bool CoreLogDebugEnabled();

void CoreLog(CoreLogLevel level, const std::string &message);

} // namespace mujoco_nexus
