#include <mujoco_nexus/core_log.hpp>

#include <atomic>
#include <cstdio>
#include <mutex>
#include <utility>

namespace mujoco_nexus {
namespace {

std::mutex g_sink_mutex;
CoreLogSink g_sink;
std::atomic<bool> g_debug_enabled{ false };

const char *LevelName(CoreLogLevel level)
{
	switch (level) {
		case CoreLogLevel::Debug:
			return "DEBUG";
		case CoreLogLevel::Info:
			return "INFO";
		case CoreLogLevel::Warn:
			return "WARN";
	}
	return "UNKNOWN";
}

} // namespace

void SetCoreLogSink(CoreLogSink sink)
{
	std::lock_guard<std::mutex> lock(g_sink_mutex);
	g_sink = std::move(sink);
}

void SetCoreLogDebugEnabled(bool enabled)
{
	g_debug_enabled.store(enabled, std::memory_order_relaxed);
}

bool CoreLogDebugEnabled()
{
	return g_debug_enabled.load(std::memory_order_relaxed);
}

void CoreLog(CoreLogLevel level, const std::string &message)
{
	CoreLogSink sink;
	{
		std::lock_guard<std::mutex> lock(g_sink_mutex);
		sink = g_sink;
	}
	if (sink) {
		sink(level, message);
		return;
	}
	std::fprintf(stderr, "[mujoco_nexus] %s: %s\n", LevelName(level), message.c_str());
}

} // namespace mujoco_nexus
