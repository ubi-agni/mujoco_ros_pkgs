#pragma once

#include <mujoco_nexus/core_log.hpp>

#include <sstream>

// Names stay distinct from mujoco_nexus/ros/logging.hpp so a translation unit can include both without one set silently
// redefining the other.
#define MJR_NEXUS_LOG_STREAM(level, args)                         \
	do {                                                           \
		std::ostringstream mjr_nexus_log_stream;                    \
		mjr_nexus_log_stream << args;                               \
		::mujoco_nexus::CoreLog(level, mjr_nexus_log_stream.str()); \
	} while (false)
#define MJR_NEXUS_INFO_STREAM(args) MJR_NEXUS_LOG_STREAM(::mujoco_nexus::CoreLogLevel::Info, args)
#define MJR_NEXUS_WARN_STREAM(args) MJR_NEXUS_LOG_STREAM(::mujoco_nexus::CoreLogLevel::Warn, args)
#define MJR_NEXUS_DEBUG_STREAM(args)                                      \
	do {                                                                   \
		if (::mujoco_nexus::CoreLogDebugEnabled()) {                        \
			MJR_NEXUS_LOG_STREAM(::mujoco_nexus::CoreLogLevel::Debug, args); \
		}                                                                   \
	} while (false)
