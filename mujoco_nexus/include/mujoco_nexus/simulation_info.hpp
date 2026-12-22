#pragma once

#include <string>

namespace mujoco_nexus {

/// What only the host knows about its model: where it came from, how often one was installed and how fast physics
/// really ran.
struct HostLoadInfo
{
	/// Path of the last model the host loaded from a file; empty for an MJCF string or before the first load.
	std::string model_path;
	/// Models installed by a load, reload or reload world; recompiles and attach/detach do not count.
	int load_count = 0;
	/// Measured speed as a multiple of real time over the host's last window; 0 until the host has measured one.
	double measured_real_time_factor = 0.0;
};

/// A snapshot of the simulation for clients that poll it (the get_sim_info service).
struct SimulationInfo
{
	std::string model_path;
	/// A model is bound and operational.
	bool model_valid = false;
	int load_count   = 0;
	/// 0 ready, 1 loading, >= 2 issued; see OperationalStatusDescription.
	int loading_state = 0;
	std::string loading_description;
	bool paused           = true;
	int pending_sim_steps = 0;
	/// Multiple of real time: measured, and as set (0 = unbound).
	float rt_measured = 0.0f;
	float rt_setting  = 0.0f;
};

/// The wording clients know from the legacy server for the operational status values.
inline const char *OperationalStatusDescription(int status)
{
	switch (status) {
		case 0:
			return "Simulation is ready";
		case 1:
			return "Loading in progress";
		default:
			return "Loading issued";
	}
}

} // namespace mujoco_nexus
