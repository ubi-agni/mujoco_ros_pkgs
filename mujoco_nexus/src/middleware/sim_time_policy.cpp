#include <mujoco_nexus/middleware/sim_time_policy.hpp>

#include <algorithm>

namespace mujoco_nexus::middleware {

SimTimePolicy::SimTimePolicy(bool rewind, ITimePublisher &publisher) : rewind_(rewind), publisher_(publisher) {}

void SimTimePolicy::OnModelBound(mjData &data)
{
	// The initial model's time is announced by its first step or by the host's paused start.
	if (!time_) {
		time_ = data.time;
	} else if (rewind_) {
		Publish(data.time);
	} else {
		data.time = *time_;
	}
}

void SimTimePolicy::OnReset(mjData &data)
{
	if (time_) {
		data.time = *time_;
	}
}

void SimTimePolicy::OnUpdate(const mjModel &model, mjData &data)
{
	if (!time_ || data.time == *time_) {
		return;
	}
	if (!rewind_) {
		data.time = std::max(*time_ + model.opt.timestep, data.time);
	}
	Publish(data.time);
}

bool SimTimePolicy::OnInStep(mjData &data)
{
	// OnUpdate ran before the step, so a step only goes back in time when MuJoCo reset the state inside it.
	const bool reset = time_ && data.time < *time_;
	if (reset) {
		OnReset(data);
	}
	return reset;
}

bool SimTimePolicy::OnStep(mjData &data)
{
	const bool reset = OnInStep(data);
	Publish(data.time);
	return reset;
}

void SimTimePolicy::Publish(mjtNum time)
{
	time_ = time;
	publisher_.PublishSimTime(time);
}

} // namespace mujoco_nexus::middleware
