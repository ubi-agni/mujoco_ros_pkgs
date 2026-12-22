#pragma once

#include <mujoco/mujoco.h>
#include <mujoco_nexus/middleware/i_time_publisher.hpp>

#include <optional>

namespace mujoco_nexus::middleware {

/**
 * Keeps the published sim time (/clock) consistent with the sim time policy on a host whose simulation state can
 * change outside a step: in-place reset, model reload, history scrub or step back.
 *
 * Rewind disabled: the published time never decreases. A reload continues from the last published time and a
 * restored state is moved forward to max(last published + timestep, restored time).
 * Rewind enabled: the published time follows the state (T1). A reload starts again at the new model's initial time
 * and a restored state publishes its own time, which may be earlier.
 * A reset keeps the time in both modes.
 *
 * Sets mjData::time where the policy overrides the state's time, so plugins stamp with the published time.
 * Not thread-safe: call with the physics lock held.
 */
class SimTimePolicy
{
public:
	SimTimePolicy(bool rewind, ITimePublisher &publisher);

	/// A model's data is ready, before its first step: the initial load and every reload.
	void OnModelBound(mjData &data);
	/// The host reset the state in place.
	void OnReset(mjData &data);
	/// Before every step and on every update while paused: catches state restored outside a step.
	void OnUpdate(const mjModel &model, mjData &data);
	/// Inside a step, before plugins compute on the state. Returns true when MuJoCo reset the state inside the step
	/// (automatic reset after divergence), which the policy handles like OnReset.
	bool OnInStep(mjData &data);
	/// A step finished; publishes its time. Returns true when MuJoCo reset the state inside the step and no
	/// OnInStep call caught it.
	bool OnStep(mjData &data);

private:
	void Publish(mjtNum time);

	bool rewind_;
	ITimePublisher &publisher_;
	/// Last published time; unset until the first model is bound.
	std::optional<mjtNum> time_;
};

} // namespace mujoco_nexus::middleware
