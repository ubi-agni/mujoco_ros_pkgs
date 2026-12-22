// Copyright 2026 DeepMind Technologies Limited
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// Changed by us (David P. Leins): pause, single-step, speed, reset, reload and model load port for embedders.

#include "studio/sim/sim_control.h"

#include <cmath>
#include <string>
#include <utility>

#include <mujoco/mujoco.h>
#include "studio/sim/step_control.h"
#include "studio/ux/gui.h"

namespace mujoco::studio {

SimControl::SimControl(StepControl *step_control, int *speed_index)
    : step_control_(step_control), speed_index_(speed_index)
{
}

StepControl::PauseState SimControl::GetPauseState() const
{
	return step_control_->GetPauseState();
}

void SimControl::SetPauseState(StepControl::PauseState state)
{
	step_control_->SetPauseState(state);
}

void SimControl::RequestSingleStep()
{
	step_control_->RequestSingleStep();
}

void SimControl::SetHooks(Hooks hooks)
{
	hooks_ = std::move(hooks);
}

void SimControl::RequestReset()
{
	if (!hooks_.reset) {
		mju_error("SimControl::RequestReset: the App installed no reset hook");
	}
	hooks_.reset();
}

void SimControl::RequestReload(std::function<void(std::string)> done)
{
	if (!hooks_.reload) {
		done("the App installed no reload hook");
		return;
	}
	hooks_.reload(std::move(done));
}

void SimControl::RequestLoad(ModelSource source, std::function<void(std::string)> done)
{
	if (!hooks_.load) {
		done("the App installed no load hook");
		return;
	}
	if (source.path.empty() == source.xml.empty()) {
		done("a model load needs exactly one of a path or MJCF text");
		return;
	}
	hooks_.load(std::move(source), std::move(done));
}

float SimControl::GetSpeed() const
{
	return step_control_->GetSpeed();
}

float SimControl::GetSpeedMeasured() const
{
	return step_control_->GetSpeedMeasured();
}

void SimControl::SetSpeed(float speed)
{
	if (!(speed > 0)) {
		mju_error("SimControl::SetSpeed: speed must be > 0, got %g", speed);
	}
	if (std::isinf(speed)) {
		for (int i = 0; i < static_cast<int>(kPercentRealTime.size()); ++i) {
			if (std::isinf(std::stof(kPercentRealTime[i]))) {
				SetSpeedIndex(step_control_, *speed_index_, i);
				return;
			}
		}
	}
	// The finite presets are log-spaced, so compare in log space (skip Inf).
	int nearest        = 0;
	float nearest_dist = INFINITY;
	for (int i = 0; i < static_cast<int>(kPercentRealTime.size()); ++i) {
		const float preset = std::stof(kPercentRealTime[i]);
		if (std::isinf(preset)) {
			continue;
		}
		const float dist = std::abs(std::log(preset / speed));
		if (dist < nearest_dist) {
			nearest      = i;
			nearest_dist = dist;
		}
	}
	SetSpeedIndex(step_control_, *speed_index_, nearest);
}

void SimControl::SetExactSpeed(float speed)
{
	step_control_->SetSpeed(speed);
	const float applied = step_control_->GetSpeed();
	for (int i = 0; i < static_cast<int>(kPercentRealTime.size()); ++i) {
		const float preset = std::stof(kPercentRealTime[i]);
		if (std::isinf(applied) ? std::isinf(preset) : preset == applied) {
			*speed_index_ = i;
			return;
		}
	}
}

} // namespace mujoco::studio
