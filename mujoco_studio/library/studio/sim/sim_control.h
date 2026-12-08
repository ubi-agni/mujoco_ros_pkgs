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
// Changed by us (David P. Leins): pause, single-step and speed port for embedders.

#ifndef MUJOCO_STUDIO_SIM_SIM_CONTROL_H_
#define MUJOCO_STUDIO_SIM_SIM_CONTROL_H_

#include "studio/sim/step_control.h"

namespace mujoco::studio {

// Pause, speed, and single-step controls of a running App. Reads and writes
// the same state the Studio GUI shows and edits, so both stay in sync.
//
// Not thread-safe: call only while the App holds its physics lock, i.e. from
// ModelPlugin callbacks.
class SimControl
{
public:
	SimControl(StepControl *step_control, int *speed_index);

	StepControl::PauseState GetPauseState() const;
	void SetPauseState(StepControl::PauseState state);

	// If paused, performs a single step on the next physics update.
	void RequestSingleStep();

	// Desired simulation speed as a percentage of real time.
	float GetSpeed() const;

	// Snaps `speed` (percent of real time, > 0) to the nearest speed offered by
	// the GUI, so the GUI always shows the effective speed.
	void SetSpeed(float speed);

	// Sets `speed` (percent of real time, may exceed 100 or be infinity for unbound) without snapping to a GUI
	// preset. The GUI index follows only when `speed` is exactly a preset.
	void SetExactSpeed(float speed);

private:
	StepControl *step_control_;
	int *speed_index_;
};

} // namespace mujoco::studio

#endif // MUJOCO_STUDIO_SIM_SIM_CONTROL_H_
