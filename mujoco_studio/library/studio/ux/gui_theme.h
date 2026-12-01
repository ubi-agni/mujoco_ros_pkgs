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
// Changed by us (David P. Leins): GuiTheme moved here from theme.h, so per-viewer UI state needs no ImGui.

#ifndef MUJOCO_STUDIO_UX_GUI_THEME_H_
#define MUJOCO_STUDIO_UX_GUI_THEME_H_

namespace mujoco::studio {

// Standard default UX themes for MuJoCo applications.
enum class GuiTheme
{
	kLight,
	kDark,
	kClassic,
};

} // namespace mujoco::studio

#endif // MUJOCO_STUDIO_UX_GUI_THEME_H_
