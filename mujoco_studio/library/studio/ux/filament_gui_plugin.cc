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

#include "studio/ux/plugin.h"

#include <mujoco/mjplugin.h>
#include <mujoco/mjrfilament.h>
#include "render/filament/core/imgui_editor.h"

namespace {

// `data` is the mjrfScene the editor edits; App::SwitchGraphicsMode binds it.
void PluginUpdate(mujoco::studio::GuiPlugin *plugin)
{
	if (plugin->data) {
		mujoco::DrawSceneEditor(static_cast<mjrfScene *>(plugin->data));
	}
}

} // namespace

mjPLUGIN_LIB_INIT(filament_gui)
{
	mujoco::studio::GuiPlugin plugin;
	plugin.name   = "Filament";
	plugin.update = [](mujoco::studio::GuiPlugin *self) { PluginUpdate(self); };
	mujoco::studio::RegisterPlugin(plugin);
}
