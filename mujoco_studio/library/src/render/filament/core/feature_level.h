// Copyright 2025 DeepMind Technologies Limited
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
// Changed by us (David P. Leins): MUJOCO_FILAMENT_FEATURE_LEVEL env parsing.

#ifndef MUJOCO_SRC_RENDER_FILAMENT_CORE_FEATURE_LEVEL_H_
#define MUJOCO_SRC_RENDER_FILAMENT_CORE_FEATURE_LEVEL_H_

#include <stdexcept>
#include <string>

namespace mujoco {

// Parses MUJOCO_FILAMENT_FEATURE_LEVEL into a Filament FeatureLevel ordinal.
// Unset/empty defaults to 3 (FEATURE_LEVEL_3): Filament clamps the request to
// the backend maximum, so requesting max is the safe default. "0" is the lowest
// compatibility tier (FEATURE_LEVEL_0), not "disable Filament". Exact single
// digits "0"–"3" only; anything else fails loudly.
inline int ParseFilamentFeatureLevelEnv(const char *value)
{
	if (value == nullptr || value[0] == '\0') {
		return 3;
	}
	if (value[1] == '\0') {
		switch (value[0]) {
			case '0':
				return 0;
			case '1':
				return 1;
			case '2':
				return 2;
			case '3':
				return 3;
			default:
				break;
		}
	}
	throw std::invalid_argument("MUJOCO_FILAMENT_FEATURE_LEVEL invalid value '" + std::string(value) +
	                            "'; expected unset/empty or 0|1|2|3");
}

} // namespace mujoco

#endif // MUJOCO_SRC_RENDER_FILAMENT_CORE_FEATURE_LEVEL_H_
