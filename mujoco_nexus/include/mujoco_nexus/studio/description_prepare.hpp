#pragma once

#include <mujoco_nexus/description_bundle.hpp>
#include <mujoco_nexus/studio/initial_load.hpp>

#include <optional>
#include <string>

namespace mujoco_nexus::studio {

/// Description contents already read from their source (file or topic).
struct ResolvedDescriptionTexts
{
	std::string urdf_text;
	std::optional<std::string> srdf_text; // nullopt if no SRDF
	/// Directory relative mesh paths resolve against; the temp copies are written here. Empty selects the system
	/// temp directory, which only suits descriptions without relative mesh paths.
	std::string base_dir;
};

/**
 * Runs the registered URDF/SRDF inject handlers on `texts`, writes the result to temp files, then converts and
 * composes into `modelfile` (or the built-in default_world when empty). The temp description files are removed
 * before returning. Only the bundle's conversion options are read; its source paths are ignored.
 * Inject, conversion and compose failures throw; no temp model is produced in that case. The result carries the
 * world reload session (`modelfile` plus the robot cache entry) the conversion produced.
 */
InitialLoad ConvertResolvedDescription(const std::string &modelfile, const ResolvedDescriptionTexts &texts,
                                       const DescriptionBundle &options_without_paths);

} // namespace mujoco_nexus::studio
