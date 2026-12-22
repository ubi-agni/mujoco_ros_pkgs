#pragma once

#include <mujoco_nexus/description_bundle.hpp>

#include <string>

namespace mujoco_nexus::studio {

/// What Studio loads for a model file a browser uploaded.
struct DroppedModelLoad
{
	/// Studio file to load.
	std::string model_file;
	/// Converted model written for Studio to load; empty when `model_file` is the uploaded file itself. The caller
	/// removes it once Studio no longer needs it.
	std::string temp_file;
};

/**
 * MJCF, MJB and zip uploads load as they are. A URDF is composed the way the startup description is: its SRDF (the
 * `<stem>.srdf` next to it, else the only `.srdf` there) is read, the registered inject handlers run, and the
 * converted robot is composed into the built-in default world with the conversion settings of `options` (its source
 * paths are ignored). Throws std::runtime_error for a URDF that cannot be read, composed or converted, or when
 * several SRDFs sit next to it and none matches its name; nothing falls back to the plain URDF loader.
 */
DroppedModelLoad PrepareDroppedModel(const std::string &model_file, const DescriptionBundle &options);

} // namespace mujoco_nexus::studio
