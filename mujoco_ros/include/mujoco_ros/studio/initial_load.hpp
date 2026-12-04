#pragma once

#include <mujoco_ros/description_bundle.hpp>

#include <optional>
#include <string>

namespace mujoco_ros::studio {

/// What Studio loads at startup.
struct InitialLoad
{
	/// Studio file to load; empty selects the explicit empty scene.
	std::string model_file;
	/// Converted description written for Studio to load; the caller removes it once Studio has loaded it.
	std::string temp_file;
};

/**
 * Ordered startup load policy:
 *  1. Description bundle: convert and compose into `modelfile` (or the built-in default_world when empty).
 *  2. Else a non-empty `modelfile` is loaded by Studio.
 *  3. Else an explicit empty scene; default_world is never implied without a bundle.
 * Conversion, compose and world parse failures throw std::runtime_error; nothing falls back to an empty scene.
 * Only file sources are supported (topic sources need a middleware flavor): the files are read, then handed to
 * ConvertResolvedDescription, so registered inject handlers run on them before conversion.
 */
InitialLoad ResolveInitialLoad(const std::string &modelfile, const std::optional<DescriptionBundle> &bundle);

} // namespace mujoco_ros::studio
