#pragma once

#include <mujoco_ros/description_bundle.hpp>

#include <functional>
#include <optional>
#include <string>

namespace mujoco_ros::studio {

/// What Reload world needs to rebuild the model without reconverting the robot.
struct WorldReloadSession
{
	/// Re-parses the session's world file (empty: the built-in default_world), composes the robot as it was
	/// converted at startup (after description inject, not a fresh source fetch) into it, compiles, and returns the
	/// path of a new temp .mjb that the caller removes. Throws std::runtime_error on any world, compose or compile
	/// failure; nothing else is touched.
	std::function<std::string()> compose_world;
};

/// What Studio loads at startup.
struct InitialLoad
{
	/// Studio file to load; empty selects the explicit empty scene.
	std::string model_file;
	/// Converted description written for Studio to load; the caller removes it once Studio has loaded it.
	std::string temp_file;
	/// Set when a description bundle was converted and its robot cache entry is usable; unset otherwise (no
	/// description, or a cache-less conversion), where Reload world is unavailable.
	std::optional<WorldReloadSession> world_reload;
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
