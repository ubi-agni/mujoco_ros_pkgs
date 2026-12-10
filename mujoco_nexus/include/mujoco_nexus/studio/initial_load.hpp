#pragma once

#include <mujoco_nexus/description_bundle.hpp>
#include <mujoco_nexus/description_snapshot.hpp>
#include <mujoco_nexus/world_placement.hpp>

#include <mujoco/mujoco.h>

#include <functional>
#include <memory>
#include <optional>
#include <string>

namespace mujoco_nexus::studio {

/// What Reload world needs to rebuild the model without reconverting the robot.
struct WorldReloadSession
{
	/// Re-parses the session's world file (empty: the built-in default_world), composes the robot as it was
	/// converted at startup (after description inject, not a fresh source fetch) into it, compiles, and returns the
	/// path of a new temp .mjb that the caller removes. Throws std::runtime_error on any world, compose or compile
	/// failure; nothing else is touched.
	std::function<std::string()> compose_world;

	/// Digest of the compose inputs (robot cache, world file, options) as they are on disk now.
	std::function<std::string()> hash_compose_inputs;
	/// Same compose as compose_world, returned as an uncompiled spec the caller owns (mj_deleteSpec). Throws
	/// std::runtime_error on any world or compose failure.
	std::function<mjSpec *()> compose_spec;
	/// Robot cache entry and world file (empty: the built-in default world) the digest covers; for diagnostics.
	std::string robot_cache_path;
	std::string world_path;
	/// The session for the same robot composed into the world file `world_path` at `placement` (unset: the world's
	/// spawn_frame), its digest taken now. Throws std::runtime_error when a file cannot be read. Empty when the
	/// session cannot be rebuilt for another world.
	std::function<WorldReloadSession(const std::string &world_path, const std::optional<WorldPlacement> &placement)>
	    for_world;
	/// Digest of the inputs the live model was composed from; set at the initial load and after each Reload world.
	std::string composed_inputs_hash;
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
	/// The post-inject URDF/SRDF and attach prefix the model was converted from; null when no description bundle
	/// was converted. Set on a robot-cache hit too.
	std::shared_ptr<const DescriptionSnapshot> description;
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

} // namespace mujoco_nexus::studio
