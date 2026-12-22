#pragma once

#include <optional>
#include <string>

namespace mujoco_nexus {

/**
 * The URDF/SRDF a description-bundle model was converted from, as the converter saw them: after the registered
 * inject handlers ran, before any robot-cache lookup. Immutable once built; plugins parse their own tags from it,
 * the Core never interprets the texts.
 */
struct DescriptionSnapshot
{
	std::string urdf_text;
	std::optional<std::string> srdf_text; // nullopt if the bundle has no SRDF
	/// The attach prefix the conversion applied (empty when none).
	std::string attach_prefix;
};

} // namespace mujoco_nexus
