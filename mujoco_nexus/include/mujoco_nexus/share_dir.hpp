#pragma once

#include <filesystem>
#include <optional>

namespace mujoco_nexus {

/**
 * The directory holding mujoco_nexus's packaged data (`assets/`, `web_client/`), found without ROS:
 *  1. `MJR_NEXUS_SHARE`, when set. It must hold `assets/default_world.xml`, else std::runtime_error.
 *  2. `<dir of libmujoco_nexus.so>/../share/mujoco_nexus`, the installed layout.
 *  3. The source directory the library was built from (build and devel spaces that never install).
 * Empty when none of them holds the data.
 */
std::optional<std::filesystem::path> NexusShareDir();

} // namespace mujoco_nexus
