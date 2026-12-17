#ifndef MUJOCO_STUDIO_HAL_VULKAN_PROBE_H_
#define MUJOCO_STUDIO_HAL_VULKAN_PROBE_H_

#include <string>

namespace mujoco::studio {

// Checks that the Vulkan loader can create an instance and enumerates at least one physical device (a GPU or lavapipe).
// Filament cannot be left to find out: with no ICD it terminates the process, and with an ICD that lists no device it
// segfaults, neither of which a caller can catch. Run it before every Vulkan Filament context.
//
// Returns an empty string when a device exists, otherwise why not. The probe runs once per process; later calls return
// the first result.
const std::string &VulkanUnavailableReason();

} // namespace mujoco::studio

#endif // MUJOCO_STUDIO_HAL_VULKAN_PROBE_H_
