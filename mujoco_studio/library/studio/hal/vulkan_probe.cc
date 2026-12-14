#include "studio/hal/vulkan_probe.h"

#if !defined(__linux__)
#error "The Vulkan probe loads libvulkan.so.1 through dlopen; the Studio library builds on Linux only."
#endif

#include <dlfcn.h>

#include <cstdint>
#include <string>

namespace mujoco::studio {
namespace {

// The loader's stable C ABI, declared here so the build needs no Vulkan headers. Handles are opaque pointers.
using VkResult   = std::int32_t;
using PfnCreate  = VkResult (*)(const void *create_info, const void *allocator, void **instance);
using PfnDestroy = void (*)(void *instance, const void *allocator);
using PfnEnumDev = VkResult (*)(void *instance, std::uint32_t *count, void **devices);
using PfnGetProc = void *(*)(void *instance, const char *name);

constexpr VkResult kVkSuccess                        = 0;
constexpr VkResult kVkIncomplete                     = 5;
constexpr std::int32_t kStructTypeInstanceCreateInfo = 1;

// Layout of VkInstanceCreateInfo.
struct InstanceCreateInfo
{
	std::int32_t s_type                        = kStructTypeInstanceCreateInfo;
	const void *next                           = nullptr;
	std::uint32_t flags                        = 0;
	const void *application_info               = nullptr;
	std::uint32_t enabled_layer_count          = 0;
	const char *const *enabled_layer_names     = nullptr;
	std::uint32_t enabled_extension_count      = 0;
	const char *const *enabled_extension_names = nullptr;
};

// Vulkan's VkInstanceCreateInfo has eight pointer-sized slots with this layout on 32- and 64-bit ABIs.
static_assert(sizeof(InstanceCreateInfo) == 8 * sizeof(void *), "InstanceCreateInfo must match VkInstanceCreateInfo");

std::string Probe()
{
	// Kept loaded for the process: Filament uses the same library next.
	void *lib = dlopen("libvulkan.so.1", RTLD_NOW | RTLD_LOCAL);
	if (lib == nullptr) {
		return "libvulkan.so.1 cannot be loaded (install libvulkan1)";
	}
	auto create   = reinterpret_cast<PfnCreate>(dlsym(lib, "vkCreateInstance"));
	auto get_proc = reinterpret_cast<PfnGetProc>(dlsym(lib, "vkGetInstanceProcAddr"));
	if (create == nullptr || get_proc == nullptr) {
		return "libvulkan.so.1 does not export vkCreateInstance";
	}
	const InstanceCreateInfo info;
	void *instance = nullptr;
	if (const VkResult result = create(&info, nullptr, &instance); result != kVkSuccess || instance == nullptr) {
		return "vkCreateInstance failed (VkResult " + std::to_string(result) +
		       "); no Vulkan ICD is installed, install a driver such as mesa-vulkan-drivers (lavapipe)";
	}
	auto destroy   = reinterpret_cast<PfnDestroy>(get_proc(instance, "vkDestroyInstance"));
	auto enumerate = reinterpret_cast<PfnEnumDev>(get_proc(instance, "vkEnumeratePhysicalDevices"));
	std::string reason;
	std::uint32_t count = 0;
	if (enumerate == nullptr) {
		reason = "the Vulkan loader does not export vkEnumeratePhysicalDevices";
	} else if (const VkResult result = enumerate(instance, &count, nullptr);
	           (result != kVkSuccess && result != kVkIncomplete) || count == 0) {
		reason = "the Vulkan loader found no physical device; install a driver such as mesa-vulkan-drivers (lavapipe)";
	}
	if (destroy != nullptr) {
		destroy(instance, nullptr);
	}
	return reason;
}

} // namespace

const std::string &VulkanUnavailableReason()
{
	static const std::string reason = Probe();
	return reason;
}

} // namespace mujoco::studio
