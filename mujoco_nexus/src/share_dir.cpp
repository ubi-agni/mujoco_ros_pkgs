#include <mujoco_nexus/share_dir.hpp>

#include <dlfcn.h>

#include <cstdlib>
#include <stdexcept>
#include <string>

namespace mujoco_nexus {
namespace fs = std::filesystem;

namespace {

bool HoldsData(const fs::path &dir)
{
	std::error_code ec;
	return fs::is_regular_file(dir / "assets" / "default_world.xml", ec);
}

fs::path LibraryDir()
{
	Dl_info info{};
	if (dladdr(reinterpret_cast<void *>(&NexusShareDir), &info) == 0 || info.dli_fname == nullptr) {
		return {};
	}
	return fs::absolute(fs::path(info.dli_fname)).parent_path();
}

} // namespace

std::optional<fs::path> NexusShareDir()
{
	if (const char *env = std::getenv("MJR_NEXUS_SHARE"); env != nullptr && *env != '\0') {
		if (!HoldsData(env)) {
			throw std::runtime_error(std::string("MJR_NEXUS_SHARE does not hold assets/default_world.xml: ") + env);
		}
		return fs::path(env);
	}
	if (const fs::path lib_dir = LibraryDir(); !lib_dir.empty()) {
		const fs::path installed = lib_dir / ".." / "share" / "mujoco_nexus";
		if (HoldsData(installed)) {
			return fs::weakly_canonical(installed);
		}
	}
#ifdef MJR_NEXUS_SHARE_DEFAULT
	if (HoldsData(MJR_NEXUS_SHARE_DEFAULT)) {
		return fs::path(MJR_NEXUS_SHARE_DEFAULT);
	}
#endif
	return std::nullopt;
}

} // namespace mujoco_nexus
