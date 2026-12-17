#include <memory>

#include <mujoco/mujoco.h>
#include <mujoco_nexus/extended_params.hpp>

int main()
{
	// Destroying the entry needs tinyxml2 symbols; mj_version needs libmujoco.
	mujoco_nexus::ExtendedParamsEntry entry;
	entry.custom_doc = std::make_unique<tinyxml2::XMLDocument>();
	return mj_version() > 0 ? 0 : 1;
}
