#include <mujoco_ros/studio/initial_load.hpp>

#include <mujoco/mujoco.h>
#include <mujoco_ros/description_converter.hpp>

#include <memory>
#include <stdexcept>

namespace mujoco_ros::studio {

namespace {

struct SpecDeleter
{
	void operator()(mjSpec *spec) const { mj_deleteSpec(spec); }
};

std::string FilePath(const DescriptionSource &source, const char *what)
{
	if (source.kind != DescriptionSource::Kind::kFile) {
		throw std::runtime_error(std::string("Initial load: the ") + what +
		                         " must be a file; topic sources need a middleware flavor");
	}
	return source.path;
}

} // namespace

InitialLoad ResolveInitialLoad(const std::string &modelfile, const std::optional<DescriptionBundle> &bundle)
{
	if (!bundle.has_value()) {
		return { modelfile, "" };
	}

	const std::string urdf = FilePath(bundle->urdf, "URDF");
	const std::string srdf = bundle->srdf.has_value() ? FilePath(*bundle->srdf, "SRDF") : "";

	// nullptr world selects the built-in default_world inside the converter.
	std::unique_ptr<mjSpec, SpecDeleter> world;
	if (!modelfile.empty()) {
		char error[1000] = { 0 };
		world.reset(mj_parseXML(modelfile.c_str(), nullptr, error, sizeof(error)));
		if (!world) {
			throw std::runtime_error("Initial load: failed to parse world '" + modelfile + "': " + error);
		}
	}

	MeshPrepOptions mesh_options;
	mesh_options.convert_ascii_stl = bundle->convert_ascii_stl;
	std::string composed = SaveDescriptionToTempMjb(urdf, srdf, world.get(), mesh_options, bundle->generate_actuators,
	                                                bundle->attach_prefix, bundle->base_mode);
	return { composed, composed };
}

} // namespace mujoco_ros::studio
