#include <mujoco_nexus/studio/description_prepare.hpp>

#include <mujoco/mujoco.h>
#include <mujoco_nexus/description_converter.hpp>
#include <mujoco_nexus/description_text_inject.hpp>

#include <unistd.h>

#include <atomic>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <memory>
#include <stdexcept>
#include <utility>

namespace mujoco_nexus::studio {

namespace {

struct SpecDeleter
{
	void operator()(mjSpec *spec) const { mj_deleteSpec(spec); }
};

// Removes the temp description on every exit path.
class TempTextFile
{
public:
	TempTextFile(const std::filesystem::path &dir, const char *extension, const std::string &text)
	{
		static std::atomic<unsigned> counter{ 0 };
		path_ = dir / (".mujoco_ros_prepare_" + std::to_string(::getpid()) + "_" + std::to_string(counter++) + extension);
		std::ofstream out(path_, std::ios::binary);
		out << text;
		out.close();
		if (!out) {
			std::error_code ec;
			std::filesystem::remove(path_, ec);
			throw std::runtime_error("Description prepare: failed to write temp file '" + path_.string() + "'");
		}
	}
	~TempTextFile()
	{
		std::error_code ec;
		std::filesystem::remove(path_, ec);
	}
	TempTextFile(const TempTextFile &)            = delete;
	TempTextFile &operator=(const TempTextFile &) = delete;
	std::string path() const { return path_.string(); }

private:
	std::filesystem::path path_;
};

std::string ReadFileBytes(const std::string &path)
{
	std::ifstream in(path, std::ios::binary);
	if (!in) {
		throw std::runtime_error("Initial load: cannot read '" + path + "'");
	}
	std::ostringstream bytes;
	bytes << in.rdbuf();
	return bytes.str();
}

// Owns the placement the compose options point at, so every lambda of a session shares one copy.
struct ComposeInputs
{
	std::string robot_cache_path;
	std::string world_path;
	ComposeOptions options;
	std::optional<WorldPlacement> placement;

	ComposeOptions Resolved() const
	{
		ComposeOptions resolved = options;
		if (placement.has_value()) {
			// An explicit placement is a world pose: attached under a spawn frame it would stack onto the frame's own.
			resolved.world_frame = "";
			resolved.pos         = placement->pos.data();
			resolved.quat        = placement->quat.data();
		}
		return resolved;
	}
};

// A session that composes the robot cached at `robot_cache_path` into `world_path` (empty: the built-in default
// world) with `options` and `placement`, its digest taken now. Throws std::runtime_error when a named file cannot be
// read. Also what for_world builds, so a Reload world to another world replaces the whole session.
WorldReloadSession MakeWorldReloadSession(const std::string &robot_cache_path, const ComposeOptions &options,
                                          const std::string &world_path, const std::optional<WorldPlacement> &placement)
{
	auto inputs = std::make_shared<ComposeInputs>(ComposeInputs{ robot_cache_path, world_path, options, placement });
	inputs->options.pos  = nullptr;
	inputs->options.quat = nullptr;

	WorldReloadSession session;
	session.compose_world = [inputs] {
		return ComposeRobotCacheIntoWorldFile(inputs->robot_cache_path, inputs->world_path, inputs->Resolved());
	};
	session.hash_compose_inputs = [inputs] {
		return HashComposeInputs(inputs->robot_cache_path, inputs->world_path, inputs->Resolved());
	};
	session.compose_spec = [inputs] {
		return ComposeRobotCacheIntoWorldSpec(inputs->robot_cache_path, inputs->world_path, inputs->Resolved());
	};
	session.robot_cache_path = robot_cache_path;
	session.world_path       = world_path;
	session.for_world        = [robot_cache_path, base = inputs->options](const std::string &world,
                                                                  const std::optional<WorldPlacement> &next_placement) {
      return MakeWorldReloadSession(robot_cache_path, base, world, next_placement);
	};
	session.composed_inputs_hash = session.hash_compose_inputs();
	return session;
}

} // namespace

InitialLoad ConvertResolvedDescription(const std::string &modelfile, const ResolvedDescriptionTexts &texts,
                                       const DescriptionBundle &options)
{
	const std::string urdf_text = ApplyUrdfInjectHandlers(texts.urdf_text);
	std::optional<std::string> srdf_text;
	if (texts.srdf_text.has_value()) {
		srdf_text = ApplySrdfInjectHandlers(*texts.srdf_text);
	}

	const std::filesystem::path dir =
	    texts.base_dir.empty() ? std::filesystem::temp_directory_path() : std::filesystem::path(texts.base_dir);
	TempTextFile urdf_file(dir, ".urdf", urdf_text);
	std::unique_ptr<TempTextFile> srdf_file;
	if (srdf_text.has_value()) {
		srdf_file = std::make_unique<TempTextFile>(dir, ".srdf", *srdf_text);
	}

	// A world edited while it is composed would leave a digest that matches the new bytes but a model of the old ones.
	const std::string world_bytes_before = modelfile.empty() ? std::string() : ReadFileBytes(modelfile);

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
	mesh_options.convert_ascii_stl = options.convert_ascii_stl;
	mesh_options.package_resolver  = options.package_resolver;
	RobotCacheRef robot_ref;
	std::string composed = SaveDescriptionToTempMjb(urdf_file.path(), srdf_file ? srdf_file->path() : "", world.get(),
	                                                mesh_options, options.generate_actuators, options.attach_prefix,
	                                                options.base_mode, nullptr, &robot_ref, options.world_frame);
	InitialLoad load{ composed, composed, std::nullopt, nullptr };
	// Built from the texts the converter was given, so it does not depend on whether the robot cache was hit.
	load.description =
	    std::make_shared<const DescriptionSnapshot>(DescriptionSnapshot{ urdf_text, srdf_text, options.attach_prefix });
	if (!robot_ref.path.empty()) {
		WorldReloadSession session =
		    MakeWorldReloadSession(robot_ref.path, robot_ref.compose_options, modelfile, std::nullopt);
		if (!modelfile.empty() && ReadFileBytes(modelfile) != world_bytes_before) {
			throw std::runtime_error("Initial load: world '" + modelfile + "' changed while it was being composed");
		}
		load.world_reload = std::move(session);
	}
	return load;
}

} // namespace mujoco_nexus::studio
