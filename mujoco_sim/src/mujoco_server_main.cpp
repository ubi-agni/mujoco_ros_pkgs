// Plain MuJoCo Studio simulation server: Studio owns model, data and stepping and the Simulation Middleware Core is
// attached without any ROS flavor.

#include <mujoco/mujoco.h>
#include <mujoco_ros/description_bundle.hpp>
#include <mujoco_ros/middleware/middleware_core.hpp>
#include <mujoco_ros/plugin_adapter.hpp>
#include <mujoco_ros/studio/initial_load.hpp>
#include <mujoco_ros/studio/studio_adapter.hpp>
#include <mujoco_ros/studio/studio_control_backend.hpp>
#include <studio/launcher.h>
#include <studio/sim/sim_control.h>

#include <csignal>
#include <cstdio>
#include <exception>
#include <map>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace {

constexpr char kLogPrefix[] = "[mujoco_server]";

struct Options
{
	std::string gfx_mode;
	std::string model_file;
	// Flat description bundle parameters, same keys as the ROS flavors read.
	std::map<std::string, std::string> description;
};

void PrintUsage(const char *exe)
{
	std::printf("usage: %s [--gfx=<mode>] [--model_file=<path> | <path>] [--urdf=<path> [--srdf=<path>]]\n"
	            "          [--convert_ascii_stl] [--generate_actuators] [--attach_prefix=<prefix>]\n"
	            "          [--base_mode=auto|fixed|free]\n"
	            "  gfx modes: opengl, vulkan, opengl_headless, opengl_software, vulkan_software\n"
	            "  --urdf converts a robot description and composes it into --model_file, or into the built-in\n"
	            "  default world when no model file is given. Without --urdf and a model file an empty scene opens.\n",
	            exe);
}

// Returns false (after printing) on a malformed command line.
bool ParseArgs(int argc, char **argv, Options &options)
{
	auto value_of = [](std::string_view arg, std::string_view flag) -> const char * {
		return arg.rfind(flag, 0) == 0 ? arg.data() + flag.size() : nullptr;
	};
	for (int i = 1; i < argc; ++i) {
		const std::string_view arg = argv[i];
		if (const char *v = value_of(arg, "--gfx=")) {
			options.gfx_mode = v;
		} else if (const char *v = value_of(arg, "--model_file=")) {
			options.model_file = v;
		} else if (const char *v = value_of(arg, "--urdf=")) {
			options.description["urdf.source"] = "file";
			options.description["urdf.path"]   = v;
		} else if (const char *v = value_of(arg, "--srdf=")) {
			options.description["srdf.source"] = "file";
			options.description["srdf.path"]   = v;
		} else if (const char *v = value_of(arg, "--attach_prefix=")) {
			options.description["description.attach_prefix"] = v;
		} else if (const char *v = value_of(arg, "--base_mode=")) {
			options.description["description.base_mode"] = v;
		} else if (arg == "--convert_ascii_stl") {
			options.description["description.convert_ascii_stl"] = "true";
		} else if (arg == "--generate_actuators") {
			options.description["description.generate_actuators"] = "true";
		} else if (arg.rfind("-", 0) != 0 && options.model_file.empty()) {
			options.model_file = arg;
		} else {
			std::fprintf(stderr, "%s unexpected argument '%s'\n", kLogPrefix, argv[i]);
			return false;
		}
	}
	return true;
}

// No plugins run in the plain server; flavors provide their own factories.
class NoPluginFactory : public mujoco_ros::IPluginAdapterFactory
{
public:
	std::vector<std::unique_ptr<mujoco_ros::IPluginAdapter>> CreateAdapters() override { return {}; }
};

} // namespace

int main(int argc, char **argv)
{
	Options options;
	for (int i = 1; i < argc; ++i) {
		if (std::string_view(argv[i]) == "-h" || std::string_view(argv[i]) == "--help") {
			PrintUsage(argv[0]);
			return 0;
		}
	}
	if (!ParseArgs(argc, argv, options)) {
		PrintUsage(argv[0]);
		return 2;
	}

	if (mjVERSION_HEADER != mj_version()) {
		std::fprintf(stderr, "%s MuJoCo headers (%ld) and library (%s) differ\n", kLogPrefix,
		             static_cast<long>(mjVERSION_HEADER), mj_versionString());
		return 1;
	}

	mujoco_ros::studio::InitialLoad load;
	try {
		load = mujoco_ros::studio::ResolveInitialLoad(options.model_file,
		                                              mujoco_ros::TryParseDescriptionBundleFromMap(options.description));
	} catch (const std::exception &e) {
		std::fprintf(stderr, "%s initial load failed: %s\n", kLogPrefix, e.what());
		return 1;
	}
	struct TempFile
	{
		std::string path;
		~TempFile()
		{
			if (!path.empty()) {
				std::remove(path.c_str());
			}
		}
	} temp_file{ load.temp_file };

	mujoco_ros::studio::StudioControlBackend backend(false);
	mujoco_ros::middleware::MiddlewareCore core(backend);
	NoPluginFactory factory;
	core.AttachPluginFactory(factory);
	mujoco_ros::studio::StudioAdapter adapter(core, backend);

	mujoco::studio::LauncherConfig config;
	config.gfx_mode     = options.gfx_mode;
	config.model_file   = load.model_file;
	config.on_app_ready = [&](mujoco::studio::SimControl &port) {
		adapter.AttachSimControl(port);
		std::printf("%s ready (%s)\n", kLogPrefix, load.model_file.empty() ? "empty scene" : load.model_file.c_str());
		std::fflush(stdout);
	};

	// Studio's SDL window turns SIGINT/SIGTERM into a clean quit, but only installs its handlers
	// when the signals have default disposition. Shells start background jobs with SIGINT ignored.
	std::signal(SIGINT, SIG_DFL);
	std::signal(SIGTERM, SIG_DFL);

	char arg0[]  = "mujoco_server";
	char *args[] = { argc > 0 ? argv[0] : arg0, nullptr };
	const int rc = mujoco::studio::LaunchStudio(1, args, config);
	adapter.Shutdown();
	return rc;
}
