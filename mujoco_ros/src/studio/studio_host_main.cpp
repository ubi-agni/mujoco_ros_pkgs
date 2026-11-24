// MuJoCo Studio host: Studio owns model, data, and stepping; this executable only registers its
// plugins, hands the sim control port to them, and runs LaunchStudio.

#include <mujoco/mujoco.h>
#include <studio/launcher.h>
#include <studio/sim/sim_control.h>
#include <studio/ux/plugin.h>

#include <atomic>
#include <csignal>
#include <cstdio>
#include <string>
#include <string_view>
#include <vector>

namespace {

using mujoco::studio::ModelPlugin;
using mujoco::studio::SimControl;
using PauseState = mujoco::studio::StepControl::PauseState;

constexpr char kLogPrefix[] = "[mujoco_studio_host]";

// Drops ROS 2 `--ros-args ... [--]` sections and ROS 1 `name:=value` remaps / private params, so
// launch files of either ROS version can start the host.
std::vector<char *> StripRosArgs(int argc, char **argv)
{
	std::vector<char *> args{ argv[0] };
	bool in_ros_args = false;
	for (int i = 1; i < argc; ++i) {
		const std::string_view arg = argv[i];
		if (in_ros_args) {
			in_ros_args = arg != "--";
		} else if (arg == "--ros-args") {
			in_ros_args = true;
		} else if (arg.find(":=") == std::string_view::npos) {
			args.push_back(argv[i]);
		}
	}
	return args;
}

void PrintUsage(const char *exe)
{
	std::printf("usage: %s [--gfx=<mode>] [--model_file=<path> | <path>]\n"
	            "  gfx modes: opengl, vulkan, opengl_headless, opengl_software, vulkan_software\n"
	            "  ROS 1 and ROS 2 arguments are ignored.\n",
	            exe);
}

// Set on the main thread by on_app_ready while the physics thread may already run the plugin.
std::atomic<SimControl *> sim_control{ nullptr };

void LogModelLoaded(ModelPlugin * /*self*/, const mjModel *m, const char *model_path)
{
	std::printf("%s model loaded: %s (nq=%ld)\n", kLogPrefix, model_path ? model_path : "<buffer>",
	            static_cast<long>(m->nq));
	std::fflush(stdout);
}

bool LogFirstPortUse(ModelPlugin * /*self*/, mjModel * /*m*/, mjData * /*d*/)
{
	static bool logged = false;
	SimControl *port   = sim_control.load();
	if (port != nullptr && !logged) {
		logged = true;
		std::printf("%s sim control port in use on the physics thread (paused=%d, speed=%g%%)\n", kLogPrefix,
		            port->GetPauseState() == PauseState::kNormalPaused, port->GetSpeed());
		std::fflush(stdout);
	}
	return false; // Studio keeps stepping.
}

} // namespace

int main(int argc, char **argv)
{
	std::vector<char *> args = StripRosArgs(argc, argv);

	mujoco::studio::LauncherConfig config;
	for (size_t i = 1; i < args.size(); ++i) {
		const std::string_view arg = args[i];
		if (arg == "-h" || arg == "--help") {
			PrintUsage(args[0]);
			return 0;
		} else if (arg.rfind("--gfx=", 0) == 0) {
			config.gfx_mode = arg.substr(6);
		} else if (arg.rfind("--model_file=", 0) == 0) {
			config.model_file = arg.substr(13);
		} else if (arg.rfind("-", 0) != 0 && config.model_file.empty()) {
			config.model_file = arg;
		} else {
			std::fprintf(stderr, "%s unexpected argument '%s'\n", kLogPrefix, args[i]);
			PrintUsage(args[0]);
			return 2;
		}
	}

	if (mjVERSION_HEADER != mj_version()) {
		std::fprintf(stderr, "%s MuJoCo headers (%ld) and library (%s) differ\n", kLogPrefix,
		             static_cast<long>(mjVERSION_HEADER), mj_versionString());
		return 1;
	}

	ModelPlugin plugin;
	plugin.name              = "mujoco_studio_host.log";
	plugin.post_model_loaded = &LogModelLoaded;
	plugin.do_update         = &LogFirstPortUse;
	mujoco::studio::RegisterPlugin(plugin);

	config.on_app_ready = [](SimControl &port) { sim_control.store(&port); };

	// Studio's SDL window turns SIGINT/SIGTERM into a clean quit, but only installs its handlers
	// when the signals have default disposition. Shells start background jobs with SIGINT ignored.
	std::signal(SIGINT, SIG_DFL);
	std::signal(SIGTERM, SIG_DFL);

	args.push_back(nullptr);
	return mujoco::studio::LaunchStudio(static_cast<int>(args.size()) - 1, args.data(), config);
}
