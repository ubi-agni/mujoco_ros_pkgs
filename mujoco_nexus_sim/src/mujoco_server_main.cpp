// Plain MuJoCo Studio simulation server: Studio owns model, data and stepping and the Simulation Middleware Core is
// attached without any ROS flavor.

#include <mujoco/mujoco.h>
#include <mujoco_nexus/description_bundle.hpp>
#include <mujoco_nexus/studio/startup_settings.hpp>
#include <mujoco_nexus/studio/studio_server.hpp>

#include <cstdio>
#include <cstdlib>
#include <exception>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace {

constexpr char kLogPrefix[] = "[mujoco_server]";

struct Options
{
	std::string gfx_mode;
	std::string model_file;
	bool sim_time_rewind = false;
	std::optional<double> realtime;
	std::optional<int> num_steps;
	// Flat description bundle parameters, same keys as the ROS flavors read.
	std::map<std::string, std::string> description;
};

void PrintUsage(const char *exe)
{
	std::printf(
	    "usage: %s [--gfx=<mode>] [--model_file=<path> | <path>] [--urdf=<path> [--srdf=<path>]]\n"
	    "          [--convert_ascii_stl] [--generate_actuators] [--attach_prefix=<prefix>]\n"
	    "          [--base_mode=auto|fixed|free] [--sim_time_rewind] [--realtime=<factor>] [--num_steps=<n>]\n"
	    "  gfx modes: opengl, vulkan, vulkan_software (opengl_headless and opengl_software are aliases of it);\n"
	    "  vulkan_software is windowless: it needs no display server, and since this server has no camera planes it\n"
	    "  creates no renderer, so no Vulkan driver either\n"
	    "  --urdf converts a robot description and composes it into --model_file, or into the built-in\n"
	    "  default world when no model file is given. Without --urdf and a model file an empty scene opens.\n"
	    "  --sim_time_rewind lets sim time follow the state backwards on reload and history scrub; without\n"
	    "  it sim time never decreases.\n"
	    "  --realtime sets the real-time factor (-1 or 0: as fast as possible). --num_steps runs <n> steps of the\n"
	    "  paused simulation, then ends the server.\n",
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
		} else if (const char *v = value_of(arg, "--realtime=")) {
			char *end           = nullptr;
			const double factor = std::strtod(v, &end);
			if (end == v || *end != '\0') {
				std::fprintf(stderr, "%s --realtime must be a number, got '%s'\n", kLogPrefix, v);
				return false;
			}
			options.realtime = factor;
		} else if (const char *v = value_of(arg, "--num_steps=")) {
			char *end        = nullptr;
			const long steps = std::strtol(v, &end, 10);
			if (end == v || *end != '\0' || steps < 1 || steps > 1000000000) {
				std::fprintf(stderr, "%s --num_steps must be an integer of at least 1, got '%s'\n", kLogPrefix, v);
				return false;
			}
			options.num_steps = static_cast<int>(steps);
		} else if (arg == "--sim_time_rewind") {
			options.sim_time_rewind = true;
		} else if (arg.rfind("-", 0) != 0 && options.model_file.empty()) {
			options.model_file = arg;
		} else {
			std::fprintf(stderr, "%s unexpected argument '%s'\n", kLogPrefix, argv[i]);
			return false;
		}
	}
	return true;
}

// Without a middleware there is no parameter server and nobody to publish sim time to.
class NoConfig final : public mujoco_nexus::middleware::IConfigSource
{
public:
	std::optional<bool> GetBool(const std::string &) const override { return std::nullopt; }
	std::optional<int> GetInt(const std::string &) const override { return std::nullopt; }
	std::optional<double> GetDouble(const std::string &) const override { return std::nullopt; }
	std::optional<std::string> GetString(const std::string &) const override { return std::nullopt; }
	std::optional<std::vector<std::string>> GetStringList(const std::string &) const override { return std::nullopt; }
};

class NoClock final : public mujoco_nexus::middleware::ITimePublisher
{
public:
	void PublishSimTime(mjtNum) override {}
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

	NoConfig config;
	NoClock clock;
	mujoco_nexus::studio::StartupSettings settings;
	settings.gfx_mode         = options.gfx_mode;
	settings.modelfile        = options.model_file;
	settings.sim_time_rewind  = options.sim_time_rewind;
	settings.realtime_factor  = options.realtime;
	settings.exit_after_steps = options.num_steps;
	settings.bundle           = options.description;
	// No camera planes here, so a headless host has no frame consumer: no Filament, no Vulkan driver.
	mujoco_nexus::studio::StudioServerOptions server;
	try {
		server = mujoco_nexus::studio::ToStudioServerOptions(settings, "");
	} catch (const std::exception &e) {
		std::fprintf(stderr, "%s initial load failed: %s\n", kLogPrefix, e.what());
		return 1;
	}
	server.config_source  = &config;
	server.time_publisher = &clock;
	server.log_prefix     = kLogPrefix;
	return mujoco_nexus::studio::RunStudioServer(server);
}
