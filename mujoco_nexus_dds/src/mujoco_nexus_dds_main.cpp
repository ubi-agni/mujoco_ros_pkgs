// FastDDS flavor Simulation Server: Studio owns model, data and stepping, the Simulation Middleware Core is attached
// with DDS ports, and the Control API is served over plain FastDDS 3 request/reply topics. Never shares a process
// with ROS 2: it links no rmw and no ROS FastRTPS.

#include <mujoco/mujoco.h>
#include <mujoco_nexus/dds/control_api_adapter.hpp>
#include <mujoco_nexus/dds/dds_config_source.hpp>
#include <mujoco_nexus/dds/dds_time_publisher.hpp>
#include <mujoco_nexus/description_bundle.hpp>
#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/studio/startup_settings.hpp>
#include <mujoco_nexus/studio/studio_server.hpp>

#include <fastdds/dds/domain/DomainParticipant.hpp>
#include <fastdds/dds/domain/DomainParticipantFactory.hpp>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <string_view>

namespace {

namespace fdds = eprosima::fastdds::dds;
using mujoco_nexus::dds::DdsConfigSource;

constexpr char kLogPrefix[] = "[mujoco_nexus_dds]";
// How long quitting waits for a request that is still running on the host.
constexpr std::chrono::seconds kServiceDrainTimeout(5);

// Flags that take a value; every other known flag is a switch.
const std::set<std::string> kValueFlags  = { "gfx",           "model_file", "urdf",      "srdf",
	                                          "attach_prefix", "base_mode",  "domain_id", "sim_name",
	                                          "namespace",     "num_steps",  "realtime" };
const std::set<std::string> kSwitchFlags = { "convert_ascii_stl", "generate_actuators",
	                                          "sim_time_rewind",   "eval_mode",
	                                          "unpause",           "headless" };
const char *const kJointPrefixes[]       = { "initial_joint_states.", "initial_joint_velocities." };

void PrintUsage(const char *exe)
{
	std::printf(
	    "usage: %s [--gfx=<mode>] [--model_file=<path> | <path>] [--urdf=<path> [--srdf=<path>]]\n"
	    "          [--convert_ascii_stl] [--generate_actuators] [--attach_prefix=<prefix>]\n"
	    "          [--base_mode=auto|fixed|free] [--sim_time_rewind] [--headless] [--unpause]\n"
	    "          [--realtime=<factor>] [--num_steps=<n>]\n"
	    "          [--eval_mode --admin-hash <hash>] [--domain_id=<id>] [--sim_name=<name>] [--namespace=<prefix>]\n"
	    "          [--initial_joint_states.<joint>=<v>[,<v>...]] [--initial_joint_velocities.<joint>=<v>[,<v>...]]\n"
	    "  Serves the Control API on DDS domain <id> (default 0) under topics <prefix><service>/Request and\n"
	    "  /Reply; <prefix> defaults to mujoco/<sim_name>/ and <sim_name> to mujoco_server. Sim time is published\n"
	    "  on <prefix>clock. The simulation starts paused unless --unpause is given.\n"
	    "  gfx modes: opengl, vulkan, vulkan_software (opengl_headless and opengl_software are aliases of it);\n"
	    "  --realtime sets the real-time factor (-1 or 0: as fast as possible). --num_steps runs <n> steps of the\n"
	    "  paused simulation, then ends the server, so it cannot be combined with --unpause.\n"
	    "  --headless picks vulkan_software: no display server, and no renderer or Vulkan driver (no camera planes).\n",
	    exe);
}

struct Options
{
	DdsConfigSource config;
	std::string admin_hash;
};

// Every flag becomes the config key of its name. Returns false (after printing) on a malformed command line.
bool ParseArgs(int argc, char **argv, Options &options)
{
	for (int i = 1; i < argc; ++i) {
		const std::string arg = argv[i];
		if (arg == "--admin-hash" && i + 1 < argc) {
			options.admin_hash = argv[++i];
			continue;
		}
		if (arg.rfind("--admin-hash=", 0) == 0) {
			options.admin_hash = arg.substr(std::string("--admin-hash=").size());
			continue;
		}
		if (arg.rfind("--", 0) != 0) {
			if (options.config.Has("model_file")) {
				std::fprintf(stderr, "%s unexpected argument '%s'\n", kLogPrefix, arg.c_str());
				return false;
			}
			options.config.Set("model_file", arg);
			continue;
		}
		const auto equals      = arg.find('=');
		const std::string name = arg.substr(2, equals == std::string::npos ? std::string::npos : equals - 2);
		const bool has_value   = equals != std::string::npos;
		bool joint             = false;
		for (const char *prefix : kJointPrefixes) {
			joint = joint || (name.rfind(prefix, 0) == 0 && name.size() > std::string_view(prefix).size());
		}
		if ((kValueFlags.count(name) != 0 || joint) && has_value) {
			options.config.Set(name, arg.substr(equals + 1));
		} else if (kSwitchFlags.count(name) != 0 && !has_value) {
			options.config.Set(name, "true");
		} else {
			std::fprintf(stderr, "%s unexpected argument '%s'\n", kLogPrefix, arg.c_str());
			return false;
		}
	}
	return true;
}

// Flat description bundle parameters, same keys as the ROS flavors read.
std::map<std::string, std::string> DescriptionParameters(const DdsConfigSource &config)
{
	std::map<std::string, std::string> description;
	if (const auto urdf = config.GetString("urdf")) {
		description["urdf.source"] = "file";
		description["urdf.path"]   = *urdf;
	}
	if (const auto srdf = config.GetString("srdf")) {
		description["srdf.source"] = "file";
		description["srdf.path"]   = *srdf;
	}
	if (const auto prefix = config.GetString("attach_prefix")) {
		description["description.attach_prefix"] = *prefix;
	}
	if (const auto mode = config.GetString("base_mode")) {
		description["description.base_mode"] = *mode;
	}
	for (const char *flag : { "convert_ascii_stl", "generate_actuators" }) {
		if (config.GetBool(flag).value_or(false)) {
			description[std::string("description.") + flag] = "true";
		}
	}
	return description;
}

struct ParticipantDeleter
{
	void operator()(fdds::DomainParticipant *participant) const
	{
		participant->delete_contained_entities();
		fdds::DomainParticipantFactory::get_instance()->delete_participant(participant);
	}
};

} // namespace

int main(int argc, char **argv)
{
	for (int i = 1; i < argc; ++i) {
		if (std::string_view(argv[i]) == "-h" || std::string_view(argv[i]) == "--help") {
			PrintUsage(argv[0]);
			return 0;
		}
	}
	Options options;
	if (!ParseArgs(argc, argv, options)) {
		PrintUsage(argv[0]);
		return 2;
	}
	const auto &config = options.config;
	const auto domain  = config.GetInt("domain_id");
	if (config.Has("domain_id") && (!domain || *domain < 0 || *domain > 232)) {
		std::fprintf(stderr, "%s --domain_id must be an integer from 0 to 232\n", kLogPrefix);
		return 2;
	}
	const auto num_steps = config.GetInt("num_steps");
	if (config.Has("num_steps") && (!num_steps || *num_steps < 1)) {
		std::fprintf(stderr, "%s --num_steps must be an integer of at least 1\n", kLogPrefix);
		return 2;
	}
	const auto realtime = config.GetDouble("realtime");
	if (config.Has("realtime") && !realtime) {
		std::fprintf(stderr, "%s --realtime must be a number\n", kLogPrefix);
		return 2;
	}
	const bool eval_mode = config.GetBool("eval_mode").value_or(false);
	if (eval_mode && options.admin_hash.empty()) {
		std::fprintf(stderr, "%s --eval_mode needs --admin-hash\n", kLogPrefix);
		return 2;
	}

	if (mjVERSION_HEADER != mj_version()) {
		std::fprintf(stderr, "%s MuJoCo headers (%ld) and library (%s) differ\n", kLogPrefix,
		             static_cast<long>(mjVERSION_HEADER), mj_versionString());
		return 1;
	}

	const std::string sim_name = config.GetString("sim_name").value_or("mujoco_server");
	std::string topic_namespace =
	    config.GetString("namespace").value_or(mujoco_nexus::dds::DefaultTopicNamespace(sim_name));
	if (!topic_namespace.empty() && topic_namespace.back() != '/') {
		topic_namespace += '/';
	}

	std::unique_ptr<fdds::DomainParticipant, ParticipantDeleter> participant(
	    fdds::DomainParticipantFactory::get_instance()->create_participant(domain.value_or(0),
	                                                                       fdds::PARTICIPANT_QOS_DEFAULT));
	if (!participant) {
		std::fprintf(stderr, "%s cannot create a DDS participant on domain %d\n", kLogPrefix, domain.value_or(0));
		return 1;
	}

	int rc = 1;
	try {
		mujoco_nexus::dds::DdsTimePublisher clock(*participant, topic_namespace);
		mujoco_nexus::dds::ControlApiAdapterOptions adapter_options;
		adapter_options.topic_namespace           = topic_namespace;
		adapter_options.read_initial_joint_states = [&config] { return config.ReadInitialJointStates(); };
		std::unique_ptr<mujoco_nexus::dds::ControlApiAdapter> adapter;
		bool adapter_failed = false;

		mujoco_nexus::studio::StartupSettings settings;
		settings.gfx_mode         = config.GetString("gfx").value_or("");
		settings.headless         = config.GetBool("headless").value_or(false);
		settings.modelfile        = config.GetString("model_file").value_or("");
		settings.bundle           = DescriptionParameters(config);
		settings.unpause          = config.GetBool("unpause").value_or(false);
		settings.eval_mode        = eval_mode;
		settings.sim_time_rewind  = config.GetBool("sim_time_rewind").value_or(false);
		settings.realtime_factor  = realtime;
		settings.exit_after_steps = num_steps;
		// The Control API has no camera planes, so a headless host has no frame consumer: no Filament, no Vulkan driver.
		auto server           = mujoco_nexus::studio::ToStudioServerOptions(settings, options.admin_hash);
		server.config_source  = &options.config;
		server.time_publisher = &clock;
		server.log_prefix     = kLogPrefix;
		// The services call into the Core, so they exist only while the handle is valid. Quitting drains the requests
		// already running first, since one would otherwise return through a destroyed Core.
		mujoco_nexus::studio::ChainOnReady(server, [&](mujoco_nexus::studio::StudioServerHandle &handle) {
			try {
				adapter =
				    std::make_unique<mujoco_nexus::dds::ControlApiAdapter>(*participant, handle.core(), adapter_options);
				std::printf("%s serving the Control API on domain %d under %s\n", kLogPrefix, domain.value_or(0),
				            topic_namespace.c_str());
				std::fflush(stdout);
			} catch (const std::exception &e) {
				std::fprintf(stderr, "%s cannot serve the Control API: %s\n", kLogPrefix, e.what());
				adapter_failed = true;
				handle.core().RequestShutdown(options.admin_hash);
			}
		});
		mujoco_nexus::studio::ChainOnQuitting(server, [&] {
			if (adapter && !adapter->Drain(kServiceDrainTimeout)) {
				std::fprintf(stderr,
				             "%s a Control API request is still running %lld s after quit was requested; aborting to "
				             "avoid a use-after-free\n",
				             kLogPrefix, static_cast<long long>(kServiceDrainTimeout.count()));
				std::abort();
			}
			adapter.reset();
		});
		rc = mujoco_nexus::studio::RunStudioServer(server);
		if (adapter_failed && rc == 0) {
			rc = 1;
		}
	} catch (const std::exception &e) {
		std::fprintf(stderr, "%s %s\n", kLogPrefix, e.what());
		rc = 1;
	}
	return rc;
}
