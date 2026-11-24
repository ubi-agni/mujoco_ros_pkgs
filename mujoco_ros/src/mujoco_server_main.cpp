// ROS flavor Simulation Server: Studio owns model, data and stepping. The Simulation Middleware Core is attached
// through the Studio adapter with the ROS parameter and /clock ports, and runs the configured MuJoCo ROS plugins plus,
// with render_offscreen, the host-owned offscreen camera publisher.

#include <mujoco/mujoco.h>
#include <mujoco_ros/description_bundle.hpp>
#include <mujoco_ros/logging.hpp>
#include <mujoco_ros/offscreen_camera_publisher.hpp>
#include <mujoco_ros/ros_version.hpp>
#include <mujoco_ros/sensor_hub.hpp>
#include <mujoco_ros/studio/studio_server.hpp>
#include <mujoco_ros/util.hpp>
#include <mujoco_ros/version.hpp>

#if MJR_ROS_VERSION == ROS_1
#include <mujoco_ros/ros_one/camera_stream_sink.hpp>
#include <mujoco_ros/ros_one/middleware_ports.hpp>
#include <mujoco_ros/ros_one/plugin_utils.hpp>
#include <mujoco_ros/ros_one/server_context.hpp>
#include <rosgraph_msgs/Clock.h>
#else
#include <mujoco_ros/ros_two/camera_stream_sink.hpp>
#include <mujoco_ros/ros_two/middleware_ports.hpp>
#include <mujoco_ros/ros_two/plugin_utils.hpp>
#include <mujoco_ros/ros_two/server_context.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#endif

#include <algorithm>
#include <cstdio>
#include <exception>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>

namespace {

constexpr char kNodeName[] = "mujoco_server";

// Description bundle keys, in the parser's dotted form; ROS 1 names use '/' instead of '.'.
constexpr const char *kBundleKeys[] = { "urdf.source",
	                                     "urdf.path",
	                                     "urdf.topic",
	                                     "srdf.source",
	                                     "srdf.path",
	                                     "srdf.topic",
	                                     "description.convert_ascii_stl",
	                                     "description.generate_actuators",
	                                     "description.attach_prefix",
	                                     "description.base_mode" };

struct ServerParams
{
	bool eval_mode        = false;
	bool unpause          = false;
	bool headless         = false;
	bool no_render        = false;
	bool wait_for_xml     = false;
	bool render_offscreen = false;
	bool sim_time_rewind  = false;
	int num_steps         = -1;
	std::optional<double> realtime;
	std::string modelfile;
	std::map<std::string, std::string> bundle;
	// Configured features the Studio host cannot honor yet.
	bool has_initial_state = false;
};

std::string AdminHashArg(int argc, char **argv)
{
	for (int i = 1; i + 1 < argc; ++i) {
		// An empty hash leaves no value token; the next one is then another flag such as --ros-args.
		if (std::string_view(argv[i]) == "--admin-hash" && std::string_view(argv[i + 1]).rfind("--", 0) != 0) {
			return argv[i + 1];
		}
	}
	return {};
}

// Starting would silently drop configured robot behavior, so these fail the startup instead.
void RejectUnsupported(const ServerParams &params)
{
	if (params.has_initial_state) {
		throw std::runtime_error("initial joint states/velocities are configured, but the Studio host cannot apply "
		                         "them yet");
	}
	if (params.wait_for_xml) {
		throw std::runtime_error("wait_for_xml is not supported by the Studio host yet");
	}
	if (params.num_steps > 0) {
		throw std::runtime_error("num_steps is not supported by the Studio host yet");
	}
	if (params.realtime.has_value() && *params.realtime != 1.0) {
		MJR_WARN("realtime=%g is ignored: Studio paces the simulation from its own speed setting", *params.realtime);
	}
	MJR_WARN("The Studio host serves no ROS services yet");
}

bool PublishesCameras(const ServerParams &params)
{
	return params.render_offscreen && !params.no_render;
}

#if MJR_ROS_VERSION == ROS_1
namespace flavor = mujoco_ros::ros_one;
#else
namespace flavor = mujoco_ros::ros_two;
#endif

// Owns the plugins' ServerContext and sensor registry, so it must outlive every adapter it creates.
class ServerPluginFactory final : public mujoco_ros::IPluginAdapterFactory
{
public:
	template <typename... NodeArgs>
	ServerPluginFactory(bool publish_cameras, mujoco_ros::middleware::MiddlewareCore &core,
	                    mujoco_ros::rendering::OffscreenHost &offscreen, NodeArgs &&...node_args)
	    : context_(std::forward<NodeArgs>(node_args)..., core, sensors_, &offscreen)
	    , plugins_(context_)
	    , publish_cameras_(publish_cameras)
	{
	}

	std::vector<std::unique_ptr<mujoco_ros::IPluginAdapter>> CreateAdapters() override
	{
		auto adapters = plugins_.CreateAdapters();
		if (publish_cameras_) {
			adapters.push_back(std::make_unique<mujoco_ros::OffscreenCameraPublisher>(
			    context_, [this] { return std::make_unique<flavor::CameraStreamSink>(context_); }));
		}
		return adapters;
	}

private:
	mujoco_ros::SensorHub sensors_;
	flavor::RosServerContext context_;
	mujoco_ros::plugin_utils::RosPluginAdapterFactory plugins_;
	bool publish_cameras_;
};

mujoco_ros::studio::StudioServerOptions ToServerOptions(const ServerParams &params, const std::string &admin_hash)
{
	mujoco_ros::studio::StudioServerOptions options;
	// Studio still needs a display in its headless mode; it only hides the window.
	options.gfx_mode        = params.headless || params.no_render ? "opengl_headless" : "";
	options.modelfile       = params.modelfile;
	options.bundle          = mujoco_ros::TryParseDescriptionBundleFromMap(params.bundle);
	options.start_paused    = !params.unpause;
	options.eval_mode       = params.eval_mode;
	options.admin_hash      = admin_hash;
	options.sim_time_rewind = params.sim_time_rewind;
	return options;
}

#if MJR_ROS_VERSION == ROS_1

class ClockPublisher final : public mujoco_ros::middleware::ITimePublisher
{
public:
	// Latched so consumers that connect while the simulation is paused still get the current time.
	explicit ClockPublisher(ros::NodeHandle &nh) : pub_(nh.advertise<rosgraph_msgs::Clock>("/clock", 1, true)) {}
	void PublishSimTime(mjtNum sim_time) override
	{
		rosgraph_msgs::Clock msg;
		msg.clock = mujoco_ros::util::toRosTime(sim_time);
		pub_.publish(msg);
	}

private:
	ros::Publisher pub_;
};

ServerParams ReadParams(const ros::NodeHandle &nh)
{
	ServerParams p;
	nh.param("eval_mode", p.eval_mode, p.eval_mode);
	nh.param("unpause", p.unpause, p.unpause);
	nh.param("headless", p.headless, p.headless);
	nh.param("no_render", p.no_render, p.no_render);
	nh.param("wait_for_xml", p.wait_for_xml, p.wait_for_xml);
	nh.param("render_offscreen", p.render_offscreen, p.render_offscreen);
	nh.param("num_steps", p.num_steps, p.num_steps);
	nh.param("modelfile", p.modelfile, p.modelfile);
	// nh.param would keep the default for a mistyped value and hide the configured time policy.
	if (nh.hasParam("sim_time_rewind") && !nh.getParam("sim_time_rewind", p.sim_time_rewind)) {
		throw std::runtime_error("sim_time_rewind must be a bool");
	}
	double realtime = 0;
	if (nh.getParam("realtime", realtime)) {
		p.realtime = realtime;
	}
	for (std::string key : kBundleKeys) {
		const std::string canonical = key;
		std::replace(key.begin(), key.end(), '.', '/');
		std::string value;
		// Empty string == unset, as the launch files always pass every key.
		if (nh.getParam(key, value) && !value.empty()) {
			p.bundle[canonical] = value;
		}
	}
	p.has_initial_state =
	    nh.hasParam("initial_joint_positions/joint_map") || nh.hasParam("initial_joint_velocities/joint_map");
	return p;
}

int RunServer(int argc, char **argv)
{
	ros::init(argc, argv, kNodeName, ros::init_options::NoSigintHandler);
	ros::NodeHandle nh("~");
	ros::AsyncSpinner spinner(1);
	spinner.start();

	int rc = 1;
	try {
		const ServerParams params = ReadParams(nh);
		RejectUnsupported(params);
		mujoco_ros::ros_one::RosConfigSource config(nh);
		ClockPublisher clock(nh);
		auto options           = ToServerOptions(params, AdminHashArg(argc, argv));
		options.config_source  = &config;
		options.time_publisher = &clock;
		options.plugin_factory = [&nh, &params](mujoco_ros::middleware::MiddlewareCore &core,
		                                        mujoco_ros::rendering::OffscreenHost &offscreen) {
			return std::make_unique<ServerPluginFactory>(PublishesCameras(params), core, offscreen, nh);
		};
		rc = mujoco_ros::studio::RunStudioServer(options);
	} catch (const std::exception &e) {
		MJR_ERROR("MuJoCo ROS server failed to start: %s", e.what());
	}

	spinner.stop();
	ros::shutdown();
	return rc;
}

#else // MJR_ROS_VERSION == ROS_2

class ClockPublisher final : public mujoco_ros::middleware::ITimePublisher
{
public:
	// transient_local so consumers that connect while the simulation is paused still get the current time.
	explicit ClockPublisher(rclcpp::Node &node)
	    : pub_(node.create_publisher<rosgraph_msgs::msg::Clock>("/clock",
	                                                            rclcpp::QoS(rclcpp::KeepLast(10)).transient_local()))
	{
	}
	void PublishSimTime(mjtNum sim_time) override
	{
		rosgraph_msgs::msg::Clock msg;
		msg.clock = mujoco_ros::util::toRosTime(sim_time);
		pub_->publish(msg);
	}

private:
	rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr pub_;
};

// Parameters come from launch overrides (automatically declared), so an absent key is simply unset. A key of the
// wrong type throws rclcpp::exceptions::InvalidParameterTypeException.
template <typename T>
void ReadParam(const rclcpp::Node &node, const std::string &key, T &value)
{
	if (node.has_parameter(key)) {
		value = node.get_parameter(key).get_value<T>();
	}
}

ServerParams ReadParams(const rclcpp::Node &node)
{
	ServerParams p;
	ReadParam(node, "eval_mode", p.eval_mode);
	ReadParam(node, "unpause", p.unpause);
	ReadParam(node, "headless", p.headless);
	ReadParam(node, "no_render", p.no_render);
	ReadParam(node, "wait_for_xml", p.wait_for_xml);
	ReadParam(node, "render_offscreen", p.render_offscreen);
	ReadParam(node, "num_steps", p.num_steps);
	ReadParam(node, "modelfile", p.modelfile);
	ReadParam(node, "sim_time_rewind", p.sim_time_rewind);
	if (node.has_parameter("realtime")) {
		const auto realtime = node.get_parameter("realtime");
		p.realtime          = realtime.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ?
		                          static_cast<double>(realtime.as_int()) :
		                          realtime.as_double();
	}
	for (const char *key : kBundleKeys) {
		std::string value;
		ReadParam(node, key, value);
		// Empty string == unset: ROS 2 launch XML cannot conditionally omit <param>.
		if (!value.empty()) {
			p.bundle[key] = value;
		}
	}
	p.has_initial_state = !node.list_parameters({ "initial_joint_states", "initial_joint_velocities" }, 0).names.empty();
	return p;
}

int RunServer(int argc, char **argv)
{
	// Studio's window owns SIGINT/SIGTERM and quits cleanly on them; rclcpp is shut down afterwards.
	rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
	auto node = std::make_shared<rclcpp::Node>(
	    kNodeName, rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
	// Shared, as plugins add their own nodes to it through the ServerContext.
	auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
	executor->add_node(node);
	std::thread spin_thread([&executor] { executor->spin(); });

	int rc = 1;
	try {
		const ServerParams params = ReadParams(*node);
		RejectUnsupported(params);
		mujoco_ros::ros_two::RosConfigSource config(*node);
		ClockPublisher clock(*node);
		auto options           = ToServerOptions(params, AdminHashArg(argc, argv));
		options.config_source  = &config;
		options.time_publisher = &clock;
		options.plugin_factory = [&node, &executor, &params](mujoco_ros::middleware::MiddlewareCore &core,
		                                                     mujoco_ros::rendering::OffscreenHost &offscreen) {
			return std::make_unique<ServerPluginFactory>(PublishesCameras(params), core, offscreen, *node, executor);
		};
		rc = mujoco_ros::studio::RunStudioServer(options);
	} catch (const std::exception &e) {
		MJR_ERROR("MuJoCo ROS server failed to start: %s", e.what());
	}

	// Unlike executor.cancel(), a context shutdown also stops a spin() that has not started yet.
	rclcpp::shutdown();
	spin_thread.join();
	return rc;
}

#endif

} // namespace

int main(int argc, char **argv)
{
	if (mjVERSION_HEADER != mj_version()) {
		std::fprintf(stderr, "[mujoco_server] MuJoCo headers (%ld) and library (%s) differ\n",
		             static_cast<long>(mjVERSION_HEADER), mj_versionString());
		return 1;
	}
	MJR_INFO_STREAM("MuJoCo ROS " << MJR_PROJECT_VERSION << " (" << MJR_GIT_DESCRIBE << (MJR_GIT_DIRTY ? ", dirty" : "")
	                              << ") with MuJoCo " << mj_versionString());
	return RunServer(argc, argv);
}
