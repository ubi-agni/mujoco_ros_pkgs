#include <mujoco_ros/studio/ros_studio_server.hpp>

#include <mujoco_ros/description_bundle.hpp>
#include <mujoco_ros/logging.hpp>
#include <mujoco_ros/middleware/middleware_core.hpp>
#include <mujoco_ros/offscreen_camera_publisher.hpp>
#include <mujoco_ros/studio/attach_detach_service.hpp>
#include <mujoco_ros/studio/description_prepare.hpp>
#include <mujoco_ros/studio/description_source_resolve.hpp>
#include <mujoco_ros/util.hpp>

#include "web_viewer_params.hpp"

#if MJR_ROS_VERSION == ROS_1
#include <mujoco_ros/ros_one/camera_stream_sink.hpp>
#include <mujoco_ros/ros_one/middleware_ports.hpp>
#include <mujoco_ros/ros_one/plugin_utils.hpp>
#include <mujoco_ros/ros_one/server_context.hpp>
#include <mujoco_ros_msgs/AttachModel.h>
#include <mujoco_ros_msgs/DetachBody.h>
#include <rosgraph_msgs/Clock.h>
#else
#include <mujoco_ros/ros_two/camera_stream_sink.hpp>
#include <mujoco_ros/ros_two/middleware_ports.hpp>
#include <mujoco_ros/ros_two/plugin_utils.hpp>
#include <mujoco_ros/ros_two/server_context.hpp>
#include <mujoco_ros_msgs/srv/attach_model.hpp>
#include <mujoco_ros_msgs/srv/detach_body.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#endif

#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cerrno>
#include <climits>
#include <cstring>
#include <cstdint>
#include <filesystem>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

namespace mujoco_ros::studio {

namespace {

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
	web::WebViewerOptions web_viewer;
	bool allow_web_active  = true;
	bool has_initial_state = false;
};

// Starting would silently drop configured robot behavior, so these fail the startup instead.
void RejectUnsupported(const ServerParams &params)
{
	if (params.has_initial_state) {
		// Not applied at startup: the load_initial_joint_states service owns applying (and re-applying) them.
		MJR_WARN("initial joint states are configured; they are applied by the load_initial_joint_states service, "
		         "not at startup");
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
	MJR_WARN("The Studio host publishes /clock (plus configured camera streams) and serves only the attach_model and "
	         "detach_body services. The other simulation ROS services are absent: set_pause, step, reset, reload, "
	         "shutdown, set/get_body_state, set/get_geom_properties, set/get_gravity, "
	         "set/get_eq_constraint_parameters, get_sim_info, get_plugin_stats, set_rt_factor, "
	         "load_initial_joint_states and get_loading_request_state. Calls to them will block or fail; drive the "
	         "simulation from the Studio UI instead.");
}

constexpr int kMaxPort = 65535;

void CheckPort(std::int64_t port)
{
	if (port < 0 || port > kMaxPort) {
		throw std::runtime_error("web_viewer.port must be in [0, " + std::to_string(kMaxPort) + "], got " +
		                         std::to_string(port));
	}
}

// Logged once the listener is bound, so port 0 reports the port the OS chose.
void LogWebViewerUrl(StudioServerOptions &options)
{
	if (!options.web_viewer || !options.web_viewer->enable) {
		return;
	}
	const std::string bind_address = options.web_viewer->bind_address;
	auto next                      = std::move(options.on_ready);
	options.on_ready               = [bind_address, next = std::move(next)](StudioServerHandle &handle) {
      MJR_INFO("Web viewer ready: open %s in a browser to watch the simulation",
		                       WebViewerUrl(bind_address, handle.WebViewerPort()).c_str());
      if (next) {
         next(handle);
      }
	};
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
class ServerPluginFactory final : public IPluginAdapterFactory
{
public:
	template <typename... NodeArgs>
	ServerPluginFactory(bool publish_cameras, middleware::MiddlewareCore &core, rendering::OffscreenHost &offscreen,
	                    NodeArgs &&...node_args)
	    : context_(std::forward<NodeArgs>(node_args)..., core, sensors_, &offscreen)
	    , plugins_(context_)
	    , publish_cameras_(publish_cameras)
	{
	}

	std::vector<std::unique_ptr<IPluginAdapter>> CreateAdapters() override
	{
		auto adapters = plugins_.CreateAdapters();
		if (publish_cameras_) {
			adapters.push_back(std::make_unique<OffscreenCameraPublisher>(
			    context_, [this] { return std::make_unique<flavor::CameraStreamSink>(context_); }));
		}
		return adapters;
	}

	SensorHub &sensors() { return sensors_; }

private:
	SensorHub sensors_;
	flavor::RosServerContext context_;
	plugin_utils::RosPluginAdapterFactory plugins_;
	bool publish_cameras_;
};

// Reads each source (file or topic) to text, then converts. ResolveInitialLoad cannot do this: it has no ROS context
// for topic sources.
InitialLoad ResolveBundleLoad(const std::string &modelfile, const DescriptionBundle &bundle)
{
	ResolvedDescriptionTexts texts;
	texts.urdf_text = ResolveDescriptionSourceToText(bundle.urdf);
	if (bundle.srdf.has_value()) {
		texts.srdf_text = ResolveDescriptionSourceToText(*bundle.srdf);
	}
	// Relative mesh paths resolve against the URDF's directory; a topic URDF has none, so the temp copies go to the
	// system temp directory.
	if (bundle.urdf.kind == DescriptionSource::Kind::kFile) {
		const std::filesystem::path urdf_dir = std::filesystem::path(bundle.urdf.path).parent_path();
		texts.base_dir                       = urdf_dir.empty() ? "." : urdf_dir.string();
	}
	return ConvertResolvedDescription(modelfile, texts, bundle);
}

StudioServerOptions ToServerOptions(const ServerParams &params, const std::string &admin_hash)
{
	StudioServerOptions options;
	// Studio still needs a display in its headless mode; it only hides the window.
	options.gfx_mode  = params.headless || params.no_render ? "opengl_headless" : "";
	options.modelfile = params.modelfile;
	options.bundle    = TryParseDescriptionBundleFromMap(params.bundle);
	if (options.bundle.has_value()) {
		options.resolve_initial_load = [modelfile = params.modelfile, bundle = *options.bundle] {
			return ResolveBundleLoad(modelfile, bundle);
		};
	}
	options.start_paused          = !params.unpause;
	options.eval_mode             = params.eval_mode;
	options.admin_hash            = admin_hash;
	options.sim_time_rewind       = params.sim_time_rewind;
	options.web_viewer            = params.web_viewer;
	options.allow_web_active      = params.allow_web_active;
	options.log_debug             = [](const std::string &msg) { MJR_DEBUG("[mujoco_ros studio] %s", msg.c_str()); };
	options.web_viewer->log_debug = options.log_debug;
	return options;
}

// `factory` is set by the plugin factory builder, which runs before on_ready.
void ApplyEmbedding(StudioServerOptions &options, const RosStudioEmbedding &embedding, ServerPluginFactory *&factory)
{
	options.handle_signals  = false;
	options.quit_requested  = embedding.quit_requested;
	options.on_quitting     = embedding.on_quitting;
	options.runtime_options = embedding.runtime_options;
	if (embedding.on_ready) {
		options.on_ready = [&embedding, &factory](StudioServerHandle &handle) {
			embedding.on_ready(handle, factory->sensors());
		};
	}
}

// How long quitting waits for a service call that is still running on the host.
constexpr std::chrono::seconds kServiceDrainTimeout(5);

// The services call into the Core, so they exist only between on_ready and on_quitting, while the handle is valid.
// Quitting first drains the calls already running, since a callback cannot be stopped from outside and would
// otherwise return through a destroyed Core. Service removal comes after, so it never waits on a blocked callback.
template <typename Services, typename Make>
void ServeWhileRunning(StudioServerOptions &options, std::unique_ptr<Services> &services, Make make)
{
	auto next_ready  = std::move(options.on_ready);
	options.on_ready = [&services, make, next_ready = std::move(next_ready)](StudioServerHandle &handle) {
		services = make(handle.core());
		if (next_ready) {
			next_ready(handle);
		}
	};
	auto next_quitting  = std::move(options.on_quitting);
	options.on_quitting = [&services, next_quitting = std::move(next_quitting)] {
		if (services && !services->Drain(kServiceDrainTimeout)) {
			// Continuing would let the stuck call touch a destroyed Core.
			MJR_ERROR("An attach/detach service call is still running %lld s after quit was requested; aborting to "
			          "avoid a use-after-free",
			          static_cast<long long>(kServiceDrainTimeout.count()));
			std::abort();
		}
		services.reset();
		if (next_quitting) {
			next_quitting();
		}
	};
}

#if MJR_ROS_VERSION == ROS_1

class ClockPublisher final : public middleware::ITimePublisher
{
public:
	// Latched so consumers that connect while the simulation is paused still get the current time.
	explicit ClockPublisher(ros::NodeHandle &nh) : pub_(nh.advertise<rosgraph_msgs::Clock>("/clock", 1, true)) {}
	void PublishSimTime(mjtNum sim_time) override
	{
		rosgraph_msgs::Clock msg;
		msg.clock = util::toRosTime(sim_time);
		pub_.publish(msg);
	}

private:
	ros::Publisher pub_;
};

class AttachDetachServices
{
public:
	AttachDetachServices(ros::NodeHandle &nh, middleware::MiddlewareCore &core)
	    : gate_(std::make_shared<AttachDetachGate>(core))
	    , attach_(nh.advertiseService("attach_model", &AttachDetachServices::Attach, this))
	    , detach_(nh.advertiseService("detach_body", &AttachDetachServices::Detach, this))
	{
	}

	/// See AttachDetachGate::Close.
	bool Drain(std::chrono::milliseconds timeout) { return gate_->Close(timeout); }

private:
	bool Attach(mujoco_ros_msgs::AttachModel::Request &req, mujoco_ros_msgs::AttachModel::Response &res)
	{
		const auto result      = gate_->AttachModel(req.admin_hash, req.parent_name, req.mjcf, req.model_path);
		res.success            = result.success;
		res.status_message     = result.status_message;
		res.attached_body_name = result.attached_body_name;
		return true;
	}
	bool Detach(mujoco_ros_msgs::DetachBody::Request &req, mujoco_ros_msgs::DetachBody::Response &res)
	{
		const auto result  = gate_->DetachBody(req.admin_hash, req.body_name);
		res.success        = result.success;
		res.status_message = result.status_message;
		return true;
	}

	std::shared_ptr<AttachDetachGate> gate_;
	ros::ServiceServer attach_;
	ros::ServiceServer detach_;
};

// nh.param would keep the default for a mistyped value and hide the configured listener.
template <typename T>
void ReadStrict(const ros::NodeHandle &nh, const std::string &key, T &value)
{
	if (nh.hasParam(key) && !nh.getParam(key, value)) {
		throw std::runtime_error(key + " has the wrong type");
	}
}

// getParam(int&) rounds a double (8080.7 becomes 8081) and reports success, so the XmlRpc type is checked.
void ReadStrict(const ros::NodeHandle &nh, const std::string &key, int &value)
{
	if (!nh.hasParam(key)) {
		return;
	}
	XmlRpc::XmlRpcValue raw;
	if (!nh.getParam(key, raw) || raw.getType() != XmlRpc::XmlRpcValue::TypeInt) {
		throw std::runtime_error(key + " has the wrong type");
	}
	value = static_cast<int>(raw);
}

} // namespace

web::WebViewerOptions ReadWebViewerOptions(const ros::NodeHandle &nh)
{
	web::WebViewerOptions web;
	ReadStrict(nh, "web_viewer/enable", web.enable);
	ReadStrict(nh, "web_viewer/bind_address", web.bind_address);
	ReadStrict(nh, "web_viewer/port", web.port);
	CheckPort(web.port);
	ReadStrict(nh, "web_viewer/dist_dir", web.dist_dir);
	ReadStrict(nh, "web_viewer/assets_dir", web.assets_dir);
	return web;
}

bool ReadAllowWebActive(const ros::NodeHandle &nh)
{
	bool allow = true;
	ReadStrict(nh, "web_viewer/allow_active", allow);
	return allow;
}

namespace {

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
	p.web_viewer       = ReadWebViewerOptions(nh);
	p.allow_web_active = ReadAllowWebActive(nh);
	p.has_initial_state =
	    nh.hasParam("initial_joint_positions/joint_map") || nh.hasParam("initial_joint_velocities/joint_map");
	return p;
}

} // namespace

StudioServerOptions ReadStudioServerOptions(const ros::NodeHandle &nh, const std::string &admin_hash)
{
	return ToServerOptions(ReadParams(nh), admin_hash);
}

int RunRosStudioServer(ros::NodeHandle &nh, const std::string &admin_hash, const RosStudioEmbedding *embedding)
{
	const ServerParams params = ReadParams(nh);
	RejectUnsupported(params);
	ros_one::RosConfigSource config(nh);
	ClockPublisher clock(nh);
	ServerPluginFactory *factory = nullptr;
	auto options                 = ToServerOptions(params, admin_hash);
	options.config_source        = &config;
	options.time_publisher       = &clock;
	options.plugin_factory       = [&nh, &params, &factory](middleware::MiddlewareCore &core,
                                                     rendering::OffscreenHost &offscreen) {
      auto built = std::make_unique<ServerPluginFactory>(PublishesCameras(params), core, offscreen, nh);
      factory    = built.get();
      return built;
	};
	if (embedding != nullptr) {
		ApplyEmbedding(options, *embedding, factory);
	}
	std::unique_ptr<AttachDetachServices> services;
	ServeWhileRunning(options, services, [&nh](middleware::MiddlewareCore &core) {
		return std::make_unique<AttachDetachServices>(nh, core);
	});
	LogWebViewerUrl(options);
	return RunStudioServer(options);
}

#else // MJR_ROS_VERSION == ROS_2

class ClockPublisher final : public middleware::ITimePublisher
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
		msg.clock = util::toRosTime(sim_time);
		pub_->publish(msg);
	}

private:
	rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr pub_;
};

class AttachDetachServices
{
public:
	AttachDetachServices(rclcpp::Node &node, middleware::MiddlewareCore &core)
	    : gate_(std::make_shared<AttachDetachGate>(core))
	{
		using mujoco_ros_msgs::srv::AttachModel;
		using mujoco_ros_msgs::srv::DetachBody;
		// The callbacks own the gate, so one still running when the services are removed stays valid.
		attach_ = node.create_service<AttachModel>(
		    "~/attach_model",
		    [gate = gate_](const std::shared_ptr<AttachModel::Request> req, std::shared_ptr<AttachModel::Response> res) {
			    const auto result       = gate->AttachModel(req->admin_hash, req->parent_name, req->mjcf, req->model_path);
			    res->success            = result.success;
			    res->status_message     = result.status_message;
			    res->attached_body_name = result.attached_body_name;
		    });
		detach_ = node.create_service<DetachBody>(
		    "~/detach_body",
		    [gate = gate_](const std::shared_ptr<DetachBody::Request> req, std::shared_ptr<DetachBody::Response> res) {
			    const auto result   = gate->DetachBody(req->admin_hash, req->body_name);
			    res->success        = result.success;
			    res->status_message = result.status_message;
		    });
	}

	/// See AttachDetachGate::Close.
	bool Drain(std::chrono::milliseconds timeout) { return gate_->Close(timeout); }

private:
	std::shared_ptr<AttachDetachGate> gate_;
	rclcpp::Service<mujoco_ros_msgs::srv::AttachModel>::SharedPtr attach_;
	rclcpp::Service<mujoco_ros_msgs::srv::DetachBody>::SharedPtr detach_;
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

} // namespace

web::WebViewerOptions ReadWebViewerOptions(const rclcpp::Node &node)
{
	web::WebViewerOptions web;
	ReadParam(node, "web_viewer.enable", web.enable);
	ReadParam(node, "web_viewer.bind_address", web.bind_address);
	std::int64_t port = web.port;
	ReadParam(node, "web_viewer.port", port);
	CheckPort(port);
	web.port = static_cast<int>(port);
	ReadParam(node, "web_viewer.dist_dir", web.dist_dir);
	ReadParam(node, "web_viewer.assets_dir", web.assets_dir);
	return web;
}

bool ReadAllowWebActive(const rclcpp::Node &node)
{
	bool allow = true;
	ReadParam(node, "web_viewer.allow_active", allow);
	return allow;
}

namespace {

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
	p.web_viewer        = ReadWebViewerOptions(node);
	p.allow_web_active  = ReadAllowWebActive(node);
	p.has_initial_state = !node.list_parameters({ "initial_joint_states", "initial_joint_velocities" }, 0).names.empty();
	return p;
}

} // namespace

StudioServerOptions ReadStudioServerOptions(const rclcpp::Node &node, const std::string &admin_hash)
{
	return ToServerOptions(ReadParams(node), admin_hash);
}

int RunRosStudioServer(const rclcpp::Node::SharedPtr &node, const std::shared_ptr<rclcpp::Executor> &executor,
                       const std::string &admin_hash, const RosStudioEmbedding *embedding)
{
	const ServerParams params = ReadParams(*node);
	RejectUnsupported(params);
	ros_two::RosConfigSource config(*node);
	ClockPublisher clock(*node);
	ServerPluginFactory *factory = nullptr;
	auto options                 = ToServerOptions(params, admin_hash);
	options.config_source        = &config;
	options.time_publisher       = &clock;
	options.plugin_factory       = [&node, &executor, &params, &factory](middleware::MiddlewareCore &core,
                                                                  rendering::OffscreenHost &offscreen) {
      auto built = std::make_unique<ServerPluginFactory>(PublishesCameras(params), core, offscreen, *node, executor);
      factory    = built.get();
      return built;
	};
	if (embedding != nullptr) {
		ApplyEmbedding(options, *embedding, factory);
	}
	std::unique_ptr<AttachDetachServices> services;
	ServeWhileRunning(options, services, [&node](middleware::MiddlewareCore &core) {
		return std::make_unique<AttachDetachServices>(*node, core);
	});
	LogWebViewerUrl(options);
	return RunStudioServer(options);
}

#endif

std::string WebViewerUrl(const std::string &bind_address, int port)
{
	std::string host = bind_address;
	if (bind_address == "0.0.0.0" || bind_address == "::") {
		char name[HOST_NAME_MAX + 1] = {};
		if (gethostname(name, sizeof(name) - 1) != 0) {
			throw std::runtime_error(std::string("cannot read the hostname for the web viewer address: ") +
			                         std::strerror(errno));
		}
		host = name;
	} else if (bind_address.find(':') != std::string::npos) {
		host = "[" + bind_address + "]";
	}
	return "http://" + host + ":" + std::to_string(port) + "/";
}

} // namespace mujoco_ros::studio
