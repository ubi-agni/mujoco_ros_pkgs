#include <mujoco_nexus/ros/studio/ros_studio_server.hpp>

#include <mujoco_nexus/core_log.hpp>
#include <mujoco_nexus/description_bundle.hpp>
#include <mujoco_nexus/ros/logging.hpp>
#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/ros/offscreen_camera_publisher.hpp>
#include <mujoco_nexus/studio/attach_detach_service.hpp>
#include <mujoco_nexus/studio/description_prepare.hpp>
#include <mujoco_nexus/ros/studio/description_source_resolve.hpp>
#include <mujoco_nexus/studio/control_api_service.hpp>
#include <mujoco_nexus/ros/util.hpp>

#include "web_viewer_params.hpp"

#if MJR_ROS_VERSION == ROS_1
#include <mujoco_nexus/ros/ros_one/camera_stream_sink.hpp>
#include <mujoco_nexus/ros/ros_one/middleware_ports.hpp>
#include <mujoco_nexus/ros/ros_one/plugin_utils.hpp>
#include <mujoco_nexus/ros/ros_one/server_context.hpp>
#include <mujoco_ros_msgs/AttachModel.h>
#include <mujoco_ros_msgs/DetachBody.h>
#include <actionlib/server/simple_action_server.h>
#include <mujoco_ros_msgs/SetPause.h>
#include <mujoco_ros_msgs/Reload.h>
#include <mujoco_ros_msgs/ReloadWorld.h>
#include <mujoco_ros_msgs/SetFloat.h>
#include <mujoco_ros_msgs/GetStateUint.h>
#include <mujoco_ros_msgs/SetGravity.h>
#include <mujoco_ros_msgs/GetGravity.h>
#include <mujoco_ros_msgs/SetBodyState.h>
#include <mujoco_ros_msgs/GetBodyState.h>
#include <mujoco_ros_msgs/SetGeomProperties.h>
#include <mujoco_ros_msgs/GetGeomProperties.h>
#include <mujoco_ros_msgs/SetEqualityConstraintParameters.h>
#include <mujoco_ros_msgs/GetEqualityConstraintParameters.h>
#include <mujoco_ros_msgs/GetSimInfo.h>
#include <mujoco_ros_msgs/GetPluginStats.h>
#include <mujoco_ros_msgs/StepAction.h>
#include <std_srvs/Empty.h>
#include <rosgraph_msgs/Clock.h>
#else
#include <mujoco_nexus/ros/ros_two/camera_stream_sink.hpp>
#include <mujoco_nexus/ros/ros_two/middleware_ports.hpp>
#include <mujoco_nexus/ros/ros_two/plugin_utils.hpp>
#include <mujoco_nexus/ros/ros_two/server_context.hpp>
#include <mujoco_ros_msgs/srv/attach_model.hpp>
#include <mujoco_ros_msgs/srv/detach_body.hpp>
#include <mujoco_ros_msgs/action/step.hpp>
#include <mujoco_ros_msgs/srv/set_pause.hpp>
#include <mujoco_ros_msgs/srv/reload.hpp>
#include <mujoco_ros_msgs/srv/reload_world.hpp>
#include <mujoco_ros_msgs/srv/set_float.hpp>
#include <mujoco_ros_msgs/srv/get_state_uint.hpp>
#include <mujoco_ros_msgs/srv/set_gravity.hpp>
#include <mujoco_ros_msgs/srv/get_gravity.hpp>
#include <mujoco_ros_msgs/srv/set_body_state.hpp>
#include <mujoco_ros_msgs/srv/get_body_state.hpp>
#include <mujoco_ros_msgs/srv/set_geom_properties.hpp>
#include <mujoco_ros_msgs/srv/get_geom_properties.hpp>
#include <mujoco_ros_msgs/srv/set_equality_constraint_parameters.hpp>
#include <mujoco_ros_msgs/srv/get_equality_constraint_parameters.hpp>
#include <mujoco_ros_msgs/srv/get_sim_info.hpp>
#include <mujoco_ros_msgs/srv/get_plugin_stats.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_srvs/srv/empty.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#endif

#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <cerrno>
#include <climits>
#include <cstring>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace mujoco_nexus::ros::studio {

using namespace mujoco_nexus::studio;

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
	                                     "description.world_frame",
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
	int num_mj_threads    = 1;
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

// Middleware Core and Robot Description Converter lines go to the ROS logger while a server runs, so the ROS
// logger level filters them; after the last one they return to the stderr default. The route is process-global and
// a refused overlapping server also holds it for its short life, so it is counted rather than owned.
std::mutex core_log_route_mutex;
int core_log_route_users = 0;

class CoreLogToRos
{
public:
	CoreLogToRos()
	{
		const std::lock_guard<std::mutex> lock(core_log_route_mutex);
		if (core_log_route_users++ > 0) {
			return;
		}
		SetCoreLogSink([](CoreLogLevel level, const std::string &message) {
			switch (level) {
				case CoreLogLevel::Debug:
					MJR_DEBUG("%s", message.c_str());
					break;
				case CoreLogLevel::Info:
					MJR_INFO("%s", message.c_str());
					break;
				case CoreLogLevel::Warn:
					MJR_WARN("%s", message.c_str());
					break;
			}
		});
		SetCoreLogDebugEnabled(true);
	}
	~CoreLogToRos()
	{
		const std::lock_guard<std::mutex> lock(core_log_route_mutex);
		if (--core_log_route_users > 0) {
			return;
		}
		SetCoreLogDebugEnabled(false);
		SetCoreLogSink({});
	}
	CoreLogToRos(const CoreLogToRos &)            = delete;
	CoreLogToRos &operator=(const CoreLogToRos &) = delete;
};

#if MJR_ROS_VERSION == ROS_1
namespace flavor = mujoco_nexus::ros::ros_one;
#else
namespace flavor = mujoco_nexus::ros::ros_two;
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
	// Headless uses Vulkan without a window, so it needs no display server but a Vulkan driver (GPU or lavapipe).
	const bool headless = params.headless || params.no_render;
	options.gfx_mode    = headless ? "vulkan_software" : "";
	// Headless without camera planes has no frame consumer: no Filament, no Vulkan driver.
	options.render_backend = !headless || PublishesCameras(params);
	options.modelfile      = params.modelfile;
	options.bundle         = TryParseDescriptionBundleFromMap(params.bundle);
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
	options.num_mj_threads        = params.num_mj_threads;
	options.log_debug             = [](const std::string &msg) { MJR_DEBUG("[mujoco_ros studio] %s", msg.c_str()); };
	options.web_viewer->log_debug = options.log_debug;
	return options;
}

void WarnNumMjThreads(int num_mj_threads)
{
	MJR_WARN("The 'num_mj_threads' parameter, exposed by the 'mujoco_threads' launch argument, is deprecated. "
	         "It only sizes MuJoCo's internal engine threadpool (mju_threadpool); plugins, e.g. the laser, run "
	         "serially.");
	if (num_mj_threads > 1) {
		MJR_WARN("Using more than one MuJoCo thread can increase CPU usage because MuJoCo worker threads "
		         "busy-wait. See https://github.com/google-deepmind/mujoco/pull/2746");
	}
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
			MJR_ERROR("A service call is still running %lld s after quit was requested; aborting to avoid a "
			          "use-after-free",
			          static_cast<long long>(kServiceDrainTimeout.count()));
			std::abort();
		}
		services.reset();
		if (next_quitting) {
			next_quitting();
		}
	};
}

// The simulation service bodies, shared by both flavors: the message layouts are identical, so they are templates over
// the request and response types, and each flavor only decides how a service is advertised. A refusal always reaches
// the caller as success=false with the reason where the message has room for it; the others are logged.
template <class MsgPose>
mujoco_nexus::studio::Pose ToApiPose(const MsgPose &pose)
{
	mujoco_nexus::studio::Pose out;
	out.position    = { pose.position.x, pose.position.y, pose.position.z };
	out.orientation = mujoco_nexus::studio::Quaternion::FromXYZW(pose.orientation.x, pose.orientation.y,
	                                                             pose.orientation.z, pose.orientation.w);
	return out;
}

template <class MsgPose>
void FromApiPose(const mujoco_nexus::studio::Pose &in, MsgPose &pose)
{
	pose.position.x    = in.position[0];
	pose.position.y    = in.position[1];
	pose.position.z    = in.position[2];
	pose.orientation.x = in.orientation.x();
	pose.orientation.y = in.orientation.y();
	pose.orientation.z = in.orientation.z();
	pose.orientation.w = in.orientation.w();
}

template <class Msg>
EqParameters ToEqParameters(const Msg &msg)
{
	EqParameters out;
	out.name        = msg.name;
	out.type        = msg.type.value;
	out.active      = msg.active;
	const auto &s   = msg.solver_parameters;
	out.solver      = { s.dmin, s.dmax, s.width, s.midpoint, s.power, s.timeconst, s.dampratio };
	out.element1    = msg.element1;
	out.element2    = msg.element2;
	out.torquescale = msg.torquescale;
	out.anchor      = { msg.anchor.x, msg.anchor.y, msg.anchor.z };
	out.relpose     = ToApiPose(msg.relpose);
	out.polycoef.assign(msg.polycoef.begin(), msg.polycoef.end());
	return out;
}

template <class Msg>
void FromEqParameters(const EqParameters &in, Msg &msg)
{
	msg.name                        = in.name;
	msg.type.value                  = static_cast<decltype(msg.type.value)>(in.type);
	msg.active                      = in.active;
	msg.solver_parameters.dmin      = in.solver[0];
	msg.solver_parameters.dmax      = in.solver[1];
	msg.solver_parameters.width     = in.solver[2];
	msg.solver_parameters.midpoint  = in.solver[3];
	msg.solver_parameters.power     = in.solver[4];
	msg.solver_parameters.timeconst = in.solver[5];
	msg.solver_parameters.dampratio = in.solver[6];
	msg.element1                    = in.element1;
	msg.element2                    = in.element2;
	msg.torquescale                 = in.torquescale;
	msg.anchor.x                    = in.anchor[0];
	msg.anchor.y                    = in.anchor[1];
	msg.anchor.z                    = in.anchor[2];
	FromApiPose(in.relpose, msg.relpose);
	msg.polycoef.assign(in.polycoef.begin(), in.polycoef.end());
}

class ServiceBodies
{
public:
	using JointStatesReader = std::function<InitialJointStates()>;

	ServiceBodies(std::shared_ptr<ControlApiGate> gate, JointStatesReader read_joint_states)
	    : gate_(std::move(gate)), read_joint_states_(std::move(read_joint_states))
	{
	}

	ControlApiGate &gate() { return *gate_; }

	template <class Req, class Res>
	bool SetPause(const Req &req, Res &res)
	{
		const auto out = gate().Run(
		    [&](middleware::MiddlewareCore &core) { return HandleSetPause(core, req.paused, req.admin_hash); });
		res.success = Report("set_pause", out);
		return true;
	}

	// std_srvs/Empty cannot carry a refusal, so the service call itself fails where the flavor can say so.
	template <class Req, class Res>
	bool Reset(const Req &, Res &)
	{
		return Report("reset", gate().Run([](middleware::MiddlewareCore &core) { return HandleReset(core); }));
	}

	template <class Req, class Res>
	bool Shutdown(const Req &, Res &)
	{
		return Report("shutdown", gate().Run([](middleware::MiddlewareCore &core) { return HandleShutdown(core); }));
	}

	template <class Req, class Res>
	bool Reload(const Req &req, Res &res)
	{
		const auto out =
		    gate().Run([&](middleware::MiddlewareCore &core) { return HandleReload(core, req.model, req.admin_hash); });
		res.success        = out.success;
		res.status_message = out.message;
		return true;
	}

	template <class Req, class Res>
	bool ReloadWorld(const Req &req, Res &res)
	{
		const auto out     = gate().Run([&](middleware::MiddlewareCore &core) {
         return HandleReloadWorld(core, req.model, req.admin_hash, req.set_pose, ToApiPose(req.pose));
      });
		res.success        = out.success;
		res.status_message = out.message;
		return true;
	}

	template <class Req, class Res>
	bool SetRtFactor(const Req &req, Res &res)
	{
		const auto out = gate().Run(
		    [&](middleware::MiddlewareCore &core) { return HandleSetRealTimeFactor(core, req.value, req.admin_hash); });
		res.success = Report("set_rt_factor", out);
		return true;
	}

	template <class Req, class Res>
	bool LoadInitialJointStates(const Req &, Res &)
	{
		ServiceOutcome out;
		try {
			// Read per call so the latest parameters apply, and outside the gate: a read must not hold up quitting.
			const InitialJointStates states = read_joint_states_();
			out = gate().Run([&](middleware::MiddlewareCore &core) { return HandleLoadInitialJointStates(core, states); });
		} catch (const std::exception &e) {
			out.message = e.what();
		}
		return Report("load_initial_joint_states", out);
	}

	template <class Req, class Res>
	bool SetGravity(const Req &req, Res &res)
	{
		const auto out     = gate().Run([&](middleware::MiddlewareCore &core) {
         return HandleSetGravity(core, { req.gravity[0], req.gravity[1], req.gravity[2] }, req.admin_hash);
      });
		res.success        = out.success;
		res.status_message = out.message;
		return true;
	}

	template <class Req, class Res>
	bool GetGravity(const Req &req, Res &res)
	{
		const auto out =
		    gate().Run([&](middleware::MiddlewareCore &core) { return HandleGetGravity(core, req.admin_hash); });
		res.success        = out.success;
		res.status_message = out.message;
		for (std::size_t i = 0; i < 3; ++i) {
			res.gravity[i] = out.gravity[i];
		}
		return true;
	}

	template <class Req, class Res>
	bool SetBodyState(const Req &req, Res &res)
	{
		BodyStateRequest request;
		request.name        = req.state.name;
		request.pose_frame  = req.state.pose.header.frame_id;
		request.twist_frame = req.state.twist.header.frame_id;
		request.pose        = ToApiPose(req.state.pose.pose);
		const auto &twist   = req.state.twist.twist;
		request.twist       = { twist.linear.x,  twist.linear.y,  twist.linear.z,
			                     twist.angular.x, twist.angular.y, twist.angular.z };
		request.mass        = req.state.mass;
		request.set_pose    = req.set_pose;
		request.set_twist   = req.set_twist;
		request.set_mass    = req.set_mass;
		request.reset_qpos  = req.reset_qpos;
		const auto out      = gate().Run(
          [&](middleware::MiddlewareCore &core) { return HandleSetBodyState(core, request, req.admin_hash); });
		res.success        = out.success;
		res.status_message = out.message;
		return true;
	}

	template <class Req, class Res>
	bool GetBodyState(const Req &req, Res &res)
	{
		const auto out = gate().Run(
		    [&](middleware::MiddlewareCore &core) { return HandleGetBodyState(core, req.name, req.admin_hash); });
		res.success        = out.success;
		res.status_message = out.message;
		if (out.success) {
			res.state.name                 = out.name;
			res.state.pose.header.frame_id = "world";
			FromApiPose(out.pose, res.state.pose.pose);
			res.state.twist.header.frame_id = "world";
			auto &twist                     = res.state.twist.twist;
			twist.linear.x                  = out.twist[0];
			twist.linear.y                  = out.twist[1];
			twist.linear.z                  = out.twist[2];
			twist.angular.x                 = out.twist[3];
			twist.angular.y                 = out.twist[4];
			twist.angular.z                 = out.twist[5];
			res.state.mass                  = static_cast<float>(out.mass);
		}
		return true;
	}

	template <class Req, class Res>
	bool SetGeomProperties(const Req &req, Res &res)
	{
		const auto &p = req.properties;
		GeomPropertiesRequest request;
		request.name         = p.name;
		request.type         = p.type.value;
		request.body_mass    = p.body_mass;
		request.friction     = { p.friction_slide, p.friction_spin, p.friction_roll };
		request.size         = { p.size_0, p.size_1, p.size_2 };
		request.set_type     = req.set_type;
		request.set_mass     = req.set_mass;
		request.set_friction = req.set_friction;
		request.set_size     = req.set_size;
		const auto out       = gate().Run(
          [&](middleware::MiddlewareCore &core) { return HandleSetGeomProperties(core, request, req.admin_hash); });
		res.success        = out.success;
		res.status_message = out.message;
		return true;
	}

	template <class Req, class Res>
	bool GetGeomProperties(const Req &req, Res &res)
	{
		const auto out     = gate().Run([&](middleware::MiddlewareCore &core) {
         return HandleGetGeomProperties(core, req.geom_name, req.admin_hash);
      });
		res.success        = out.success;
		res.status_message = out.message;
		if (out.success) {
			auto &p          = res.properties;
			p.name           = out.name;
			p.type.value     = static_cast<decltype(p.type.value)>(out.type);
			p.body_mass      = static_cast<float>(out.body_mass);
			p.friction_slide = static_cast<float>(out.friction[0]);
			p.friction_spin  = static_cast<float>(out.friction[1]);
			p.friction_roll  = static_cast<float>(out.friction[2]);
			p.size_0         = static_cast<float>(out.size[0]);
			p.size_1         = static_cast<float>(out.size[1]);
			p.size_2         = static_cast<float>(out.size[2]);
		}
		return true;
	}

	template <class Req, class Res>
	bool SetEqConstraints(const Req &req, Res &res)
	{
		std::vector<EqParameters> parameters;
		parameters.reserve(req.parameters.size());
		for (const auto &msg : req.parameters) {
			parameters.push_back(ToEqParameters(msg));
		}
		const auto out = gate().Run(
		    [&](middleware::MiddlewareCore &core) { return HandleSetEqConstraints(core, parameters, req.admin_hash); });
		res.success        = out.success;
		res.status_message = out.message;
		return true;
	}

	template <class Req, class Res>
	bool GetEqConstraints(const Req &req, Res &res)
	{
		const std::vector<std::string> names(req.names.begin(), req.names.end());
		const auto out = gate().Run(
		    [&](middleware::MiddlewareCore &core) { return HandleGetEqConstraints(core, names, req.admin_hash); });
		res.success        = out.success;
		res.status_message = out.message;
		for (const auto &parameters : out.parameters) {
			FromEqParameters(parameters, res.parameters.emplace_back());
		}
		return true;
	}

	template <class Req, class Res>
	bool GetSimInfo(const Req &, Res &res)
	{
		const auto out = gate().Run([](middleware::MiddlewareCore &core) { return HandleGetSimInfo(core); });
		if (!Report("get_sim_info", out)) {
			// The response has no failure field; a default one would read as an idle, invalid model.
			return false;
		}
		auto &state                     = res.state;
		state.model_path                = out.info.model_path;
		state.model_valid               = out.info.model_valid;
		state.load_count                = static_cast<decltype(state.load_count)>(out.info.load_count);
		state.loading_state.value       = static_cast<decltype(state.loading_state.value)>(out.info.loading_state);
		state.loading_state.description = out.info.loading_description;
		state.paused                    = out.info.paused;
		state.pending_sim_steps         = static_cast<decltype(state.pending_sim_steps)>(out.info.pending_sim_steps);
		state.rt_measured               = out.info.rt_measured;
		state.rt_setting                = out.info.rt_setting;
		return true;
	}

	template <class Req, class Res>
	bool GetLoadingState(const Req &, Res &res)
	{
		const auto out = gate().Run([](middleware::MiddlewareCore &core) { return HandleGetLoadingState(core); });
		if (!Report("get_loading_request_state", out)) {
			return false;
		}
		res.state.value       = static_cast<decltype(res.state.value)>(out.value);
		res.state.description = out.description;
		return true;
	}

	template <class Req, class Res>
	bool GetPluginStats(const Req &, Res &res)
	{
		const auto out = gate().Run([](middleware::MiddlewareCore &core) { return HandleGetPluginStats(core); });
		if (!Report("get_plugin_stats", out)) {
			return false;
		}
		for (const auto &stat : out.stats) {
			auto &msg                   = res.stats.emplace_back();
			msg.plugin_type             = stat.type;
			msg.load_time               = static_cast<float>(stat.load_time);
			msg.reset_time              = static_cast<float>(stat.reset_time);
			msg.ema_steptime_control    = static_cast<float>(stat.ema_steptime_control);
			msg.ema_steptime_passive    = static_cast<float>(stat.ema_steptime_passive);
			msg.ema_steptime_render     = static_cast<float>(stat.ema_steptime_render);
			msg.ema_steptime_last_stage = static_cast<float>(stat.ema_steptime_last_stage);
		}
		return true;
	}

private:
	static bool Report(const char *service, const ServiceOutcome &out)
	{
		if (!out.success) {
			MJR_ERROR("%s was refused: %s", service, out.message.c_str());
		}
		return out.success;
	}

	std::shared_ptr<ControlApiGate> gate_;
	JointStatesReader read_joint_states_;
};

// Runs step goals off the executor thread: a goal blocks until the steps are done, and the executor must stay free
// to deliver the cancel request that ends it early.
class StepWorkers
{
public:
	~StepWorkers() { Join(); }

	/// False once joined: the owner is shutting down and starts no more work.
	bool Start(std::function<void()> work)
	{
		std::lock_guard<std::mutex> lock(mutex_);
		if (closed_) {
			return false;
		}
		for (auto it = workers_.begin(); it != workers_.end();) {
			if (it->done->load()) {
				it->thread.join();
				it = workers_.erase(it);
			} else {
				++it;
			}
		}
		auto done = std::make_shared<std::atomic<bool>>(false);
		workers_.push_back(Worker{ std::thread([work = std::move(work), done] {
			                           work();
			                           done->store(true);
		                           }),
		                           done });
		return true;
	}

	void Join()
	{
		std::list<Worker> workers;
		{
			std::lock_guard<std::mutex> lock(mutex_);
			closed_ = true;
			workers.swap(workers_);
		}
		for (auto &worker : workers) {
			worker.thread.join();
		}
	}

private:
	struct Worker
	{
		std::thread thread;
		std::shared_ptr<std::atomic<bool>> done;
	};

	std::mutex mutex_;
	bool closed_ = false;
	std::list<Worker> workers_;
};

#if MJR_ROS_VERSION == ROS_1

class ClockPublisher final : public mujoco_nexus::middleware::ITimePublisher
{
public:
	// Latched so consumers that connect while the simulation is paused still get the current time.
	explicit ClockPublisher(::ros::NodeHandle &nh) : pub_(nh.advertise<rosgraph_msgs::Clock>("/clock", 1, true)) {}
	void PublishSimTime(mjtNum sim_time) override
	{
		rosgraph_msgs::Clock msg;
		msg.clock = util::toRosTime(sim_time);
		pub_.publish(msg);
	}

private:
	::ros::Publisher pub_;
};

class AttachDetachServices
{
public:
	AttachDetachServices(::ros::NodeHandle &nh, std::shared_ptr<ControlApiGate> gate)
	    : gate_(std::move(gate))
	    , attach_(nh.advertiseService("attach_model", &AttachDetachServices::Attach, this))
	    , detach_(nh.advertiseService("detach_body", &AttachDetachServices::Detach, this))
	{
	}

	/// See ControlApiGate::Close.
	bool Drain(std::chrono::milliseconds timeout) { return gate_->Close(timeout); }

private:
	bool Attach(mujoco_ros_msgs::AttachModel::Request &req, mujoco_ros_msgs::AttachModel::Response &res)
	{
		const auto result      = gate_->Run([&](middleware::MiddlewareCore &core) {
         return HandleAttachModel(core, req.admin_hash, req.parent_name, req.mjcf, req.model_path);
      });
		res.success            = result.success;
		res.status_message     = result.message;
		res.attached_body_name = result.attached_body_name;
		return true;
	}
	bool Detach(mujoco_ros_msgs::DetachBody::Request &req, mujoco_ros_msgs::DetachBody::Response &res)
	{
		const auto result = gate_->Run(
		    [&](middleware::MiddlewareCore &core) { return HandleDetachBody(core, req.admin_hash, req.body_name); });
		res.success        = result.success;
		res.status_message = result.message;
		return true;
	}

	std::shared_ptr<ControlApiGate> gate_;
	::ros::ServiceServer attach_;
	::ros::ServiceServer detach_;
};

std::map<std::string, std::vector<double>> ReadJointMap(const ::ros::NodeHandle &nh, const std::string &key)
{
	std::map<std::string, std::vector<double>> joints;
	if (!nh.hasParam(key)) {
		return joints;
	}
	// Values are strings of space-separated numbers so that one-axis joints survive the parameter server's typing.
	std::map<std::string, std::string> raw;
	if (!nh.getParam(key, raw)) {
		throw std::runtime_error(key + " must map joint names to strings of space-separated numbers");
	}
	for (const auto &[name, text] : raw) {
		std::istringstream stream(text);
		std::vector<double> values;
		double value = 0.0;
		while (stream >> value) {
			values.push_back(value);
		}
		if (!stream.eof() || values.empty()) {
			throw std::runtime_error(key + ": joint '" + name + "' has the unreadable value '" + text + "'");
		}
		joints[name] = std::move(values);
	}
	return joints;
}

InitialJointStates ReadInitialJointStates(const ::ros::NodeHandle &nh)
{
	InitialJointStates states;
	states.positions  = ReadJointMap(nh, "initial_joint_positions/joint_map");
	states.velocities = ReadJointMap(nh, "initial_joint_velocities/joint_map");
	return states;
}

#define MJR_SERVE(Type, name, method)                                     \
	servers_.push_back(nh.advertiseService<Type::Request, Type::Response>( \
	    name, boost::function<bool(Type::Request &, Type::Response &)>(    \
	              [bodies = bodies_](Type::Request &req, Type::Response &res) { return bodies->method(req, res); })))

class SimulationServices
{
public:
	SimulationServices(::ros::NodeHandle &nh, std::shared_ptr<ControlApiGate> gate)
	    : bodies_(std::make_shared<ServiceBodies>(std::move(gate), [nh] { return ReadInitialJointStates(nh); }))
	{
		MJR_SERVE(mujoco_ros_msgs::SetPause, "set_pause", SetPause);
		MJR_SERVE(std_srvs::Empty, "reset", Reset);
		MJR_SERVE(std_srvs::Empty, "shutdown", Shutdown);
		MJR_SERVE(mujoco_ros_msgs::Reload, "reload", Reload);
		MJR_SERVE(mujoco_ros_msgs::ReloadWorld, "reload_world", ReloadWorld);
		MJR_SERVE(mujoco_ros_msgs::SetFloat, "set_rt_factor", SetRtFactor);
		MJR_SERVE(std_srvs::Empty, "load_initial_joint_states", LoadInitialJointStates);
		MJR_SERVE(mujoco_ros_msgs::SetGravity, "set_gravity", SetGravity);
		MJR_SERVE(mujoco_ros_msgs::GetGravity, "get_gravity", GetGravity);
		MJR_SERVE(mujoco_ros_msgs::SetBodyState, "set_body_state", SetBodyState);
		MJR_SERVE(mujoco_ros_msgs::GetBodyState, "get_body_state", GetBodyState);
		MJR_SERVE(mujoco_ros_msgs::SetGeomProperties, "set_geom_properties", SetGeomProperties);
		MJR_SERVE(mujoco_ros_msgs::GetGeomProperties, "get_geom_properties", GetGeomProperties);
		MJR_SERVE(mujoco_ros_msgs::SetEqualityConstraintParameters, "set_eq_constraint_parameters", SetEqConstraints);
		MJR_SERVE(mujoco_ros_msgs::GetEqualityConstraintParameters, "get_eq_constraint_parameters", GetEqConstraints);
		MJR_SERVE(mujoco_ros_msgs::GetSimInfo, "get_sim_info", GetSimInfo);
		MJR_SERVE(mujoco_ros_msgs::GetStateUint, "get_loading_request_state", GetLoadingState);
		MJR_SERVE(mujoco_ros_msgs::GetPluginStats, "get_plugin_stats", GetPluginStats);
		step_ = std::make_unique<actionlib::SimpleActionServer<mujoco_ros_msgs::StepAction>>(
		    nh, "step", [this](const mujoco_ros_msgs::StepGoalConstPtr &goal) { OnStepGoal(*goal); }, false);
		step_->start();
	}

	/// See ControlApiGate::Close.
	bool Drain(std::chrono::milliseconds timeout) { return bodies_->gate().Close(timeout); }

private:
	void OnStepGoal(const mujoco_ros_msgs::StepGoal &goal)
	{
		const auto out = bodies_->gate().Run([&](middleware::MiddlewareCore &core) {
			return HandleStep(
			    core, goal.num_steps, [this] { return step_->isPreemptRequested() || !::ros::ok(); },
			    [this](unsigned left) {
				    mujoco_ros_msgs::StepFeedback feedback;
				    feedback.steps_left = static_cast<std::uint16_t>(left);
				    step_->publishFeedback(feedback);
			    });
		});
		mujoco_ros_msgs::StepResult result;
		result.success = out.status == StepResult::Status::kSucceeded;
		switch (out.status) {
			case StepResult::Status::kSucceeded:
				step_->setSucceeded(result);
				break;
			case StepResult::Status::kCancelled:
				step_->setPreempted(result, out.message);
				break;
			case StepResult::Status::kRejected:
				MJR_ERROR("step was refused: %s", out.message.c_str());
				step_->setAborted(result, out.message);
				break;
		}
	}

	std::shared_ptr<ServiceBodies> bodies_;
	std::vector<::ros::ServiceServer> servers_;
	// Last, so its execute thread stops before anything that thread uses goes away.
	std::unique_ptr<actionlib::SimpleActionServer<mujoco_ros_msgs::StepAction>> step_;
};
#undef MJR_SERVE

class StudioServices
{
public:
	StudioServices(::ros::NodeHandle &nh, middleware::MiddlewareCore &core)
	    : gate_(std::make_shared<ControlApiGate>(core)), attach_(nh, gate_), simulation_(nh, gate_)
	{
	}

	bool Drain(std::chrono::milliseconds timeout)
	{
		const bool attach_drained     = attach_.Drain(timeout);
		const bool simulation_drained = simulation_.Drain(timeout);
		return attach_drained && simulation_drained;
	}

private:
	// One gate for every service: a single drain and a single "host is shutting down" answer.
	std::shared_ptr<ControlApiGate> gate_;
	AttachDetachServices attach_;
	SimulationServices simulation_;
};

// nh.param would keep the default for a mistyped value and hide the configured listener.
template <typename T>
void ReadStrict(const ::ros::NodeHandle &nh, const std::string &key, T &value)
{
	if (nh.hasParam(key) && !nh.getParam(key, value)) {
		throw std::runtime_error(key + " has the wrong type");
	}
}

// getParam(int&) rounds a double (8080.7 becomes 8081) and reports success, so the XmlRpc type is checked.
void ReadStrict(const ::ros::NodeHandle &nh, const std::string &key, int &value)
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

web::WebViewerOptions ReadWebViewerOptions(const ::ros::NodeHandle &nh)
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

bool ReadAllowWebActive(const ::ros::NodeHandle &nh)
{
	bool allow = true;
	ReadStrict(nh, "web_viewer/allow_active", allow);
	return allow;
}

namespace {

ServerParams ReadParams(const ::ros::NodeHandle &nh)
{
	ServerParams p;
	nh.param("eval_mode", p.eval_mode, p.eval_mode);
	nh.param("unpause", p.unpause, p.unpause);
	nh.param("headless", p.headless, p.headless);
	nh.param("no_render", p.no_render, p.no_render);
	nh.param("wait_for_xml", p.wait_for_xml, p.wait_for_xml);
	nh.param("render_offscreen", p.render_offscreen, p.render_offscreen);
	nh.param("num_steps", p.num_steps, p.num_steps);
	nh.param("num_mj_threads", p.num_mj_threads, p.num_mj_threads);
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

StudioServerOptions ReadStudioServerOptions(const ::ros::NodeHandle &nh, const std::string &admin_hash)
{
	return ToServerOptions(ReadParams(nh), admin_hash);
}

int RunRosStudioServer(::ros::NodeHandle &nh, const std::string &admin_hash, const RosStudioEmbedding *embedding)
{
	const CoreLogToRos core_log;
	const ServerParams params = ReadParams(nh);
	RejectUnsupported(params);
	WarnNumMjThreads(params.num_mj_threads);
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
	std::unique_ptr<StudioServices> services;
	ServeWhileRunning(options, services,
	                  [&nh](middleware::MiddlewareCore &core) { return std::make_unique<StudioServices>(nh, core); });
	LogWebViewerUrl(options);
	return RunStudioServer(options);
}

#else // MJR_ROS_VERSION == ROS_2

class ClockPublisher final : public mujoco_nexus::middleware::ITimePublisher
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
	AttachDetachServices(rclcpp::Node &node, std::shared_ptr<ControlApiGate> gate) : gate_(std::move(gate))
	{
		using mujoco_ros_msgs::srv::AttachModel;
		using mujoco_ros_msgs::srv::DetachBody;
		// The callbacks own the gate, so one still running when the services are removed stays valid.
		attach_ = node.create_service<AttachModel>(
		    "~/attach_model",
		    [gate = gate_](const std::shared_ptr<AttachModel::Request> req, std::shared_ptr<AttachModel::Response> res) {
			    const auto result       = gate->Run([&](middleware::MiddlewareCore &core) {
                return HandleAttachModel(core, req->admin_hash, req->parent_name, req->mjcf, req->model_path);
             });
			    res->success            = result.success;
			    res->status_message     = result.message;
			    res->attached_body_name = result.attached_body_name;
		    });
		detach_ = node.create_service<DetachBody>(
		    "~/detach_body",
		    [gate = gate_](const std::shared_ptr<DetachBody::Request> req, std::shared_ptr<DetachBody::Response> res) {
			    const auto result   = gate->Run([&](middleware::MiddlewareCore &core) {
                return HandleDetachBody(core, req->admin_hash, req->body_name);
             });
			    res->success        = result.success;
			    res->status_message = result.message;
		    });
	}

	/// See ControlApiGate::Close.
	bool Drain(std::chrono::milliseconds timeout) { return gate_->Close(timeout); }

private:
	std::shared_ptr<ControlApiGate> gate_;
	rclcpp::Service<mujoco_ros_msgs::srv::AttachModel>::SharedPtr attach_;
	rclcpp::Service<mujoco_ros_msgs::srv::DetachBody>::SharedPtr detach_;
};

// Launch overrides are declared automatically, so a joint's values are a double-array parameter under the prefix.
std::map<std::string, std::vector<double>> ReadJointArrays(const rclcpp::Node &node, const std::string &prefix)
{
	std::map<std::string, std::vector<double>> joints;
	std::vector<std::string> names;
	for (const auto &name : node.list_parameters({ prefix }, 2).names) {
		if (name.rfind(prefix + ".", 0) == 0) {
			names.push_back(name);
		}
	}
	for (const auto &parameter : node.get_parameters(names)) {
		if (parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
			throw std::runtime_error(parameter.get_name() + " must be a double array");
		}
		joints[parameter.get_name().substr(prefix.size() + 1)] = parameter.as_double_array();
	}
	return joints;
}

InitialJointStates ReadInitialJointStates(const rclcpp::Node &node)
{
	InitialJointStates states;
	states.positions  = ReadJointArrays(node, "initial_joint_states");
	states.velocities = ReadJointArrays(node, "initial_joint_velocities");
	return states;
}

#define MJR_SERVE(Type, name, method)                                                                                 \
	servers_.push_back(node.create_service<Type>(                                                                      \
	    "~/" name, [bodies = bodies_](const std::shared_ptr<Type::Request> req, std::shared_ptr<Type::Response> res) { \
		    bodies->method(*req, *res);                                                                                 \
	    }))

class SimulationServices
{
public:
	using Step       = mujoco_ros_msgs::action::Step;
	using GoalHandle = rclcpp_action::ServerGoalHandle<Step>;

	SimulationServices(rclcpp::Node &node, std::shared_ptr<ControlApiGate> gate)
	    : bodies_(std::make_shared<ServiceBodies>(std::move(gate), [&node] { return ReadInitialJointStates(node); }))
	{
		MJR_SERVE(mujoco_ros_msgs::srv::SetPause, "set_pause", SetPause);
		MJR_SERVE(std_srvs::srv::Empty, "reset", Reset);
		MJR_SERVE(std_srvs::srv::Empty, "shutdown", Shutdown);
		MJR_SERVE(mujoco_ros_msgs::srv::Reload, "reload", Reload);
		MJR_SERVE(mujoco_ros_msgs::srv::ReloadWorld, "reload_world", ReloadWorld);
		MJR_SERVE(mujoco_ros_msgs::srv::SetFloat, "set_rt_factor", SetRtFactor);
		MJR_SERVE(std_srvs::srv::Empty, "load_initial_joint_states", LoadInitialJointStates);
		MJR_SERVE(mujoco_ros_msgs::srv::SetGravity, "set_gravity", SetGravity);
		MJR_SERVE(mujoco_ros_msgs::srv::GetGravity, "get_gravity", GetGravity);
		MJR_SERVE(mujoco_ros_msgs::srv::SetBodyState, "set_body_state", SetBodyState);
		MJR_SERVE(mujoco_ros_msgs::srv::GetBodyState, "get_body_state", GetBodyState);
		MJR_SERVE(mujoco_ros_msgs::srv::SetGeomProperties, "set_geom_properties", SetGeomProperties);
		MJR_SERVE(mujoco_ros_msgs::srv::GetGeomProperties, "get_geom_properties", GetGeomProperties);
		MJR_SERVE(mujoco_ros_msgs::srv::SetEqualityConstraintParameters, "set_eq_constraint_parameters",
		          SetEqConstraints);
		MJR_SERVE(mujoco_ros_msgs::srv::GetEqualityConstraintParameters, "get_eq_constraint_parameters",
		          GetEqConstraints);
		MJR_SERVE(mujoco_ros_msgs::srv::GetSimInfo, "get_sim_info", GetSimInfo);
		MJR_SERVE(mujoco_ros_msgs::srv::GetStateUint, "get_loading_request_state", GetLoadingState);
		MJR_SERVE(mujoco_ros_msgs::srv::GetPluginStats, "get_plugin_stats", GetPluginStats);
		step_ = rclcpp_action::create_server<Step>(
		    &node, "~/step",
		    [](const rclcpp_action::GoalUUID &, std::shared_ptr<const Step::Goal>) {
			    // Whether the steps are admitted is the host's call; it ends a refused goal as aborted.
			    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
		    },
		    [](const std::shared_ptr<GoalHandle>) { return rclcpp_action::CancelResponse::ACCEPT; },
		    [this](const std::shared_ptr<GoalHandle> goal) { OnAccepted(goal); });
	}

	/// See ControlApiGate::Close. The goal threads end with the gate, so they are joined once it has drained.
	bool Drain(std::chrono::milliseconds timeout)
	{
		const bool drained = bodies_->gate().Close(timeout);
		if (drained) {
			workers_.Join();
		}
		return drained;
	}

private:
	void OnAccepted(const std::shared_ptr<GoalHandle> &goal)
	{
		const bool started = workers_.Start([bodies = bodies_, goal] { RunStepGoal(*bodies, goal); });
		if (!started) {
			goal->abort(std::make_shared<Step::Result>());
		}
	}

	static void RunStepGoal(ServiceBodies &bodies, const std::shared_ptr<GoalHandle> &goal)
	{
		const auto num_steps = goal->get_goal()->num_steps;
		const auto out       = bodies.gate().Run([&](middleware::MiddlewareCore &core) {
         return HandleStep(
             core, num_steps, [&] { return goal->is_canceling(); },
             [&](unsigned left) {
                auto feedback        = std::make_shared<Step::Feedback>();
                feedback->steps_left = static_cast<std::uint16_t>(left);
                goal->publish_feedback(feedback);
             });
      });
		auto result          = std::make_shared<Step::Result>();
		result->success      = out.status == StepResult::Status::kSucceeded;
		try {
			if (goal->is_canceling()) {
				goal->canceled(result);
			} else if (out.status == StepResult::Status::kSucceeded) {
				goal->succeed(result);
			} else {
				MJR_ERROR("step was refused: %s", out.message.c_str());
				goal->abort(result);
			}
		} catch (const std::exception &e) {
			// A cancel that arrives between the check and the transition makes the transition invalid.
			MJR_WARN("step goal could not be finished: %s", e.what());
		}
	}

	std::shared_ptr<ServiceBodies> bodies_;
	std::vector<std::shared_ptr<void>> servers_;
	std::shared_ptr<rclcpp_action::Server<Step>> step_;
	// Last, so the goal threads are joined before anything they use goes away.
	StepWorkers workers_;
};
#undef MJR_SERVE

class StudioServices
{
public:
	StudioServices(rclcpp::Node &node, middleware::MiddlewareCore &core)
	    : gate_(std::make_shared<ControlApiGate>(core)), attach_(node, gate_), simulation_(node, gate_)
	{
	}

	bool Drain(std::chrono::milliseconds timeout)
	{
		const bool attach_drained     = attach_.Drain(timeout);
		const bool simulation_drained = simulation_.Drain(timeout);
		return attach_drained && simulation_drained;
	}

private:
	// One gate for every service: a single drain and a single "host is shutting down" answer.
	std::shared_ptr<ControlApiGate> gate_;
	AttachDetachServices attach_;
	SimulationServices simulation_;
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
	ReadParam(node, "num_mj_threads", p.num_mj_threads);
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
	const CoreLogToRos core_log;
	const ServerParams params = ReadParams(*node);
	RejectUnsupported(params);
	WarnNumMjThreads(params.num_mj_threads);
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
	std::unique_ptr<StudioServices> services;
	ServeWhileRunning(options, services, [&node](middleware::MiddlewareCore &core) {
		return std::make_unique<StudioServices>(*node, core);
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

} // namespace mujoco_nexus::ros::studio
