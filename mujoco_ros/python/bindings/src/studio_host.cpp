/*********************************************************************
 * Software License Agreement (BSD 3-Clause License)
 *
 *  Copyright (c) 2022-2026, Bielefeld University
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of Bielefeld University nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/

/* Authors: David P. Leins*/

// The ROS flavor of the Python host: it brings up the ROS node and executor, runs the ROS Simulation Server on the
// host's Studio thread, and adds what only ROS has (the sensor hub, ROS 1 log levels, `package://` resolution).

#include "bindings.hpp"

#include <mujoco_nexus/python/host.hpp>
#include <mujoco_nexus/ros/package_resolver.hpp>
#include <mujoco_nexus/ros/sensor_hub.hpp>
#include <mujoco_nexus/ros/studio/ros_studio_server.hpp>

#if MJR_ROS_VERSION == ROS_1
#include <ros/console.h>
#include <ros/ros.h>
#else
#include <rclcpp/rclcpp.hpp>
#endif

namespace mujoco_nexus::ros::python {
namespace {

namespace nexus_py = mujoco_nexus::python;
using nexus_py::HostState;
using nexus_py::Lease;
using Clock = std::chrono::steady_clock;

constexpr auto kExecutorStopTimeout = std::chrono::seconds(5);
constexpr char kNodeName[]          = "mujoco_server";

#if MJR_ROS_VERSION == ROS_1
void EnsureRosInitialized()
{
	if (!::ros::isInitialized()) {
		::ros::M_string remappings;
		// The server reads its parameters from its private namespace, /mujoco_server.
		::ros::init(remappings, kNodeName, ::ros::init_options::NoSigintHandler);
	}
}

::ros::console::levels::Level ParseRosOneLogLevel(const std::string &level)
{
	if (level == "debug")
		return ::ros::console::levels::Debug;
	if (level == "info")
		return ::ros::console::levels::Info;
	if (level == "warn" || level == "warning")
		return ::ros::console::levels::Warn;
	if (level == "error")
		return ::ros::console::levels::Error;
	if (level == "fatal")
		return ::ros::console::levels::Fatal;
	throw std::invalid_argument("Unknown log level '" + level + "' (expected one of debug, info, warn, error, fatal)");
}

// roscpp has no argv-based --log-level, so loggers are reconfigured in place after ::ros::init().
void SetRosOneLoggerLevel(const std::string &logger_name, const std::string &level)
{
	EnsureRosInitialized();
	const std::string resolved_name = logger_name.empty() ? ROSCONSOLE_DEFAULT_NAME : logger_name;
	if (!::ros::console::set_logger_level(resolved_name, ParseRosOneLogLevel(level))) {
		throw std::runtime_error("Failed to set log level for logger '" + resolved_name + "'");
	}
	::ros::console::notifyLoggerLevelsChanged();
}
#else
std::vector<std::string> GetPythonArgv()
{
	std::vector<std::string> args;
	try {
		args = py::module_::import("sys").attr("argv").cast<std::vector<std::string>>();
	} catch (const py::error_already_set &) {
		args.clear();
	}
	if (args.empty()) {
		args.emplace_back("_mujoco_nexus_ros");
	}
	return args;
}
#endif

// By value: providers destroy their streams on reload, so Python must never hold a stream pointer.
struct SensorStreamSnapshot
{
	std::string name;
	bool is_public;
};

/// env.sensors: every access goes to the running server's SensorHub and fails once it stopped.
struct SensorsView
{
	std::shared_ptr<HostState> state;
	std::optional<SensorProviderKind> kind;

	std::vector<std::string> Names() const
	{
		Lease lease(*state);
		if (!kind) {
			return lease.extra<SensorHub>().Names();
		}
		return SensorHubView(lease.extra<SensorHub>(), *kind).Names();
	}
	SensorStreamBase *Find(const Lease &lease, const std::string &name) const
	{
		return kind ? SensorHubView(lease.extra<SensorHub>(), *kind).Get(name) : lease.extra<SensorHub>().Get(name);
	}
	SensorStreamSnapshot Get(const std::string &name) const
	{
		Lease lease(*state);
		SensorStreamBase *stream = Find(lease, name);
		if (stream == nullptr) {
			throw py::key_error("no public sensor named '" + name + "'");
		}
		return { stream->name(), stream->is_public() };
	}
	bool Contains(const std::string &name) const
	{
		Lease lease(*state);
		return Find(lease, name) != nullptr;
	}
	bool Empty() const { return Names().empty(); }
};

class RosFlavor final : public nexus_py::HostFlavor
{
public:
	explicit RosFlavor(std::string params_file) : params_file_(std::move(params_file)) {}

#if MJR_ROS_VERSION == ROS_1
	void Start() override
	{
		if (!params_file_.empty()) {
			throw std::invalid_argument("ROS 1 parameters go to the parameter server, not a parameters file");
		}
		EnsureRosInitialized();
		nh_               = std::make_unique<::ros::NodeHandle>("~");
		handle_namespace_ = nh_->getNamespace();
		spinner_          = std::make_unique<::ros::AsyncSpinner>(1);
		spinner_->start();
	}

	std::string Stop() override
	{
		if (spinner_) {
			spinner_->stop();
		}
		spinner_.reset();
		nh_.reset();
		return {};
	}

	/// The abandoned Studio thread still serves ROS through the spinner.
	void Abandon() override { static_cast<void>(spinner_.release()); }
#else
	void Start() override
	{
		if (rclcpp::ok()) {
			// Plugin nodes only see the process-wide parameter overrides, which were fixed by that earlier init.
			if (!params_file_.empty()) {
				throw std::runtime_error("rclcpp was initialized before this MujocoEnv, so its parameters cannot "
				                         "reach the server's plugin nodes");
			}
		} else {
			auto args = GetPythonArgv();
			if (!params_file_.empty()) {
				args.insert(args.end(), { "--ros-args", "--params-file", params_file_ });
			}
			std::vector<const char *> argv;
			for (const auto &arg : args) {
				argv.push_back(arg.c_str());
			}
			// The embedding Python process owns SIGINT/SIGTERM.
			rclcpp::init(static_cast<int>(argv.size()), argv.data(), rclcpp::InitOptions(),
			             rclcpp::SignalHandlerOptions::None);
			owns_context_ = true;
		}
		try {
			node_ = std::make_shared<rclcpp::Node>(
			    kNodeName, rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
			handle_namespace_ = node_->get_fully_qualified_name();
			executor_         = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
			executor_->add_node(node_);
			spin_exited_ = std::make_shared<std::atomic<bool>>(false);
			spin_thread_ = std::thread([executor = executor_, exited = spin_exited_] {
				executor->spin();
				exited->store(true);
			});
		} catch (...) {
			Stop();
			throw;
		}
	}

	std::string Stop() override
	{
		std::string failure;
		if (spin_thread_.joinable()) {
			// spin() re-arms after a cancel that raced ahead of it, so cancel until it is seen to exit.
			const auto deadline = Clock::now() + kExecutorStopTimeout;
			while (!spin_exited_->load()) {
				if (Clock::now() > deadline) {
					spin_thread_.detach();
					failure = "the ROS executor of this MujocoEnv did not stop within 5 s; its thread is abandoned";
					break;
				}
				executor_->cancel();
				std::this_thread::sleep_for(std::chrono::milliseconds(1));
			}
			if (spin_thread_.joinable()) {
				spin_thread_.join();
			}
		}
		if (!failure.empty()) {
			return failure;
		}
		if (executor_ && node_) {
			executor_->remove_node(node_);
		}
		executor_.reset();
		node_.reset();
		if (owns_context_) {
			rclcpp::shutdown();
			owns_context_ = false;
		}
		return {};
	}

	/// The abandoned Studio thread still uses the node and the executor.
	void Abandon() override
	{
		if (spin_thread_.joinable()) {
			spin_thread_.detach();
		}
	}
#endif
	int RunServer(const nexus_py::HostEmbedding &embedding) override
	{
		studio::RosStudioEmbedding ros;
		ros.quit_requested  = embedding.quit_requested;
		ros.on_control_api  = embedding.on_control_api;
		ros.on_ready        = [on_ready = embedding.on_ready](mujoco_nexus::studio::StudioServerHandle &handle,
                                                     SensorHub &sensors) { on_ready(handle, &sensors); };
		ros.on_quitting     = embedding.on_quitting;
		ros.runtime_options = embedding.runtime_options;
#if MJR_ROS_VERSION == ROS_1
		auto nh = *nh_;
		return studio::RunRosStudioServer(nh, embedding.admin_hash, &ros);
#else
		return studio::RunRosStudioServer(node_, executor_, embedding.admin_hash, &ros);
#endif
	}

	std::string HandleNamespace() const override { return handle_namespace_; }

private:
	std::string params_file_;
	std::string handle_namespace_;
#if MJR_ROS_VERSION == ROS_1
	std::unique_ptr<::ros::NodeHandle> nh_;
	std::unique_ptr<::ros::AsyncSpinner> spinner_;
#else
	bool owns_context_ = false;
	rclcpp::Node::SharedPtr node_;
	std::shared_ptr<rclcpp::Executor> executor_;
	std::shared_ptr<std::atomic<bool>> spin_exited_;
	std::thread spin_thread_;
#endif
};

class RosStudioHost : public nexus_py::StudioHost
{
public:
	RosStudioHost(const std::string &admin_hash, const std::string &params_file, const py::object &runtime_options,
	              const std::string &model_path, double startup_timeout)
	    : nexus_py::StudioHost(std::make_shared<RosFlavor>(params_file), admin_hash, runtime_options, model_path,
	                           startup_timeout)
	{
	}

	SensorsView Sensors() const { return { State(), std::nullopt }; }
};

} // namespace

void InitStudioHost(py::module_ &module)
{
	nexus_py::DefineLoadModelFromDescription(module, mujoco_nexus::ros::MakeRosPackageResolver());

#if MJR_ROS_VERSION == ROS_1
	module.def("set_ros1_logger_level", &SetRosOneLoggerLevel, py::arg("logger_name"), py::arg("level"),
	           "Set a roscpp/rosconsole logger to the given level ('debug', 'info', 'warn', 'error', 'fatal') "
	           "and notify roscpp of the change. Initializes roscpp as /mujoco_server first if not already done.");
#endif

	py::class_<SensorStreamSnapshot>(module, "_SensorStream", py::module_local())
	    .def_readonly("name", &SensorStreamSnapshot::name)
	    .def_readonly("is_public", &SensorStreamSnapshot::is_public);

	py::class_<SensorsView>(module, "_SensorHub", py::module_local())
	    .def("empty", &SensorsView::Empty)
	    .def("names", &SensorsView::Names)
	    .def_property_readonly(
	        "native", [](const SensorsView &view) { return SensorsView{ view.state, SensorProviderKind::kNative }; })
	    .def_property_readonly(
	        "custom", [](const SensorsView &view) { return SensorsView{ view.state, SensorProviderKind::kCustom }; })
	    .def("__getitem__", &SensorsView::Get)
	    .def("__contains__", &SensorsView::Contains);

	nexus_py::BindStudioHost<RosStudioHost>(module, "_StudioHost")
	    .def(py::init<const std::string &, const std::string &, const py::object &, const std::string &, double>(),
	         py::arg("admin_hash") = std::string(), py::arg("params_file") = std::string(),
	         py::arg("runtime_options") = py::none(), py::arg("model_path") = std::string(),
	         py::arg("startup_timeout") = 30.0)
	    .def_property_readonly("sensors", &RosStudioHost::Sensors);
}

} // namespace mujoco_nexus::ros::python
