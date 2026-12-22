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

// `_mujoco_nexus`: the Python host of the ROS-free core. It runs the bare Studio server on a worker thread of the
// interpreter, with no middleware: nothing publishes sim time, nothing reads parameters, no plugins load.

#include <mujoco_nexus/python/host.hpp>

#include <mujoco_nexus/middleware/i_config_source.hpp>
#include <mujoco_nexus/middleware/i_time_publisher.hpp>
#include <mujoco_nexus/rendering/render_backend_interface.hpp>
#include <mujoco_nexus/studio/startup_settings.hpp>

#include <mujoco/mujoco.h>

namespace mujoco_nexus::python {
namespace {

constexpr char kLogPrefix[]                  = "[mujoco_nexus]";
constexpr std::chrono::seconds kDrainTimeout = std::chrono::seconds(5);

// Without a middleware there is no parameter server and nobody to publish sim time to.
class NoConfig final : public middleware::IConfigSource
{
public:
	std::optional<bool> GetBool(const std::string &) const override { return std::nullopt; }
	std::optional<int> GetInt(const std::string &) const override { return std::nullopt; }
	std::optional<double> GetDouble(const std::string &) const override { return std::nullopt; }
	std::optional<std::string> GetString(const std::string &) const override { return std::nullopt; }
	std::optional<std::vector<std::string>> GetStringList(const std::string &) const override { return std::nullopt; }
};

class NoClock final : public middleware::ITimePublisher
{
public:
	void PublishSimTime(mjtNum) override {}
};

struct BareSettings
{
	std::string model_path;
	std::string gfx_mode;
	bool headless  = false;
	bool unpause   = false;
	bool eval_mode = false;
};

/// Runs `RunStudioServer` with no flavor ports. This flavor owns no server of its own, so it creates the host's one
/// ControlApiGate when Studio is ready and drains it before the Core goes.
class BareFlavor final : public HostFlavor
{
public:
	explicit BareFlavor(BareSettings settings) : settings_(std::move(settings)) {}

	int RunServer(const HostEmbedding &embedding) override
	{
		studio::StartupSettings settings;
		settings.modelfile = settings_.model_path;
		settings.gfx_mode  = settings_.gfx_mode;
		settings.headless  = settings_.headless;
		settings.unpause   = settings_.unpause;
		settings.eval_mode = settings_.eval_mode;
		auto options       = studio::ToStudioServerOptions(settings, embedding.admin_hash);

		NoConfig config;
		NoClock clock;
		options.config_source   = &config;
		options.time_publisher  = &clock;
		options.log_prefix      = kLogPrefix;
		options.handle_signals  = false; // the embedding Python process owns SIGINT/SIGTERM
		options.quit_requested  = embedding.quit_requested;
		options.runtime_options = embedding.runtime_options;

		std::shared_ptr<studio::ControlApiGate> gate;
		studio::ChainOnReady(options, [&](studio::StudioServerHandle &handle) {
			gate = std::make_shared<studio::ControlApiGate>(handle.core());
			embedding.on_control_api(gate);
			embedding.on_ready(handle, nullptr);
		});
		studio::ChainOnQuitting(options, [&] {
			if (gate && !gate->Close(kDrainTimeout)) {
				// Continuing would let the stuck call touch a destroyed Core.
				std::fprintf(stderr, "%s a call is still running %lld s after quit was requested; aborting\n", kLogPrefix,
				             static_cast<long long>(kDrainTimeout.count()));
				std::abort();
			}
			embedding.on_quitting();
		});
		return studio::RunStudioServer(options);
	}

private:
	BareSettings settings_;
};

class BareStudioHost : public StudioHost
{
public:
	BareStudioHost(const std::string &admin_hash, const py::object &runtime_options, const std::string &model_path,
	               double startup_timeout, bool headless, const std::string &gfx_mode, bool unpause, bool eval_mode)
	    : StudioHost(std::make_shared<BareFlavor>(BareSettings{ model_path, gfx_mode, headless, unpause, eval_mode }),
	                 admin_hash, runtime_options, model_path, startup_timeout)
	{
	}
};

} // namespace

PYBIND11_MODULE(_mujoco_nexus, module)
{
	module.attr("__mujoco_version__") = mj_versionString();
	module.attr("__render_backend__") = mujoco_nexus::rendering::CompiledRenderBackendDisplayName(
	    mujoco_nexus::rendering::RenderBackendDisplayStyle::kPythonModule);

	InitEnvStructs(module);
	InitHostCommon(module);
	InitPlugins(module);
	DefineLoadModelFromDescription(module, mujoco_nexus::PackageResolver{});

	BindStudioHost<BareStudioHost>(module, "_StudioHost")
	    .def(py::init<const std::string &, const py::object &, const std::string &, double, bool, const std::string &,
	                  bool, bool>(),
	         py::arg("admin_hash") = std::string(), py::arg("runtime_options") = py::none(),
	         py::arg("model_path") = std::string(), py::arg("startup_timeout") = 30.0, py::arg("headless") = false,
	         py::arg("gfx_mode") = std::string(), py::arg("unpause") = false, py::arg("eval_mode") = false);
}

} // namespace mujoco_nexus::python
