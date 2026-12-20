// Runs the Studio Simulation Server the way an embedding process (the Python bindings) does: on a worker thread,
// driven through the lent Core, stopped through quit_requested instead of a signal, twice in one process. Then with
// the web viewer enabled, against fixture client files and loopback browsers.

#include <mujoco_nexus/description_text_inject.hpp>
#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/plugin_adapter.hpp>
#include <mujoco_nexus/ros/ros_version.hpp>
#include <mujoco_nexus/ros/sensor_hub.hpp>
#include <mujoco_nexus/ros/server_context.hpp>
#include <mujoco_nexus/studio/studio_server.hpp>
#if MJR_ROS_VERSION == ROS_2
#include <mujoco_nexus/ros/studio/ros_studio_server.hpp>
#include <mujoco_ros_msgs/action/step.hpp>
#include <mujoco_ros_msgs/srv/get_sim_info.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_srvs/srv/empty.hpp>
#endif

#include "middleware_fakes.hpp"
#include "web_test_client.hpp"

#include <gtest/gtest.h>
#include <imgui.h>
#include <mujoco/mujoco.h>
#include <state_payload.h>
#include <zlib.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

using mujoco_nexus::ModelLifecyclePhase;
using mujoco_nexus::studio::StudioServerHandle;
using mujoco_nexus::studio::StudioServerOptions;
using namespace std::chrono_literals;

class AtomicTimePublisher : public mujoco_nexus::middleware::ITimePublisher
{
public:
	void PublishSimTime(mjtNum sim_time) override { last.store(sim_time); }
	std::atomic<double> last{ -1.0 };
};

template <typename Pred>
bool WaitUntil(Pred pred, std::chrono::milliseconds timeout)
{
	const auto deadline = std::chrono::steady_clock::now() + timeout;
	while (!pred()) {
		if (std::chrono::steady_clock::now() > deadline) {
			return false;
		}
		std::this_thread::sleep_for(5ms);
	}
	return true;
}

void IgnoreSignal(int) {}

void RunOneEmbeddedServer()
{
	mujoco_nexus::middleware::test_support::FakeConfigSource config;
	AtomicTimePublisher clock;
	std::atomic<bool> quit{ false };
	std::atomic<StudioServerHandle *> handle{ nullptr };
	std::atomic<bool> quitting_called{ false };

	mujoco_nexus::RuntimeOptionsPatch patch;
	patch.timestep = 0.003;

	StudioServerOptions options;
	options.gfx_mode        = "opengl_headless";
	options.modelfile       = TEST_MODEL_FILE;
	options.start_paused    = true;
	options.config_source   = &config;
	options.time_publisher  = &clock;
	options.runtime_options = patch;
	options.handle_signals  = false;
	options.quit_requested  = [&quit] { return quit.load(); };
	options.on_ready        = [&handle](StudioServerHandle &h) { handle.store(&h); };
	options.on_quitting     = [&handle, &quitting_called] {
      handle.store(nullptr);
      quitting_called.store(true);
	};

	std::packaged_task<int()> task([&options] { return mujoco_nexus::studio::RunStudioServer(options); });
	auto exited = task.get_future();
	std::thread worker(std::move(task));

	const bool ready = WaitUntil([&] { return handle.load() != nullptr; }, 20s);
	if (ready) {
		auto &core = handle.load()->core();
		EXPECT_TRUE(WaitUntil(
		    [&] { return core.GetControlSnapshot().model_lifecycle == ModelLifecyclePhase::kOperational; }, 10s));

		const auto options_result = core.GetRuntimeOptions();
		ASSERT_TRUE(options_result.ok());
		EXPECT_DOUBLE_EQ(options_result.effective->timestep, 0.003);

		handle.load()->SetRealTimeFactor(0.5);
		EXPECT_DOUBLE_EQ(handle.load()->RealTimeFactor(), 0.5);
		EXPECT_THROW(handle.load()->SetRealTimeFactor(-1.0), std::invalid_argument);
		EXPECT_THROW(handle.load()->SetRealTimeFactor(0.0001), std::invalid_argument);
		EXPECT_THROW(handle.load()->SetRealTimeFactor(std::numeric_limits<double>::infinity()), std::invalid_argument);
		EXPECT_DOUBLE_EQ(handle.load()->RealTimeFactor(), 0.5);
		handle.load()->SetRealTimeFactor(1.5);
		EXPECT_NEAR(handle.load()->RealTimeFactor(), 1.5, 1e-6);
		handle.load()->SetRealTimeFactor(0.0);
		EXPECT_EQ(handle.load()->RealTimeFactor(), 0.0);
		handle.load()->SetRealTimeFactor(0.5);

		const double before = clock.last.load();
		EXPECT_TRUE(core.Step(4, true));
		EXPECT_TRUE(WaitUntil([&] { return clock.last.load() >= before + 4 * 0.003 - 1e-9; }, 5s))
		    << "sim time " << clock.last.load() << " after 4 steps from " << before;
	}

	quit.store(true);
	if (exited.wait_for(20s) != std::future_status::ready) {
		worker.detach();
		FAIL() << "Studio did not quit through quit_requested";
	}
	worker.join();
	ASSERT_TRUE(ready) << "the embedded server never reported ready";
	EXPECT_EQ(exited.get(), 0);
	EXPECT_TRUE(quitting_called.load());
	EXPECT_EQ(handle.load(), nullptr);
}

TEST(StudioServerEmbedding, RunsOnWorkerThreadsSequentiallyAndKeepsProcessSignals)
{
	ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0);
	struct sigaction ours = {};
	ours.sa_handler       = &IgnoreSignal;
	ASSERT_EQ(sigaction(SIGTERM, &ours, nullptr), 0);

	RunOneEmbeddedServer();
	RunOneEmbeddedServer();

	struct sigaction after = {};
	ASSERT_EQ(sigaction(SIGTERM, nullptr, &after), 0);
	EXPECT_EQ(after.sa_handler, &IgnoreSignal) << "the embedded server replaced the process SIGTERM handler";
}

// A plugin's Core::RequestShutdown must end the host, with no quit_requested hook installed.
TEST(StudioServerEmbedding, CoreRequestShutdownEndsTheHost)
{
	ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0);
	mujoco_nexus::middleware::test_support::FakeConfigSource config;
	AtomicTimePublisher clock;
	std::atomic<bool> shutdown_returned{ false };

	StudioServerOptions options;
	options.gfx_mode       = "opengl_headless";
	options.modelfile      = TEST_MODEL_FILE;
	options.start_paused   = true;
	options.config_source  = &config;
	options.time_publisher = &clock;
	options.handle_signals = false;
	options.on_ready       = [&shutdown_returned](StudioServerHandle &h) {
      shutdown_returned.store(h.core().RequestShutdown());
	};

	std::packaged_task<int()> task([&options] { return mujoco_nexus::studio::RunStudioServer(options); });
	auto exited = task.get_future();
	std::thread worker(std::move(task));
	if (exited.wait_for(20s) != std::future_status::ready) {
		worker.detach();
		FAIL() << "RequestShutdown did not end RunStudioServer";
	}
	worker.join();
	EXPECT_EQ(exited.get(), 0);
	EXPECT_TRUE(shutdown_returned.load());
}

// What a plugin sees through its ServerContext from Load on.
struct DescriptionSeen
{
	std::mutex mutex;
	bool loaded = false;
	std::shared_ptr<const mujoco_nexus::DescriptionSnapshot> description;
};

class NoTfContext final : public mujoco_nexus::ros::ServerContext
{
public:
	using ServerContext::ServerContext;

protected:
	void PublishStaticTransforms(const std::vector<mujoco_nexus::ros::StaticTransform> &,
	                             const mujoco_nexus::ros::StaticTransform &) override
	{
	}
};

class DescriptionProbeAdapter final : public mujoco_nexus::IPluginAdapter
{
public:
	DescriptionProbeAdapter(mujoco_nexus::ros::ServerContext &context, DescriptionSeen &seen)
	    : context_(context), seen_(seen)
	{
	}

	const std::string &Name() const override { return name_; }
	const std::string &Type() const override { return type_; }
	bool Load(const mjModel *, mjData *, std::string &) override
	{
		std::lock_guard<std::mutex> lock(seen_.mutex);
		seen_.description = context_.description();
		seen_.loaded      = true;
		return true;
	}
	void Control(const mjModel *, mjData *) override {}
	void Passive(const mjModel *, mjData *) override {}
	void Render(const mjModel *, mjData *, mjvScene *) override {}
	void LastStage(const mjModel *, mjData *) override {}
	void Reset() override {}
	void GeometryChanged(const mjModel *, mjData *, int) override {}
	mujoco_nexus::PluginStat Statistics() const override { return {}; }
	void *BackendObject() override { return nullptr; }

private:
	mujoco_nexus::ros::ServerContext &context_;
	DescriptionSeen &seen_;
	std::string name_ = "description_probe";
	std::string type_ = "test/DescriptionProbe";
};

class DescriptionProbeFactory final : public mujoco_nexus::IPluginAdapterFactory
{
public:
	DescriptionProbeFactory(mujoco_nexus::middleware::MiddlewareCore &core, DescriptionSeen &seen)
	    : context_("srv", "/srv", core, sensors_, nullptr), seen_(seen)
	{
	}
	std::vector<std::unique_ptr<mujoco_nexus::IPluginAdapter>> CreateAdapters() override
	{
		std::vector<std::unique_ptr<mujoco_nexus::IPluginAdapter>> adapters;
		adapters.push_back(std::make_unique<DescriptionProbeAdapter>(context_, seen_));
		return adapters;
	}

private:
	mujoco_nexus::ros::SensorHub sensors_;
	NoTfContext context_;
	DescriptionSeen &seen_;
};

// Runs the real server until the probe plugin has loaded, then stops it. Returns what the plugin saw.
void RunUntilProbeLoaded(StudioServerOptions options, DescriptionSeen &seen)
{
	ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0);
	mujoco_nexus::middleware::test_support::FakeConfigSource config;
	AtomicTimePublisher clock;
	std::atomic<bool> quit{ false };

	options.gfx_mode       = "opengl_headless";
	options.start_paused   = true;
	options.config_source  = &config;
	options.time_publisher = &clock;
	options.handle_signals = false;
	options.quit_requested = [&quit] { return quit.load(); };
	options.plugin_factory = [&seen](mujoco_nexus::middleware::MiddlewareCore &core,
	                                 mujoco_nexus::rendering::OffscreenHost &) {
		return std::make_unique<DescriptionProbeFactory>(core, seen);
	};

	std::packaged_task<int()> task([&options] { return mujoco_nexus::studio::RunStudioServer(options); });
	auto exited = task.get_future();
	std::thread worker(std::move(task));

	const bool loaded = WaitUntil(
	    [&] {
		    std::lock_guard<std::mutex> lock(seen.mutex);
		    return seen.loaded;
	    },
	    20s);
	quit.store(true);
	if (exited.wait_for(20s) != std::future_status::ready) {
		worker.detach();
		FAIL() << "Studio did not quit through quit_requested";
	}
	worker.join();
	ASSERT_TRUE(loaded) << "the probe plugin never loaded";
	EXPECT_EQ(exited.get(), 0);
}

// A description bundle's post-inject texts reach a plugin's Load through the server, not only through the converter.
TEST(StudioServerEmbedding, PluginLoadSeesTheDescriptionOfABundleModel)
{
	mujoco_nexus::ClearDescriptionTextInjectHandlersForTest();
	mujoco_nexus::RegisterUrdfInjectHandler([](std::string text) { return text + "<!-- injected -->"; });

	StudioServerOptions options;
	mujoco_nexus::DescriptionBundle bundle;
	bundle.urdf.kind     = mujoco_nexus::DescriptionSource::Kind::kFile;
	bundle.urdf.path     = std::string(TEST_RESOURCES_DIR) + "/two_link_robot.urdf";
	bundle.base_mode     = mujoco_nexus::BaseMode::kFixed;
	bundle.attach_prefix = "r0_";
	options.bundle       = bundle;

	DescriptionSeen seen;
	RunUntilProbeLoaded(options, seen);
	mujoco_nexus::ClearDescriptionTextInjectHandlersForTest();

	ASSERT_NE(seen.description, nullptr);
	EXPECT_NE(seen.description->urdf_text.find("<!-- injected -->"), std::string::npos);
	EXPECT_NE(seen.description->urdf_text.find("two_link_robot"), std::string::npos);
	EXPECT_FALSE(seen.description->srdf_text.has_value());
	EXPECT_EQ(seen.description->attach_prefix, "r0_");
}

TEST(StudioServerEmbedding, PluginLoadSeesNoDescriptionForAPlainMjcfModel)
{
	StudioServerOptions options;
	options.modelfile = TEST_MODEL_FILE;

	DescriptionSeen seen;
	RunUntilProbeLoaded(options, seen);

	EXPECT_EQ(seen.description, nullptr);
}

// Calls the real-time factor setter from inside the physics callback once armed, as a misbehaving plugin would.
struct RtFactorProbe
{
	std::atomic<bool> armed{ false };
	std::atomic<int> outcome{ 0 }; // 0 = not tried, 1 = logic_error, 2 = no throw, 3 = other exception
};

class RtFactorProbeAdapter final : public mujoco_nexus::IPluginAdapter
{
public:
	RtFactorProbeAdapter(mujoco_nexus::ros::ServerContext &context, RtFactorProbe &probe)
	    : context_(context), probe_(probe)
	{
	}

	const std::string &Name() const override { return name_; }
	const std::string &Type() const override { return type_; }
	bool Load(const mjModel *, mjData *, std::string &) override { return true; }
	void Control(const mjModel *, mjData *) override
	{
		if (!probe_.armed.load() || probe_.outcome.load() != 0) {
			return;
		}
		try {
			context_.control_api().SetRealTimeFactor(3.0);
			probe_.outcome.store(2);
		} catch (const std::logic_error &) {
			probe_.outcome.store(1);
		} catch (...) {
			probe_.outcome.store(3);
		}
	}
	void Passive(const mjModel *, mjData *) override {}
	void Render(const mjModel *, mjData *, mjvScene *) override {}
	void LastStage(const mjModel *, mjData *) override {}
	void Reset() override {}
	void GeometryChanged(const mjModel *, mjData *, int) override {}
	mujoco_nexus::PluginStat Statistics() const override { return {}; }
	void *BackendObject() override { return nullptr; }

private:
	mujoco_nexus::ros::ServerContext &context_;
	RtFactorProbe &probe_;
	std::string name_ = "rt_factor_probe";
	std::string type_ = "test/RtFactorProbe";
};

class RtFactorProbeFactory final : public mujoco_nexus::IPluginAdapterFactory
{
public:
	RtFactorProbeFactory(mujoco_nexus::middleware::MiddlewareCore &core, RtFactorProbe &probe)
	    : context_("srv", "/srv", core, sensors_, nullptr), probe_(probe)
	{
	}
	std::vector<std::unique_ptr<mujoco_nexus::IPluginAdapter>> CreateAdapters() override
	{
		std::vector<std::unique_ptr<mujoco_nexus::IPluginAdapter>> adapters;
		adapters.push_back(std::make_unique<RtFactorProbeAdapter>(context_, probe_));
		return adapters;
	}

private:
	mujoco_nexus::ros::SensorHub sensors_;
	NoTfContext context_;
	RtFactorProbe &probe_;
};

// The plugin-facing Control API reaches the same Studio backend as the embedding handle: 0 (unbound) and a factor
// above 1 are applied and read back, a bad factor throws and leaves the prior one, and the setter refuses to wait on
// the physics thread from a plugin callback instead of stalling the step loop.
TEST(StudioServerEmbedding, PluginControlApiSetRealTimeFactor)
{
	ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0);
	mujoco_nexus::middleware::test_support::FakeConfigSource config;
	AtomicTimePublisher clock;
	RtFactorProbe probe;
	std::atomic<bool> quit{ false };
	std::atomic<StudioServerHandle *> handle{ nullptr };

	StudioServerOptions options;
	options.gfx_mode       = "opengl_headless";
	options.modelfile      = TEST_MODEL_FILE;
	options.start_paused   = false;
	options.config_source  = &config;
	options.time_publisher = &clock;
	options.handle_signals = false;
	options.quit_requested = [&quit] { return quit.load(); };
	options.on_ready       = [&handle](StudioServerHandle &h) { handle.store(&h); };
	options.on_quitting    = [&handle] { handle.store(nullptr); };
	options.plugin_factory = [&probe](mujoco_nexus::middleware::MiddlewareCore &core,
	                                  mujoco_nexus::rendering::OffscreenHost &) {
		return std::make_unique<RtFactorProbeFactory>(core, probe);
	};

	std::packaged_task<int()> task([&options] { return mujoco_nexus::studio::RunStudioServer(options); });
	auto exited = task.get_future();
	std::thread worker(std::move(task));

	const bool ready = WaitUntil([&] { return handle.load() != nullptr; }, 20s);
	if (ready) {
		auto &core = handle.load()->core();
		EXPECT_TRUE(WaitUntil(
		    [&] { return core.GetControlSnapshot().model_lifecycle == ModelLifecyclePhase::kOperational; }, 10s));
		mujoco_nexus::PluginControlApi api(core);

		api.SetRealTimeFactor(0.0);
		EXPECT_EQ(api.RealTimeFactor(), 0.0);
		EXPECT_EQ(handle.load()->RealTimeFactor(), 0.0) << "the Control API and the embedding handle share one backend";

		api.SetRealTimeFactor(2.0);
		EXPECT_NEAR(api.RealTimeFactor(), 2.0, 1e-6);
		EXPECT_NEAR(handle.load()->RealTimeFactor(), 2.0, 1e-6);

		EXPECT_THROW(api.SetRealTimeFactor(-1.0), std::invalid_argument);
		EXPECT_THROW(api.SetRealTimeFactor(0.0001), std::invalid_argument);
		EXPECT_THROW(api.SetRealTimeFactor(std::numeric_limits<double>::quiet_NaN()), std::invalid_argument);
		EXPECT_THROW(api.SetRealTimeFactor(std::numeric_limits<double>::infinity()), std::invalid_argument);
		EXPECT_NEAR(api.RealTimeFactor(), 2.0, 1e-6) << "a rejected factor must leave the prior one";

		probe.armed.store(true);
		EXPECT_TRUE(WaitUntil([&] { return probe.outcome.load() != 0; }, 10s)) << "the probe never ran in a callback";
		EXPECT_EQ(probe.outcome.load(), 1) << "the setter must refuse with std::logic_error inside a physics callback";
		EXPECT_NEAR(api.RealTimeFactor(), 2.0, 1e-6) << "a refused call must not change the factor";
	}

	quit.store(true);
	if (exited.wait_for(20s) != std::future_status::ready) {
		worker.detach();
		FAIL() << "Studio did not quit through quit_requested";
	}
	worker.join();
	ASSERT_TRUE(ready) << "the embedded server never reported ready";
	EXPECT_EQ(exited.get(), 0);
}

// ---- Web viewer: the real listener inside the server, over loopback ----

namespace web_client = mujoco_nexus::test::web;
using web_client::WsClient;

constexpr char kIndexHtml[] = R"(const assetsToPrefetch = [ "pbr.filamat" ];)";

/// Reads one `/ui` batch: messages up to and including its DrawFrame.
std::vector<std::string> ReadUiBatch(WsClient &ui)
{
	std::vector<std::string> batch;
	while (auto m = ui.Read()) {
		if (m->text) {
			continue;
		}
		batch.push_back(m->data);
		if (web_client::UiKind(m->data) == web_client::kKindDraw) {
			return batch;
		}
	}
	return {};
}

/// Value `index` of a state payload's mjSTATE_INTEGRATION block (time, then qpos, qvel, ...).
double StateValue(const std::string &payload, std::size_t index)
{
	mujoco::studio::StatePayloadView view;
	if (!mujoco::studio::ParseStatePayload(payload.data(), payload.size(), &view) ||
	    view.physics_bytes < (index + 1) * sizeof(mjtNum)) {
		throw std::runtime_error("malformed state payload");
	}
	mjtNum value = 0;
	std::memcpy(&value, view.physics + index * sizeof(mjtNum), sizeof(value));
	return value;
}

class StudioServerWebViewer : public ::testing::Test
{
protected:
	void SetUp() override
	{
		ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0);
		char pattern[] = "/tmp/mjr_web_embed_XXXXXX";
		ASSERT_NE(mkdtemp(pattern), nullptr);
		root_ = pattern;
		web_client::WriteFile(root_ / "dist" / "index.html", kIndexHtml);
		web_client::WriteFile(root_ / "dist" / "web_client.wasm", "wasm");
		web_client::WriteFile(root_ / "assets" / "pbr.filamat", "pbr");

		web_.enable     = true;
		web_.port       = 0;
		web_.dist_dir   = (root_ / "dist").string();
		web_.assets_dir = (root_ / "assets").string();

		options_.gfx_mode       = "opengl_headless";
		options_.modelfile      = TEST_MODEL_FILE;
		options_.start_paused   = false;
		options_.config_source  = &config_;
		options_.time_publisher = &clock_;
		options_.handle_signals = false;
		options_.quit_requested = [this] { return quit_.load(); };
		options_.on_ready       = [this](StudioServerHandle &h) {
         web_port_.store(h.WebViewerPort());
         ready_.store(true);
		};
	}

	void TearDown() override
	{
		if (worker_.joinable()) {
			quit_.store(true);
			worker_.join();
		}
#if MJR_ROS_VERSION == ROS_2
		if (rclcpp::ok()) {
			rclcpp::shutdown();
		}
#endif
		std::filesystem::remove_all(root_);
	}

	void Launch()
	{
		options_.web_viewer = web_;
		std::packaged_task<int()> task([this] { return mujoco_nexus::studio::RunStudioServer(options_); });
		exited_ = task.get_future();
		worker_ = std::thread(std::move(task));
	}

	/// Launches and waits for "ready"; returns the web viewer's port.
	int LaunchReady()
	{
		Launch();
		EXPECT_TRUE(WaitUntil([&] { return ready_.load() || exited_.wait_for(0s) == std::future_status::ready; }, 20s));
		EXPECT_TRUE(ready_.load()) << "the server never reported ready";
		return web_port_.load();
	}

	/// Quits and returns the exit code; an exception the server ended with propagates.
	int Quit()
	{
		quit_.store(true);
		if (exited_.wait_for(30s) != std::future_status::ready) {
			worker_.detach();
			throw std::runtime_error("the server did not quit");
		}
		worker_.join();
		return exited_.get();
	}

	std::unique_ptr<WsClient> ClaimUi(int port, const std::string &sid)
	{
		auto ui = std::make_unique<WsClient>(port, "/ui?sid=" + sid);
		if (!ui->SendBinary(web_client::Hello())) {
			return nullptr;
		}
		const auto reply = ui->Read();
		if (!reply || reply->text || reply->data != web_client::AsString(web_client::Hello())) {
			return nullptr;
		}
		return ui;
	}

	std::filesystem::path root_;
	mujoco_nexus::studio::web::WebViewerOptions web_;
	mujoco_nexus::middleware::test_support::FakeConfigSource config_;
	AtomicTimePublisher clock_;
	StudioServerOptions options_;
	std::atomic<bool> quit_{ false };
	std::atomic<bool> ready_{ false };
	std::atomic<int> web_port_{ -1 };
	std::future<int> exited_;
	std::thread worker_;
};

TEST_F(StudioServerWebViewer, StateStampedWithServedModelCrc)
{
	const int port = LaunchReady();
	ASSERT_GT(port, 0);
	WsClient state(port, "/state");
	const auto payload = state.ReadBinary();
	ASSERT_TRUE(payload) << "no state payload";
	ASSERT_GE(payload->size(), sizeof(mujoco::studio::StatePayloadHeader));
	mujoco::studio::StatePayloadHeader header;
	std::memcpy(&header, payload->data(), sizeof(header));
	EXPECT_EQ(header.magic, mujoco::studio::kStatePayloadMagic);

	const auto model = web_client::Get(port, "/model");
	ASSERT_EQ(model.result_int(), 200);
	const auto crc = static_cast<std::uint32_t>(
	    ::crc32_z(0L, reinterpret_cast<const Bytef *>(model.body().data()), model.body().size()));
	EXPECT_EQ(header.model_crc32, crc) << "the state is not stamped with the served model";
	EXPECT_EQ(Quit(), 0);
}

TEST_F(StudioServerWebViewer, UiHolderLeavesEndsSession)
{
	const int port = LaunchReady();
	auto first     = ClaimUi(port, "first");
	ASSERT_TRUE(first) << "the first holder got no UI session";
	ASSERT_TRUE(first->SendBinary(web_client::Input()));
	ASSERT_FALSE(ReadUiBatch(*first).empty()) << "the holder got no UI frame";
	first->Close();
	first.reset();

	// The slot frees once the listener processed the close; until then a claim gets 4001.
	std::unique_ptr<WsClient> next;
	ASSERT_TRUE(WaitUntil([&] { return (next = ClaimUi(port, "next")) != nullptr; }, 10s))
	    << "the slot stayed taken after the holder left";
	ASSERT_TRUE(next->SendBinary(web_client::Input()));
	const auto batch = ReadUiBatch(*next);
	ASSERT_FALSE(batch.empty()) << "the next holder got no UI frame";
	EXPECT_EQ(web_client::UiKind(batch.front()), web_client::kKindTexture)
	    << "the next holder's first batch must start a new session with the font atlas";
	EXPECT_EQ(Quit(), 0);
}

// A remote-only host: the headless native window leaves the Active slot open, so the first browser UI becomes Active
// and its reset reaches the simulation. (UiHolderCannotReset below is the Passive counterpart.)
TEST_F(StudioServerWebViewer, HeadlessServerFirstUiHolderBecomesActive)
{
	web_client::WriteFile(root_ / "fall.xml", R"(<mujoco>
  <worldbody><body pos="0 0 0"><freejoint/><geom size="0.1"/></body></worldbody></mujoco>)");
	options_.modelfile       = (root_ / "fall.xml").string();
	constexpr std::size_t kZ = 3; // time, then the free joint's x, y, z
	const int port           = LaunchReady();
	WsClient state(port, "/state");
	auto read_height = [&state] {
		const auto payload = state.ReadBinary();
		if (!payload) {
			throw std::runtime_error("no state payload");
		}
		state.SendText("state_ack");
		return StateValue(*payload, kZ);
	};
	double height = read_height();
	while (height > -0.5) {
		height = read_height();
	}

	auto ui = ClaimUi(port, "holder");
	ASSERT_TRUE(ui);
	auto frame = [&ui](const web_client::Bytes &input) {
		ASSERT_TRUE(ui->SendBinary(input));
		const auto batch = ReadUiBatch(*ui);
		ASSERT_FALSE(batch.empty()) << "the holder got no UI frame";
		ASSERT_TRUE(ui->SendText("ui_ack=" + std::to_string(web_client::DrawFrameIndex(batch.back()))));
	};
	const int backspace = ImGuiKey_Backspace - ImGuiKey_NamedKey_BEGIN;
	frame(web_client::Input());
	for (int i = 0; i < 5; ++i) {
		frame(web_client::Input(backspace));
	}
	for (int i = 0; i < 3; ++i) {
		frame(web_client::Input());
	}

	// A reset puts the body back at height 0; the fall since is far below that.
	bool reset_seen = false;
	for (int i = 0; i < 60 && !reset_seen; ++i) {
		reset_seen = read_height() > -0.2;
	}
	EXPECT_TRUE(reset_seen) << "the first UI holder of a headless server is Active, so its reset must reach the sim";
	EXPECT_EQ(Quit(), 0);
}

// The Active browser UI holder drops a model file on the page: the host loads it. An MJCF loads as uploaded; a URDF
// with its SRDF is composed like a startup description.
TEST_F(StudioServerWebViewer, ActiveDropUrdfOrMjcfLoadsModel)
{
	std::atomic<StudioServerHandle *> server{ nullptr };
	options_.on_ready = [this, &server](StudioServerHandle &h) {
		web_port_.store(h.WebViewerPort());
		server.store(&h);
		ready_.store(true);
	};
	const int port = LaunchReady();
	auto ui        = ClaimUi(port, "holder");
	ASSERT_TRUE(ui) << "the first browser UI of a headless server is the Active holder";
	ASSERT_TRUE(ui->SendBinary(web_client::Input()));
	ASSERT_FALSE(ReadUiBatch(*ui).empty()) << "the holder got no UI frame";

	const auto has = [&](mjtObj type, const char *name) {
		bool found = false;
		try {
			server.load()->WithBorrowedModel(
			    [&](const mjModel *model, const mjData *) { found = mj_name2id(model, type, name) >= 0; });
		} catch (const std::runtime_error &) {
			// Studio is between two models.
		}
		return found;
	};
	const auto drop = [&](const std::vector<std::pair<std::string, std::string>> &files) {
		WsClient socket(port, "/drop?sid=holder");
		for (const auto &[name, content] : files) {
			EXPECT_TRUE(socket.SendBinary(web_client::DropFrame(name, content)));
		}
		EXPECT_TRUE(socket.SendBinary(web_client::Bytes{}));
		socket.ReadUntilClose();
		EXPECT_EQ(socket.CloseCode(), 1000);
	};
	ASSERT_FALSE(has(mjOBJ_BODY, "dropped_body"));

	drop({ { "dropped/scene.xml", R"(<mujoco model="dropped"><worldbody><body name="dropped_body">
	  <freejoint/><geom size="0.1"/></body></worldbody></mujoco>)" } });
	EXPECT_TRUE(WaitUntil([&] { return has(mjOBJ_BODY, "dropped_body"); }, 20s)) << "the dropped MJCF never loaded";

	const auto read = [](const std::string &name) {
		std::ifstream in(std::string(TEST_RESOURCES_DIR) + "/" + name, std::ios::binary);
		return std::string((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
	};
	// A base with mass, so the default base mode (free base for a heavy root) compiles.
	std::string urdf                = read("two_link_robot.urdf");
	const std::string massless_base = "<link name=\"base_link\"/>";
	ASSERT_NE(urdf.find(massless_base), std::string::npos);
	urdf.replace(urdf.find(massless_base), massless_base.size(),
	             "<link name=\"base_link\"><inertial><mass value=\"1\"/><inertia ixx=\"0.01\" ixy=\"0\" ixz=\"0\" "
	             "iyy=\"0.01\" iyz=\"0\" izz=\"0.01\"/></inertial></link>");
	drop({ { "robot.urdf", urdf }, { "robot.srdf", read("two_link_robot.srdf") } });
	EXPECT_TRUE(WaitUntil([&] { return has(mjOBJ_JOINT, "joint_1"); }, 30s)) << "the dropped URDF never loaded";
	EXPECT_FALSE(has(mjOBJ_BODY, "dropped_body")) << "the dropped URDF replaces the previous model";
	EXPECT_EQ(Quit(), 0);
}

// Web Active is off: the holder is Passive, so its drop is refused and the model stays.
TEST_F(StudioServerWebViewer, PassiveDropDoesNotLoadModel)
{
	options_.allow_web_active = false;
	const int port            = LaunchReady();
	auto ui                   = ClaimUi(port, "holder");
	ASSERT_TRUE(ui);
	ASSERT_TRUE(ui->SendBinary(web_client::Input()));
	ASSERT_FALSE(ReadUiBatch(*ui).empty());

	WsClient socket(port, "/drop?sid=holder");
	socket.SendBinary(web_client::DropFrame("m.xml", "<mujoco/>"));
	socket.SendBinary(web_client::Bytes{});
	socket.ReadUntilClose();
	EXPECT_EQ(socket.CloseCode(), 4004);
	EXPECT_EQ(Quit(), 0);
}

TEST_F(StudioServerWebViewer, UiHolderCannotReset)
{
	// Web Active is opted out, so the holder is Passive even though the headless native window left the slot open.
	options_.allow_web_active = false;
	// A falling body only goes down; a reset would put it back at its start. Sim time cannot show a reset: without
	// rewind it stays monotonic across one.
	web_client::WriteFile(root_ / "fall.xml", R"(<mujoco>
  <worldbody><body pos="0 0 0"><freejoint/><geom size="0.1"/></body></worldbody></mujoco>)");
	options_.modelfile       = (root_ / "fall.xml").string();
	constexpr std::size_t kZ = 3; // time, then the free joint's x, y, z
	const int port           = LaunchReady();
	WsClient state(port, "/state");
	auto read_height = [&state] {
		const auto payload = state.ReadBinary();
		if (!payload) {
			throw std::runtime_error("no state payload");
		}
		state.SendText("state_ack");
		return StateValue(*payload, kZ);
	};
	double last = read_height();
	while (last > -0.05) {
		last = read_height();
	}

	// The headless native viewer is gone and Web Active is off: only the Web holder's own Passive lease refuses it.
	auto ui = ClaimUi(port, "holder");
	ASSERT_TRUE(ui);
	auto frame = [&ui](const web_client::Bytes &input) {
		ASSERT_TRUE(ui->SendBinary(input));
		const auto batch = ReadUiBatch(*ui);
		ASSERT_FALSE(batch.empty()) << "the holder got no UI frame";
		ASSERT_TRUE(ui->SendText("ui_ack=" + std::to_string(web_client::DrawFrameIndex(batch.back()))));
	};
	const int backspace = ImGuiKey_Backspace - ImGuiKey_NamedKey_BEGIN;
	frame(web_client::Input());
	for (int i = 0; i < 5; ++i) {
		frame(web_client::Input(backspace));
	}
	for (int i = 0; i < 3; ++i) {
		frame(web_client::Input());
	}

	for (int i = 0; i < 30; ++i) {
		const double height = read_height();
		ASSERT_LE(height, last) << "the falling body went back up: the Web holder reset the simulation";
		last = height;
	}
	EXPECT_EQ(Quit(), 0);
}

// Camera modes of ViewerInputState::camera_index (studio/ux/interaction.h).
constexpr int kTumbleCameraIdx = -3;
constexpr int kFreeCameraIdx   = -2;

/// The camera a state payload streams and the input mapping that goes with it.
struct StreamedCamera
{
	mjvCamera camera;
	mujoco::studio::ViewerInputState input;
};

/// Reads state payloads (acking each) until one satisfies `pred`; returns it, or nullopt after `limit` payloads.
std::optional<StreamedCamera> ReadCameraUntil(WsClient &state, const std::function<bool(const StreamedCamera &)> &pred,
                                              int limit = 200)
{
	for (int i = 0; i < limit; ++i) {
		const auto payload = state.ReadBinary();
		if (!payload) {
			return std::nullopt;
		}
		state.SendText("state_ack");
		mujoco::studio::StatePayloadView view;
		if (!mujoco::studio::ParseStatePayload(payload->data(), payload->size(), &view) || view.render_state == nullptr) {
			throw std::runtime_error("malformed state payload");
		}
		mujoco::studio::RenderStateView render;
		mujoco::studio::ParseRenderState(view.render_state, &render);
		const StreamedCamera streamed{ render.camera, view.viewer_input };
		if (pred(streamed)) {
			return streamed;
		}
	}
	return std::nullopt;
}

web_client::Bytes ClientCamera(const mjvCamera &camera, std::uint32_t generation)
{
	const mujoco::studio::ClientCameraMessage message = mujoco::studio::MakeClientCameraMessage(camera, generation);
	web_client::Bytes bytes(sizeof(message));
	std::memcpy(bytes.data(), &message, sizeof(message));
	return bytes;
}

/// The browser's orbit: a camera moved within the mode the host streamed.
mjvCamera Orbited(mjvCamera camera)
{
	camera.azimuth += 30;
	camera.elevation -= 5;
	camera.distance *= 2;
	camera.lookat[0] += 1;
	return camera;
}

bool SameView(const mjvCamera &a, const mjvCamera &b)
{
	return a.azimuth == b.azimuth && a.elevation == b.elevation && a.distance == b.distance &&
	       a.lookat[0] == b.lookat[0] && a.lookat[1] == b.lookat[1] && a.lookat[2] == b.lookat[2];
}

class StudioServerWebCamera : public StudioServerWebViewer
{
protected:
	/// Claims `/ui` as `sid` and draws its first frame, so the Web viewer's context exists.
	std::unique_ptr<WsClient> StartHolder(int port, const std::string &sid)
	{
		auto ui = ClaimUi(port, sid);
		if (!ui || !ui->SendBinary(web_client::Input()) || ReadUiBatch(*ui).empty()) {
			return nullptr;
		}
		return ui;
	}

	/// One UI frame of the holder's browser, optionally with a named key held.
	void UiFrame(WsClient &ui, std::optional<int> key = std::nullopt)
	{
		ASSERT_TRUE(ui.SendBinary(web_client::Input(key)));
		const auto batch = ReadUiBatch(ui);
		ASSERT_FALSE(batch.empty()) << "the holder got no UI frame";
		ASSERT_TRUE(ui.SendText("ui_ack=" + std::to_string(web_client::DrawFrameIndex(batch.back()))));
	}
};

// The Active holder's browser moves the camera itself; the host adopts it and streams it back, so the 3D view follows
// the orbit instead of staying where the host last put it.
TEST_F(StudioServerWebCamera, ActiveHolderOrbitIsAdoptedAndStreamedBack)
{
	const int port = LaunchReady();
	WsClient state(port, "/state?sid=holder");
	const auto ui = StartHolder(port, "holder");
	ASSERT_TRUE(ui) << "the first browser UI of a headless server is the Active holder";

	const auto start = ReadCameraUntil(state, [](const StreamedCamera &s) { return s.input.mouse_focus != 0; });
	ASSERT_TRUE(start) << "the Active holder's browser never got the mouse focus, so it cannot move the camera";
	EXPECT_EQ(start->input.camera_index, kTumbleCameraIdx);

	const mjvCamera orbit = Orbited(start->camera);
	ASSERT_TRUE(state.SendBinary(ClientCamera(orbit, start->input.camera_generation)));
	const auto echoed = ReadCameraUntil(state, [&](const StreamedCamera &s) { return SameView(s.camera, orbit); });
	ASSERT_TRUE(echoed) << "the host never adopted the camera the Active holder's browser sent";
	EXPECT_EQ(echoed->input.camera_generation, start->input.camera_generation)
	    << "an adopted browser camera is not a host change";
	EXPECT_EQ(Quit(), 0);
}

// A host-side camera change (here the next-camera key) starts a new generation, and a browser camera that still builds
// on the old one no longer undoes it.
TEST_F(StudioServerWebCamera, HostCameraChangeBumpsGenerationAndStaleOrbitIsDropped)
{
	const int port = LaunchReady();
	WsClient state(port, "/state?sid=holder");
	const auto ui = StartHolder(port, "holder");
	ASSERT_TRUE(ui);
	const auto start = ReadCameraUntil(state, [](const StreamedCamera &s) { return s.input.mouse_focus != 0; });
	ASSERT_TRUE(start);

	const int right_bracket = ImGuiKey_RightBracket - ImGuiKey_NamedKey_BEGIN;
	UiFrame(*ui, right_bracket);
	UiFrame(*ui);
	const auto switched = ReadCameraUntil(
	    state, [&](const StreamedCamera &s) { return s.input.camera_generation != start->input.camera_generation; });
	ASSERT_TRUE(switched) << "a host camera change never started a new generation";
	EXPECT_EQ(switched->input.camera_index, kFreeCameraIdx);

	const mjvCamera stale = Orbited(switched->camera);
	ASSERT_TRUE(state.SendBinary(ClientCamera(stale, start->input.camera_generation)));
	EXPECT_FALSE(ReadCameraUntil(
	    state, [&](const StreamedCamera &s) { return SameView(s.camera, stale); }, 40))
	    << "a browser camera built on an old generation overrode the host's change";
	EXPECT_EQ(Quit(), 0);
}

// Only the Active holder's browser drives the camera: a spectator's, or a Passive holder's, is never applied.
TEST_F(StudioServerWebCamera, SpectatorCameraIsDropped)
{
	const int port = LaunchReady();
	WsClient state(port, "/state?sid=holder");
	WsClient spectator(port, "/state?sid=spectator");
	const auto ui = StartHolder(port, "holder");
	ASSERT_TRUE(ui);
	const auto start = ReadCameraUntil(state, [](const StreamedCamera &s) { return s.input.mouse_focus != 0; });
	ASSERT_TRUE(start);

	const mjvCamera orbit = Orbited(start->camera);
	ASSERT_TRUE(spectator.SendBinary(ClientCamera(orbit, start->input.camera_generation)));
	EXPECT_FALSE(ReadCameraUntil(
	    state, [&](const StreamedCamera &s) { return SameView(s.camera, orbit); }, 40))
	    << "a spectator moved the controller's camera";
	EXPECT_EQ(Quit(), 0);
}

TEST_F(StudioServerWebCamera, PassiveHolderCameraIsDropped)
{
	options_.allow_web_active = false;
	const int port            = LaunchReady();
	WsClient state(port, "/state?sid=holder");
	const auto ui = StartHolder(port, "holder");
	ASSERT_TRUE(ui);
	const auto start = ReadCameraUntil(state, [](const StreamedCamera &) { return true; });
	ASSERT_TRUE(start);
	EXPECT_EQ(start->input.mouse_focus, 0) << "a Passive holder's browser must not move the camera itself";

	const mjvCamera orbit = Orbited(start->camera);
	ASSERT_TRUE(state.SendBinary(ClientCamera(orbit, start->input.camera_generation)));
	EXPECT_FALSE(ReadCameraUntil(
	    state, [&](const StreamedCamera &s) { return SameView(s.camera, orbit); }, 40))
	    << "a Passive holder's camera was applied";
	EXPECT_EQ(Quit(), 0);
}

TEST_F(StudioServerWebViewer, NoTakeWhileUiWindowClosed)
{
	const int port = LaunchReady();
	auto ui        = ClaimUi(port, "holder");
	ASSERT_TRUE(ui);
	ASSERT_TRUE(ui->SendBinary(web_client::Input()));
	const auto first = ReadUiBatch(*ui);
	ASSERT_FALSE(first.empty());
	const std::uint64_t first_index = web_client::DrawFrameIndex(first.back());

	// No ack: the batch stays in flight while the holder's input keeps frames coming.
	for (int i = 0; i < 20; ++i) {
		ASSERT_TRUE(ui->SendBinary(web_client::Input()));
		std::this_thread::sleep_for(20ms);
	}
	ASSERT_TRUE(ui->SendText("ui_ack=" + std::to_string(first_index)));
	const auto next = ReadUiBatch(*ui);
	ASSERT_FALSE(next.empty()) << "the server stopped sending UI frames";
	EXPECT_GT(web_client::DrawFrameIndex(next.back()), first_index);
	EXPECT_EQ(Quit(), 0) << "the server ended with an error";
}

TEST_F(StudioServerWebViewer, OversizedStatePayloadEndsServer)
{
	// mjSTATE_INTEGRATION carries userdata: 2.2 M mjtNum is about 17.6 MB, beyond the 16 MiB per-browser limit.
	web_client::WriteFile(root_ / "big.xml", R"(<mujoco><size nuserdata="2200000"/>
  <worldbody><body><freejoint/><geom size="0.1"/></body></worldbody></mujoco>)");
	options_.modelfile = (root_ / "big.xml").string();
	const int port     = LaunchReady();
	WsClient state(port, "/state");
	ASSERT_EQ(exited_.wait_for(30s), std::future_status::ready)
	    << "the server kept running with a state payload no browser can receive";
	worker_.join();
	try {
		exited_.get();
		FAIL() << "the server ended without an error";
	} catch (const std::runtime_error &e) {
		EXPECT_NE(std::string(e.what()).find("per-browser limit"), std::string::npos) << e.what();
	}
}

TEST_F(StudioServerWebViewer, ListenerFailureAbortsStartupWhenEnabled)
{
	web_.dist_dir = (root_ / "missing").string();
	Launch();
	ASSERT_EQ(exited_.wait_for(30s), std::future_status::ready) << "the server started without its web viewer";
	worker_.join();
	EXPECT_NE(exited_.get(), 0);
	EXPECT_FALSE(ready_.load());
}

#if MJR_ROS_VERSION == ROS_2
// The production entrypoint: parameters in, a listening viewer out. Port 0 must come back as the bound port.
TEST_F(StudioServerWebViewer, RosEntrypointStartsConfiguredViewer)
{
	if (!rclcpp::ok()) {
		rclcpp::init(0, nullptr);
	}
	rclcpp::NodeOptions node_options;
	node_options.automatically_declare_parameters_from_overrides(true);
	node_options.append_parameter_override("modelfile", std::string(TEST_MODEL_FILE));
	node_options.append_parameter_override("headless", true);
	node_options.append_parameter_override("unpause", true);
	node_options.append_parameter_override("web_viewer.enable", true);
	node_options.append_parameter_override("web_viewer.port", 0);
	node_options.append_parameter_override("web_viewer.dist_dir", web_.dist_dir);
	node_options.append_parameter_override("web_viewer.assets_dir", web_.assets_dir);
	auto node     = std::make_shared<rclcpp::Node>("web_entrypoint_test", node_options);
	auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
	executor->add_node(node);

	mujoco_nexus::ros::studio::RosStudioEmbedding embedding;
	embedding.quit_requested = [this] { return quit_.load(); };
	embedding.on_ready       = [this](StudioServerHandle &h, mujoco_nexus::ros::SensorHub &) {
      web_port_.store(h.WebViewerPort());
      ready_.store(true);
	};
	std::packaged_task<int()> task(
	    [&] { return mujoco_nexus::ros::studio::RunRosStudioServer(node, executor, "", &embedding); });
	exited_ = task.get_future();
	worker_ = std::thread(std::move(task));

	EXPECT_TRUE(WaitUntil([&] { return ready_.load() || exited_.wait_for(0s) == std::future_status::ready; }, 20s));
	ASSERT_TRUE(ready_.load()) << "the server never reported ready";
	EXPECT_GT(web_port_.load(), 0);
	EXPECT_EQ(Quit(), 0);
}
// The `realtime` parameter is applied once the host is ready; a negative value means as fast as possible.
TEST_F(StudioServerWebViewer, RosEntrypointAppliesTheRealtimeParameter)
{
	if (!rclcpp::ok()) {
		rclcpp::init(0, nullptr);
	}
	rclcpp::NodeOptions node_options;
	node_options.automatically_declare_parameters_from_overrides(true);
	node_options.append_parameter_override("modelfile", std::string(TEST_MODEL_FILE));
	node_options.append_parameter_override("headless", true);
	node_options.append_parameter_override("realtime", 0.25);
	auto node     = std::make_shared<rclcpp::Node>("realtime_entrypoint_test", node_options);
	auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
	executor->add_node(node);

	std::atomic<double> applied{ -1.0 };
	mujoco_nexus::ros::studio::RosStudioEmbedding embedding;
	embedding.quit_requested = [this] { return quit_.load(); };
	embedding.on_ready       = [&](StudioServerHandle &h, mujoco_nexus::ros::SensorHub &) {
      applied.store(h.RealTimeFactor());
      ready_.store(true);
	};
	std::packaged_task<int()> task(
	    [&] { return mujoco_nexus::ros::studio::RunRosStudioServer(node, executor, "", &embedding); });
	exited_ = task.get_future();
	worker_ = std::thread(std::move(task));

	ASSERT_TRUE(WaitUntil([&] { return ready_.load() || exited_.wait_for(0s) == std::future_status::ready; }, 20s));
	ASSERT_TRUE(ready_.load()) << "the server never reported ready";
	EXPECT_DOUBLE_EQ(applied.load(), 0.25);
	EXPECT_EQ(Quit(), 0);
}

// `num_steps` runs that many steps of the paused simulation and then ends the host, with no quit request.
TEST_F(StudioServerWebViewer, RosEntrypointEndsTheHostAfterNumSteps)
{
	if (!rclcpp::ok()) {
		rclcpp::init(0, nullptr);
	}
	rclcpp::NodeOptions node_options;
	node_options.automatically_declare_parameters_from_overrides(true);
	node_options.append_parameter_override("modelfile", std::string(TEST_MODEL_FILE));
	node_options.append_parameter_override("headless", true);
	node_options.append_parameter_override("num_steps", 5);
	auto node     = std::make_shared<rclcpp::Node>("num_steps_entrypoint_test", node_options);
	auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
	executor->add_node(node);

	mujoco_nexus::ros::studio::RosStudioEmbedding embedding;
	embedding.quit_requested = [this] { return quit_.load(); };
	std::packaged_task<int()> task(
	    [&] { return mujoco_nexus::ros::studio::RunRosStudioServer(node, executor, "", &embedding); });
	exited_ = task.get_future();
	worker_ = std::thread(std::move(task));

	ASSERT_TRUE(WaitUntil([&] { return exited_.wait_for(0s) == std::future_status::ready; }, 30s))
	    << "the host kept running after num_steps";
	EXPECT_EQ(exited_.get(), 0);
}

// Steps need a paused simulation, so asking for both is a startup error rather than a silent choice.
TEST_F(StudioServerWebViewer, RosEntrypointRefusesNumStepsWithUnpause)
{
	if (!rclcpp::ok()) {
		rclcpp::init(0, nullptr);
	}
	rclcpp::NodeOptions node_options;
	node_options.automatically_declare_parameters_from_overrides(true);
	node_options.append_parameter_override("modelfile", std::string(TEST_MODEL_FILE));
	node_options.append_parameter_override("headless", true);
	node_options.append_parameter_override("unpause", true);
	node_options.append_parameter_override("num_steps", 5);
	auto node     = std::make_shared<rclcpp::Node>("num_steps_unpause_test", node_options);
	auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
	executor->add_node(node);
	EXPECT_THROW(mujoco_nexus::ros::studio::RunRosStudioServer(node, executor, "", nullptr), std::invalid_argument);
}

// Every simulation service and the step action are served once the host is ready, and they reach the running host.
TEST_F(StudioServerWebViewer, RosEntrypointAdvertisesTheSimulationApi)
{
	if (!rclcpp::ok()) {
		rclcpp::init(0, nullptr);
	}
	rclcpp::NodeOptions node_options;
	node_options.automatically_declare_parameters_from_overrides(true);
	node_options.append_parameter_override("modelfile", std::string(TEST_MODEL_FILE));
	node_options.append_parameter_override("headless", true);
	auto node     = std::make_shared<rclcpp::Node>("rosapi_smoke", node_options);
	auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
	executor->add_node(node);
	std::thread spin_thread([&executor] { executor->spin(); });
	struct StopSpin
	{
		std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
		std::thread &thread;
		~StopSpin()
		{
			executor->cancel();
			thread.join();
		}
	} stop_spin{ executor, spin_thread };

	mujoco_nexus::ros::studio::RosStudioEmbedding embedding;
	embedding.quit_requested = [this] { return quit_.load(); };
	embedding.on_ready       = [this](StudioServerHandle &, mujoco_nexus::ros::SensorHub &) { ready_.store(true); };
	std::packaged_task<int()> task(
	    [&] { return mujoco_nexus::ros::studio::RunRosStudioServer(node, executor, "", &embedding); });
	exited_ = task.get_future();
	worker_ = std::thread(std::move(task));
	ASSERT_TRUE(WaitUntil([&] { return ready_.load() || exited_.wait_for(0s) == std::future_status::ready; }, 20s));
	ASSERT_TRUE(ready_.load()) << "the server never reported ready";

	auto client_node       = std::make_shared<rclcpp::Node>("rosapi_smoke_client");
	const char *services[] = { "attach_model",
		                        "detach_body",
		                        "set_pause",
		                        "reset",
		                        "shutdown",
		                        "reload",
		                        "reload_world",
		                        "set_rt_factor",
		                        "load_initial_joint_states",
		                        "set_gravity",
		                        "get_gravity",
		                        "set_body_state",
		                        "get_body_state",
		                        "set_geom_properties",
		                        "get_geom_properties",
		                        "set_eq_constraint_parameters",
		                        "get_eq_constraint_parameters",
		                        "get_sim_info",
		                        "get_loading_request_state",
		                        "get_plugin_stats" };
	for (const char *name : services) {
		const std::string full = std::string("/rosapi_smoke/") + name;
		EXPECT_TRUE(WaitUntil([&] { return client_node->get_service_names_and_types().count(full) > 0; }, 10s))
		    << full << " is not advertised";
	}

	auto sim_info = client_node->create_client<mujoco_ros_msgs::srv::GetSimInfo>("/rosapi_smoke/get_sim_info");
	ASSERT_TRUE(sim_info->wait_for_service(10s));
	auto info = sim_info->async_send_request(std::make_shared<mujoco_ros_msgs::srv::GetSimInfo::Request>());
	ASSERT_EQ(rclcpp::spin_until_future_complete(client_node, info, 10s), rclcpp::FutureReturnCode::SUCCESS);
	const auto sim_state = info.get()->state;
	EXPECT_TRUE(sim_state.model_valid);
	EXPECT_TRUE(sim_state.paused) << "the host starts paused";
	EXPECT_NE(sim_state.model_path.find("pendulum_world"), std::string::npos) << sim_state.model_path;

	using Step = mujoco_ros_msgs::action::Step;
	auto step  = rclcpp_action::create_client<Step>(client_node, "/rosapi_smoke/step");
	ASSERT_TRUE(step->wait_for_action_server(10s));
	Step::Goal goal;
	goal.num_steps = 3;
	auto accepted  = step->async_send_goal(goal);
	ASSERT_EQ(rclcpp::spin_until_future_complete(client_node, accepted, 10s), rclcpp::FutureReturnCode::SUCCESS);
	auto handle = accepted.get();
	ASSERT_NE(handle, nullptr);
	auto result = step->async_get_result(handle);
	ASSERT_EQ(rclcpp::spin_until_future_complete(client_node, result, 20s), rclcpp::FutureReturnCode::SUCCESS);
	const auto step_result = result.get();
	EXPECT_EQ(step_result.code, rclcpp_action::ResultCode::SUCCEEDED);
	EXPECT_TRUE(step_result.result->success);

	EXPECT_EQ(Quit(), 0);
}

// Joint states given as launch parameters are read by the entrypoint and written only when the service is called.
TEST_F(StudioServerWebViewer, RosEntrypointAppliesInitialJointParametersOnServiceCall)
{
	if (!rclcpp::ok()) {
		rclcpp::init(0, nullptr);
	}
	rclcpp::NodeOptions node_options;
	node_options.automatically_declare_parameters_from_overrides(true);
	node_options.append_parameter_override("modelfile", std::string(TEST_MODEL_FILE));
	node_options.append_parameter_override("headless", true);
	node_options.append_parameter_override("initial_joint_states.joint1", std::vector<double>{ 0.3 });
	node_options.append_parameter_override("initial_joint_states.joint2", std::vector<double>{ -0.4 });
	node_options.append_parameter_override("initial_joint_velocities.joint2", std::vector<double>{ 0.2 });
	auto node     = std::make_shared<rclcpp::Node>("rosapi_init_joints", node_options);
	auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
	executor->add_node(node);
	std::thread spin_thread([&executor] { executor->spin(); });
	struct StopSpin
	{
		std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
		std::thread &thread;
		~StopSpin()
		{
			executor->cancel();
			thread.join();
		}
	} stop_spin{ executor, spin_thread };

	std::atomic<StudioServerHandle *> handle{ nullptr };
	mujoco_nexus::ros::studio::RosStudioEmbedding embedding;
	embedding.quit_requested = [this] { return quit_.load(); };
	embedding.on_ready       = [this, &handle](StudioServerHandle &h, mujoco_nexus::ros::SensorHub &) {
      handle.store(&h);
      ready_.store(true);
	};
	std::packaged_task<int()> task(
	    [&] { return mujoco_nexus::ros::studio::RunRosStudioServer(node, executor, "", &embedding); });
	exited_ = task.get_future();
	worker_ = std::thread(std::move(task));
	ASSERT_TRUE(WaitUntil([&] { return ready_.load() || exited_.wait_for(0s) == std::future_status::ready; }, 20s))
	    << "the host refused to start with initial joint parameters";
	ASSERT_TRUE(ready_.load()) << "the server never reported ready";

	struct Joint
	{
		double qpos = 0;
		double qvel = 0;
	};
	const auto read_joint = [&handle](const char *name) {
		Joint joint;
		handle.load()->WithBorrowedModel([&](const mjModel *model, const mjData *data) {
			const int id = mj_name2id(model, mjOBJ_JOINT, name);
			ASSERT_GE(id, 0) << name;
			joint.qpos = data->qpos[model->jnt_qposadr[id]];
			joint.qvel = data->qvel[model->jnt_dofadr[id]];
		});
		return joint;
	};
	EXPECT_EQ(read_joint("joint1").qpos, 0.0) << "the host does not apply the parameters at startup";
	EXPECT_EQ(read_joint("joint2").qvel, 0.0);

	auto client_node = std::make_shared<rclcpp::Node>("rosapi_init_joints_client");
	auto load        = client_node->create_client<std_srvs::srv::Empty>("/rosapi_init_joints/load_initial_joint_states");
	ASSERT_TRUE(load->wait_for_service(10s));
	auto response = load->async_send_request(std::make_shared<std_srvs::srv::Empty::Request>());
	ASSERT_EQ(rclcpp::spin_until_future_complete(client_node, response, 10s), rclcpp::FutureReturnCode::SUCCESS);

	EXPECT_NEAR(read_joint("joint1").qpos, 0.3, 1e-9);
	EXPECT_NEAR(read_joint("joint2").qpos, -0.4, 1e-9);
	EXPECT_NEAR(read_joint("joint2").qvel, 0.2, 1e-9);
	EXPECT_EQ(read_joint("joint1").qvel, 0.0) << "a joint without a velocity entry is left alone";

	EXPECT_EQ(Quit(), 0);
}
#endif

} // namespace
