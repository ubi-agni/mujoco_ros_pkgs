#include <gtest/gtest.h>

#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/ros/offscreen_camera_publisher.hpp>
#include <mujoco_nexus/plugin_adapter.hpp>
#include <mujoco_nexus/rendering/offscreen_host.hpp>
#include <mujoco_nexus/ros/sensor_hub.hpp>
#include <mujoco_nexus/ros/server_context.hpp>

#include "middleware_fakes.hpp"
#include "offscreen_probe_backend.hpp"

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <mujoco/mujoco.h>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

namespace mujoco_nexus::ros {
namespace {

using middleware::MiddlewareCore;
using mujoco_nexus::middleware::test_support::FakeControlBackend;
using rendering::OffscreenHost;
using rendering::PlaneKind;
using rendering::PlaneMask;
using rendering::test_support::BackendProbe;
using rendering::test_support::ModelAndData;
using rendering::test_support::ProbeBackend;

class RecordingContext final : public ServerContext
{
public:
	using ServerContext::ServerContext;

	std::vector<std::vector<StaticTransform>> published;
	std::string last_registered;

protected:
	void PublishStaticTransforms(const std::vector<StaticTransform> &transforms,
	                             const StaticTransform &registered) override
	{
		published.push_back(transforms);
		last_registered = registered.child_frame;
	}
};

struct SeenGenerations
{
	ModelGeneration model;
	PluginGeneration plugin;
};

// Records what the context reports while the Plugin Host is loading it.
class GenerationProbeAdapter final : public IPluginAdapter
{
public:
	GenerationProbeAdapter(ServerContext &context, std::vector<SeenGenerations> &seen) : context_(context), seen_(seen)
	{
	}

	const std::string &Name() const override { return name_; }
	const std::string &Type() const override { return type_; }
	bool Load(const mjModel *, mjData *, std::string &) override
	{
		seen_.push_back({ context_.model_generation(), context_.plugin_generation() });
		return true;
	}
	void Control(const mjModel *, mjData *) override {}
	void Passive(const mjModel *, mjData *) override {}
	void Render(const mjModel *, mjData *, mjvScene *) override {}
	void LastStage(const mjModel *, mjData *) override {}
	void Reset() override {}
	void GeometryChanged(const mjModel *, mjData *, int) override {}
	PluginStat Statistics() const override { return {}; }
	void *BackendObject() override { return nullptr; }

private:
	ServerContext &context_;
	std::vector<SeenGenerations> &seen_;
	std::string name_ = "probe";
	std::string type_ = "test/GenerationProbe";
};

class GenerationProbeFactory final : public IPluginAdapterFactory
{
public:
	GenerationProbeFactory(ServerContext &context, std::vector<SeenGenerations> &seen) : context_(context), seen_(seen)
	{
	}
	std::vector<std::unique_ptr<IPluginAdapter>> CreateAdapters() override
	{
		std::vector<std::unique_ptr<IPluginAdapter>> adapters;
		adapters.push_back(std::make_unique<GenerationProbeAdapter>(context_, seen_));
		return adapters;
	}

private:
	ServerContext &context_;
	std::vector<SeenGenerations> &seen_;
};

TEST(ServerContext, PluginLoadSeesItsOwnGenerations)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	SensorHub sensors;
	RecordingContext context("mujoco_server", "/mujoco_server", core, sensors, nullptr);
	std::vector<SeenGenerations> seen;
	GenerationProbeFactory factory(context, seen);
	core.AttachPluginFactory(factory);

	core.RebindPlugins(nullptr, nullptr, ModelGeneration(7));
	core.RebindPlugins(nullptr, nullptr, ModelGeneration(8));

	ASSERT_EQ(seen.size(), 2u);
	EXPECT_EQ(seen[0].model.value(), 7u);
	EXPECT_EQ(seen[0].plugin.value(), 1u);
	EXPECT_EQ(seen[1].model.value(), 8u);
	EXPECT_EQ(seen[1].plugin.value(), 2u);
	EXPECT_EQ(context.model_generation().value(), 8u);
	EXPECT_EQ(context.plugin_generation().value(), 2u);
	core.QuiescePlugins();
}

// Reads description() from inside Load, where plugins first see it.
class DescriptionProbeAdapter final : public IPluginAdapter
{
public:
	DescriptionProbeAdapter(ServerContext &context, std::shared_ptr<const DescriptionSnapshot> &seen, bool &loaded)
	    : context_(context), seen_(seen), loaded_(loaded)
	{
	}

	const std::string &Name() const override { return name_; }
	const std::string &Type() const override { return type_; }
	bool Load(const mjModel *, mjData *, std::string &) override
	{
		seen_   = context_.description();
		loaded_ = true;
		return true;
	}
	void Control(const mjModel *, mjData *) override {}
	void Passive(const mjModel *, mjData *) override {}
	void Render(const mjModel *, mjData *, mjvScene *) override {}
	void LastStage(const mjModel *, mjData *) override {}
	void Reset() override {}
	void GeometryChanged(const mjModel *, mjData *, int) override {}
	PluginStat Statistics() const override { return {}; }
	void *BackendObject() override { return nullptr; }

private:
	ServerContext &context_;
	std::shared_ptr<const DescriptionSnapshot> &seen_;
	bool &loaded_;
	std::string name_ = "description_probe";
	std::string type_ = "test/DescriptionProbe";
};

class DescriptionProbeFactory final : public IPluginAdapterFactory
{
public:
	DescriptionProbeFactory(ServerContext &context, std::shared_ptr<const DescriptionSnapshot> &seen, bool &loaded)
	    : context_(context), seen_(seen), loaded_(loaded)
	{
	}
	std::vector<std::unique_ptr<IPluginAdapter>> CreateAdapters() override
	{
		std::vector<std::unique_ptr<IPluginAdapter>> adapters;
		adapters.push_back(std::make_unique<DescriptionProbeAdapter>(context_, seen_, loaded_));
		return adapters;
	}

private:
	ServerContext &context_;
	std::shared_ptr<const DescriptionSnapshot> &seen_;
	bool &loaded_;
};

TEST(ServerContext, DescriptionIsNullUnlessTheHostRecordedOne)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	SensorHub sensors;
	RecordingContext context("srv", "/srv", core, sensors, nullptr);
	std::shared_ptr<const DescriptionSnapshot> seen = std::make_shared<DescriptionSnapshot>();
	bool loaded                                     = false;
	DescriptionProbeFactory factory(context, seen, loaded);
	core.AttachPluginFactory(factory);

	EXPECT_EQ(context.description(), nullptr);
	core.RebindPlugins(nullptr, nullptr, ModelGeneration(1));
	ASSERT_TRUE(loaded);
	EXPECT_EQ(seen, nullptr) << "a plain MJCF model has no description";
	core.QuiescePlugins();
}

TEST(ServerContext, PluginLoadSeesTheRecordedDescription)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	SensorHub sensors;
	RecordingContext context("srv", "/srv", core, sensors, nullptr);
	std::shared_ptr<const DescriptionSnapshot> seen;
	bool loaded = false;
	DescriptionProbeFactory factory(context, seen, loaded);
	core.AttachPluginFactory(factory);

	auto snapshot           = std::make_shared<DescriptionSnapshot>();
	snapshot->urdf_text     = "<robot name=\"r\"/>";
	snapshot->srdf_text     = "<robot name=\"r\"><x/></robot>";
	snapshot->attach_prefix = "r0_";
	core.SetDescriptionSnapshot(snapshot);

	core.RebindPlugins(nullptr, nullptr, ModelGeneration(1));
	ASSERT_TRUE(loaded);
	ASSERT_NE(seen, nullptr);
	EXPECT_EQ(seen->urdf_text, "<robot name=\"r\"/>");
	EXPECT_EQ(seen->srdf_text, std::optional<std::string>("<robot name=\"r\"><x/></robot>"));
	EXPECT_EQ(seen->attach_prefix, "r0_");

	// A later generation of the same session (world reload, recompile) keeps it; the host may also clear it.
	seen.reset();
	core.RebindPlugins(nullptr, nullptr, ModelGeneration(2));
	EXPECT_EQ(seen, snapshot);
	core.SetDescriptionSnapshot(nullptr);
	EXPECT_EQ(context.description(), nullptr);
	core.QuiescePlugins();
}

TEST(ServerContext, ControlApiAndRuntimeFlagsComeFromTheCore)
{
	FakeControlBackend backend;
	backend.eval_mode = true;
	MiddlewareCore core(backend);
	SensorHub sensors;
	RecordingContext context("srv", "/ns/srv", core, sensors, nullptr);

	EXPECT_EQ(context.name(), "srv");
	EXPECT_EQ(context.server_namespace(), "/ns/srv");
	EXPECT_EQ(&context.sensors(), &sensors);
	EXPECT_TRUE(context.eval_mode());
	core.SetAdminHash("hunter2");
	EXPECT_EQ(context.admin_hash(), "hunter2");
}

// The plugin-facing Control API must not reach Plugin Host lifecycle or dispatch: a plugin could destroy itself
// mid-callback or wait on its own physics thread.
template <typename T, typename = void>
struct ExposesRebind : std::false_type
{};
template <typename T>
struct ExposesRebind<T, std::void_t<decltype(std::declval<T &>().RebindPlugins(nullptr, nullptr, ModelGeneration()))>>
    : std::true_type
{};
template <typename T, typename = void>
struct ExposesQuiesce : std::false_type
{};
template <typename T>
struct ExposesQuiesce<T, std::void_t<decltype(std::declval<T &>().QuiescePlugins())>> : std::true_type
{};
template <typename T, typename = void>
struct ExposesBlockingStep : std::false_type
{};
template <typename T>
struct ExposesBlockingStep<T, std::void_t<decltype(std::declval<T &>().Step(1, true))>> : std::true_type
{};
template <typename T, typename = void>
struct ExposesSetAdminHash : std::false_type
{};
template <typename T>
struct ExposesSetAdminHash<T, std::void_t<decltype(std::declval<T &>().SetAdminHash(std::string()))>> : std::true_type
{};
using PluginApi = std::remove_reference_t<decltype(std::declval<ServerContext &>().control_api())>;
static_assert(ExposesRebind<MiddlewareCore>::value && !ExposesRebind<PluginApi>::value);
static_assert(ExposesQuiesce<MiddlewareCore>::value && !ExposesQuiesce<PluginApi>::value);
static_assert(ExposesBlockingStep<MiddlewareCore>::value && !ExposesBlockingStep<PluginApi>::value);
static_assert(ExposesSetAdminHash<MiddlewareCore>::value && !ExposesSetAdminHash<PluginApi>::value);

TEST(ServerContext, ControlApiQueuesRequestsWithTheCoreRules)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	SensorHub sensors;
	RecordingContext context("srv", "/srv", core, sensors, nullptr);
	auto &control = context.control_api();

	EXPECT_FALSE(control.RequestPause(true, "wrong")) << "pausing still needs the admin hash";
	EXPECT_TRUE(backend.running);
	EXPECT_TRUE(control.RequestPause(true, "secret"));
	EXPECT_FALSE(backend.running);
	EXPECT_FALSE(control.GetControlSnapshot().running);

	backend.admit_steps = true;
	EXPECT_TRUE(control.RequestManualSteps(3));
	EXPECT_EQ(backend.admitted_steps, 3);
	EXPECT_TRUE(control.RequestReset());
	EXPECT_TRUE(control.RequestReload());
	EXPECT_EQ(backend.reset_requests, 1);
	EXPECT_EQ(backend.reload_requests, 1);

	EXPECT_FALSE(control.RequestShutdown("wrong"));
	EXPECT_EQ(backend.shutdown_calls, 0);
	EXPECT_TRUE(control.RequestShutdown("secret"));
	EXPECT_EQ(backend.shutdown_calls, 1);

	EXPECT_TRUE(control.GetRuntimeOptions().ok());
	backend.lifecycle = ModelLifecyclePhase::kLoading;
	EXPECT_FALSE(control.ApplyRuntimeOptions({}).ok()) << "the Loading Window still rejects option writes";
}

// A rejected factor must reach the plugin as an exception: a void setter that swallowed it would let a caller believe
// the simulation runs at a pace it does not.
TEST(ServerContext, ControlApiSetRealTimeFactorReachesTheHostAndPropagatesRejection)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	SensorHub sensors;
	RecordingContext context("srv", "/srv", core, sensors, nullptr);
	auto &control = context.control_api();

	control.SetRealTimeFactor(0.0);
	EXPECT_EQ(control.RealTimeFactor(), 0.0);
	control.SetRealTimeFactor(2.5);
	EXPECT_EQ(control.RealTimeFactor(), 2.5);
	EXPECT_EQ(core.RealTimeFactor(), 2.5);

	backend.reject_real_time_factor = true;
	EXPECT_THROW(control.SetRealTimeFactor(-1.0), std::invalid_argument);
	EXPECT_EQ(control.RealTimeFactor(), 2.5) << "a rejected factor must leave the prior one";
}

class ResetRequestingAdapter final : public IPluginAdapter
{
public:
	ResetRequestingAdapter(ServerContext &context, std::vector<bool> &results) : context_(context), results_(results) {}

	const std::string &Name() const override { return name_; }
	const std::string &Type() const override { return type_; }
	bool Load(const mjModel *, mjData *, std::string &) override { return true; }
	void Control(const mjModel *, mjData *) override
	{
		results_.push_back(context_.control_api().RequestReset());
		results_.push_back(context_.control_api().RequestReload());
	}
	void Passive(const mjModel *, mjData *) override {}
	void Render(const mjModel *, mjData *, mjvScene *) override {}
	void LastStage(const mjModel *, mjData *) override {}
	void Reset() override {}
	void GeometryChanged(const mjModel *, mjData *, int) override {}
	PluginStat Statistics() const override { return {}; }
	void *BackendObject() override { return nullptr; }

private:
	ServerContext &context_;
	std::vector<bool> &results_;
	std::string name_ = "resetter";
	std::string type_ = "test/ResetRequester";
};

class ResetRequestingFactory final : public IPluginAdapterFactory
{
public:
	ResetRequestingFactory(ServerContext &context, std::vector<bool> &results) : context_(context), results_(results) {}
	std::vector<std::unique_ptr<IPluginAdapter>> CreateAdapters() override
	{
		std::vector<std::unique_ptr<IPluginAdapter>> adapters;
		adapters.push_back(std::make_unique<ResetRequestingAdapter>(context_, results_));
		return adapters;
	}

private:
	ServerContext &context_;
	std::vector<bool> &results_;
};

TEST(ServerContext, ResetAndReloadFromAPluginCallbackFailOnAHostWithoutThem)
{
	FakeControlBackend backend;
	backend.reject_reset_reload = true;
	MiddlewareCore core(backend);
	SensorHub sensors;
	RecordingContext context("srv", "/srv", core, sensors, nullptr);
	std::vector<bool> results;
	ResetRequestingFactory factory(context, results);
	core.AttachPluginFactory(factory);
	core.RebindPlugins(nullptr, nullptr, ModelGeneration(1));

	EXPECT_NO_THROW(core.DispatchControl(ModelGeneration(1), nullptr, nullptr))
	    << "an unsupported request must not unwind through mj_step";
	EXPECT_EQ(results, (std::vector<bool>{ false, false }));
	EXPECT_EQ(backend.errors.size(), 2u) << "each rejected request is logged";
	EXPECT_EQ(core.ReadyPluginCount(), 1u) << "the requesting plugin stays loaded";
	EXPECT_TRUE(core.PluginDiagnostics().empty());
	core.QuiescePlugins();
}

TEST(ServerContext, OpenCameraWithoutHostFailsLoud)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	SensorHub sensors;
	RecordingContext context("srv", "/srv", core, sensors, nullptr);
	EXPECT_THROW(context.open_offscreen_camera("cam", std::chrono::milliseconds(10), PlaneMask::kRgb), std::logic_error);
}

TEST(ServerContext, OffscreenCameraHandleSetVisualFlag)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	SensorHub sensors;
	auto probe = std::make_shared<BackendProbe>();
	ModelAndData sim;
	OffscreenHost host(std::make_unique<ProbeBackend>(probe));
	ASSERT_TRUE(host.BindModel(*sim.model, ModelGeneration(1)).ok());
	RecordingContext context("srv", "/srv", core, sensors, &host);

	auto handle = context.open_offscreen_camera("cam", std::chrono::nanoseconds(1), PlaneMask::kRgb);
	handle->SetVisualFlag(mjVIS_COM, true);
	handle->SetGeomGroup(1, false);
	EXPECT_THROW(handle->SetVisualFlag(mjNVISFLAG, true), std::out_of_range);
	EXPECT_THROW(handle->SetGeomGroup(-1, true), std::out_of_range);

	// A second consumer with other options on the same camera fails loud instead of sharing pixels.
	EXPECT_THROW(context.open_offscreen_camera("cam", std::chrono::nanoseconds(1), PlaneMask::kRgb), std::logic_error);

	sim.data->time = 0.001;
	ASSERT_TRUE(host.Submit(*sim.data).ok());
	ASSERT_TRUE(probe->WaitForRenders(1));
	host.Shutdown();

	std::lock_guard<std::mutex> lock(probe->mutex);
	ASSERT_EQ(probe->rendered_options.size(), 1U);
	const auto &seen = probe->rendered_options.front();
	EXPECT_EQ(seen.flags[mjVIS_COM], 1);
	EXPECT_EQ(seen.geomgroup[1], 0);
	// Setting one field keeps the camera's other options (the viewer default hides group 2).
	EXPECT_EQ(seen.geomgroup[2], rendering::DefaultCameraVisualOptions().geomgroup[2]);
}

TEST(ServerContext, OpenCameraHandleGatesHostRenders)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	SensorHub sensors;
	auto probe = std::make_shared<BackendProbe>();
	ModelAndData sim;
	OffscreenHost host(std::make_unique<ProbeBackend>(probe));
	ASSERT_TRUE(host.BindModel(*sim.model, ModelGeneration(1)).ok());
	RecordingContext context("srv", "/srv", core, sensors, &host);

	sim.data->time = 0.001;
	ASSERT_TRUE(host.Submit(*sim.data).ok());
	EXPECT_EQ(probe->Renders(), 0) << "no open camera, no render";

	EXPECT_THROW(context.open_offscreen_camera("nope", std::chrono::nanoseconds(1), PlaneMask::kRgb),
	             std::invalid_argument);

	auto handle = context.open_offscreen_camera("cam", std::chrono::nanoseconds(1), PlaneMask::kRgb);
	ASSERT_NE(handle, nullptr);
	EXPECT_EQ(handle->camera_name(), "cam");
	sim.data->time = 0.002;
	ASSERT_TRUE(host.Submit(*sim.data).ok());
	ASSERT_TRUE(probe->WaitForRenders(1));
	// The next submit waits for the turn above, so its frame is committed when this returns.
	sim.data->time = 0.003;
	ASSERT_TRUE(host.Submit(*sim.data).ok());
	const auto lease = handle->AcquireLatest(PlaneKind::kRgb);
	ASSERT_TRUE(lease.has_value());
	EXPECT_GT(lease->simulation_time_ns(), 0);
	EXPECT_FALSE(handle->AcquireLatest(PlaneKind::kDepth).has_value());

	handle.reset();
	ASSERT_TRUE(probe->WaitForRenders(2));
	const int renders = probe->Renders();
	sim.data->time    = 0.004;
	host.Submit(*sim.data);
	sim.data->time = 0.005;
	host.Submit(*sim.data);
	EXPECT_EQ(probe->Renders(), renders) << "closing the handle must end its render demand";
	host.Shutdown();
}

TEST(ServerContext, StaticTransformsAccumulateAndReplaceByChildFrame)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	SensorHub sensors;
	RecordingContext context("srv", "/srv", core, sensors, nullptr);

	StaticTransform link{ "world", "cam_link", { 1.0, 2.0, 3.0 }, { 1.0, 0.0, 0.0, 0.0 } };
	StaticTransform optical{ "cam_link", "cam_optical_frame", { 0.0, 0.0, 0.0 }, { 0.0, -1.0, 0.0, 0.0 } };
	context.register_static_tf(link);
	context.register_static_tf(optical);
	link.position = { 4.0, 5.0, 6.0 };
	context.register_static_tf(link);

	ASSERT_EQ(context.published.size(), 3u);
	const auto &last = context.published.back();
	ASSERT_EQ(last.size(), 2u);
	EXPECT_EQ(last[0].child_frame, "cam_link");
	EXPECT_DOUBLE_EQ(last[0].position[0], 4.0);
	EXPECT_EQ(last[1].child_frame, "cam_optical_frame");
	EXPECT_DOUBLE_EQ(last[1].orientation[1], -1.0);
	EXPECT_EQ(context.last_registered, "cam_link");
}

struct SinkRecord
{
	std::mutex mutex;
	std::condition_variable changed;
	std::vector<ServerCamera> advertised;
	PlaneMask subscribed = PlaneMask::kNone;
	std::vector<std::pair<PlaneKind, std::uint64_t>> published;
	std::vector<std::size_t> published_bytes;

	void Subscribe(PlaneMask planes)
	{
		std::lock_guard<std::mutex> lock(mutex);
		subscribed = planes;
	}
	std::size_t Published()
	{
		std::lock_guard<std::mutex> lock(mutex);
		return published.size();
	}
};

class RecordingSink final : public CameraStreamSink
{
public:
	explicit RecordingSink(std::shared_ptr<SinkRecord> record) : record_(std::move(record)) {}

	Stream Advertise(ServerCamera &camera) override
	{
		std::lock_guard<std::mutex> lock(record_->mutex);
		record_->advertised.push_back(camera);
		return { PlaneMask::kRgb | PlaneMask::kDepth, std::chrono::nanoseconds(1) };
	}
	PlaneMask SubscribedPlanes(std::size_t) const override
	{
		std::lock_guard<std::mutex> lock(record_->mutex);
		return record_->subscribed;
	}
	void Publish(std::size_t, PlaneKind plane, const rendering::FrameLease &lease) override
	{
		std::lock_guard<std::mutex> lock(record_->mutex);
		record_->published.emplace_back(plane, lease.capture_id());
		record_->published_bytes.push_back(lease.bytes().size());
		record_->changed.notify_all();
	}

private:
	std::shared_ptr<SinkRecord> record_;
};

// Steps the simulation until `done` holds, as a running physics loop would.
template <typename Done>
bool SubmitUntil(OffscreenHost &host, mjData &data, Done done)
{
	const auto deadline = std::chrono::steady_clock::now() + rendering::test_support::kWakeBound;
	while (std::chrono::steady_clock::now() < deadline) {
		data.time += 0.001;
		host.Submit(data);
		if (done()) {
			return true;
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}
	return false;
}

TEST(OffscreenCameraPublisher, LoadRegistersCameraFramesAndAdvertises)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	SensorHub sensors;
	auto probe = std::make_shared<BackendProbe>();
	ModelAndData sim;
	OffscreenHost host(std::make_unique<ProbeBackend>(probe));
	ASSERT_TRUE(host.BindModel(*sim.model, ModelGeneration(1)).ok());
	RecordingContext context("srv", "/srv", core, sensors, &host);
	auto record = std::make_shared<SinkRecord>();

	{
		OffscreenCameraPublisher publisher(context, [record] { return std::make_unique<RecordingSink>(record); });
		std::string error;
		ASSERT_TRUE(publisher.Load(sim.model, sim.data, error)) << error;

		ASSERT_EQ(record->advertised.size(), 1u);
		EXPECT_EQ(record->advertised[0].name, "cam");
		EXPECT_EQ(record->advertised[0].body_frame, "arm");
		EXPECT_EQ(record->advertised[0].width, 8);
		EXPECT_EQ(record->advertised[0].height, 6);
		ASSERT_FALSE(context.published.empty());
		const auto &frames = context.published.back();
		ASSERT_EQ(frames.size(), 2u);
		EXPECT_EQ(frames[0].parent_frame, "arm");
		EXPECT_EQ(frames[0].child_frame, "cam_link");
		EXPECT_EQ(frames[1].parent_frame, "cam_link");
		EXPECT_EQ(frames[1].child_frame, "cam_optical_frame");
	}
	host.Shutdown();
}

TEST(OffscreenCameraPublisher, LoadFailsClosedForUnnamedParentBody)
{
	// World is named "world" in MuJoCo 4.x; an unnamed child body has no TF frame.
	const ModelAndData sim(R"(<mujoco>
	  <visual><global offwidth="8" offheight="6"/></visual>
	  <worldbody><body><geom size="0.1"/><camera name="cam"/></body></worldbody>
	</mujoco>)");
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	SensorHub sensors;
	RecordingContext context("srv", "/srv", core, sensors, nullptr);
	auto record = std::make_shared<SinkRecord>();

	OffscreenCameraPublisher publisher(context, [record] { return std::make_unique<RecordingSink>(record); });
	std::string error;
	EXPECT_FALSE(publisher.Load(sim.model, sim.data, error));
	EXPECT_NE(error.find("unnamed parent body"), std::string::npos) << error;
	EXPECT_TRUE(record->advertised.empty()) << "DescribeServerCameras fails before Advertise";
	EXPECT_EQ(publisher.Statistics().load_time, -1.0);
}

TEST(OffscreenCameraPublisher, LoadOncePerPluginGeneration)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	SensorHub sensors;
	auto probe = std::make_shared<BackendProbe>();
	ModelAndData sim;
	OffscreenHost host(std::make_unique<ProbeBackend>(probe));
	ASSERT_TRUE(host.BindModel(*sim.model, ModelGeneration(1)).ok());
	RecordingContext context("srv", "/srv", core, sensors, &host);
	auto record = std::make_shared<SinkRecord>();

	OffscreenCameraPublisher publisher(context, [record] { return std::make_unique<RecordingSink>(record); });
	std::string error;
	ASSERT_TRUE(publisher.Load(sim.model, sim.data, error)) << error;
	EXPECT_FALSE(publisher.Load(sim.model, sim.data, error));
	EXPECT_NE(error.find("loaded once"), std::string::npos) << error;
	host.Shutdown();
}

class OversizedSink final : public CameraStreamSink
{
public:
	Stream Advertise(ServerCamera &camera) override
	{
		camera.width  = 4096;
		camera.height = 4096;
		return { PlaneMask::kRgb, std::chrono::nanoseconds(1) };
	}
	PlaneMask SubscribedPlanes(std::size_t) const override { return PlaneMask::kNone; }
	void Publish(std::size_t, PlaneKind, const rendering::FrameLease &) override {}
};

TEST(OffscreenCameraPublisher, LoadClearsSinkWhenResolutionUpdateFails)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	SensorHub sensors;
	auto probe = std::make_shared<BackendProbe>();
	ModelAndData sim;
	OffscreenHost host(std::make_unique<ProbeBackend>(probe));
	ASSERT_TRUE(host.BindModel(*sim.model, ModelGeneration(1)).ok());
	RecordingContext context("srv", "/srv", core, sensors, &host);

	int sinks_built = 0;
	OffscreenCameraPublisher publisher(context, [&] {
		++sinks_built;
		return std::make_unique<OversizedSink>();
	});
	std::string error;
	EXPECT_FALSE(publisher.Load(sim.model, sim.data, error));
	EXPECT_FALSE(error.empty());
	EXPECT_EQ(sinks_built, 1);
	EXPECT_EQ(publisher.Statistics().load_time, -1.0) << "failed Load must not mark the publisher ready";

	// Sink and cameras cleared, worker never started: a second Load is allowed and can succeed with a sane sink.
	auto record = std::make_shared<SinkRecord>();
	OffscreenCameraPublisher retry(context, [record] { return std::make_unique<RecordingSink>(record); });
	ASSERT_TRUE(retry.Load(sim.model, sim.data, error)) << error;
	host.Shutdown();
}

TEST(OffscreenCameraPublisher, PublishesEachCaptureOnceAndOnlyWhileSubscribed)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	SensorHub sensors;
	auto probe = std::make_shared<BackendProbe>();
	ModelAndData sim;
	OffscreenHost host(std::make_unique<ProbeBackend>(probe));
	ASSERT_TRUE(host.BindModel(*sim.model, ModelGeneration(1)).ok());
	RecordingContext context("srv", "/srv", core, sensors, &host);
	auto record = std::make_shared<SinkRecord>();

	{
		OffscreenCameraPublisher publisher(
		    context, [record] { return std::make_unique<RecordingSink>(record); }, std::chrono::milliseconds(1));
		std::string error;
		ASSERT_TRUE(publisher.Load(sim.model, sim.data, error)) << error;

		for (int step = 0; step < 20; ++step) {
			sim.data->time += 0.001;
			host.Submit(*sim.data);
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
		}
		EXPECT_EQ(probe->Renders(), 0) << "no subscriber, no render";
		EXPECT_EQ(record->Published(), 0u);

		record->Subscribe(PlaneMask::kRgb);
		ASSERT_TRUE(SubmitUntil(host, *sim.data, [&] { return record->Published() >= 3; }));
		record->Subscribe(PlaneMask::kNone);
		{
			std::lock_guard<std::mutex> lock(record->mutex);
			std::vector<std::uint64_t> captures;
			for (const auto &[plane, capture] : record->published) {
				EXPECT_EQ(plane, PlaneKind::kRgb) << "only the subscribed plane is published";
				captures.push_back(capture);
			}
			EXPECT_TRUE(std::is_sorted(captures.begin(), captures.end()));
			EXPECT_EQ(std::adjacent_find(captures.begin(), captures.end()), captures.end())
			    << "a capture is published once";
			EXPECT_EQ(record->published_bytes.front(), 8u * 6u * 3u);
		}

		// The worker closes the camera within a poll period; afterwards physics no longer causes renders.
		std::this_thread::sleep_for(std::chrono::milliseconds(50));
		host.Submit(*sim.data);
		const int renders = probe->Renders();
		for (int step = 0; step < 10; ++step) {
			sim.data->time += 0.001;
			host.Submit(*sim.data);
		}
		EXPECT_EQ(probe->Renders(), renders) << "unsubscribing must end the render demand";
	}
	host.Shutdown();
}

// Claims one DOF param from Load and keeps the handle, the way a friction plugin would.
class ClaimingAdapter final : public IPluginAdapter
{
public:
	ClaimingAdapter(ServerContext &context, DofParamHandle &handle) : context_(context), handle_(handle) {}

	const std::string &Name() const override { return name_; }
	const std::string &Type() const override { return type_; }
	bool Load(const mjModel *, mjData *, std::string &) override
	{
		handle_ = context_.claim_dof_param("j", ModelEditField::kDofFrictionloss);
		context_.dof_param_writer().set(handle_, 0.25);
		return true;
	}
	void Control(const mjModel *, mjData *) override {}
	void Passive(const mjModel *, mjData *) override {}
	void Render(const mjModel *, mjData *, mjvScene *) override {}
	void LastStage(const mjModel *, mjData *) override {}
	void Reset() override {}
	void GeometryChanged(const mjModel *, mjData *, int) override {}
	PluginStat Statistics() const override { return {}; }
	void *BackendObject() override { return nullptr; }

private:
	ServerContext &context_;
	DofParamHandle &handle_;
	std::string name_ = "claiming";
	std::string type_ = "test/Claiming";
};

class ClaimingFactory final : public IPluginAdapterFactory
{
public:
	ClaimingFactory(ServerContext &context, DofParamHandle &handle) : context_(context), handle_(handle) {}
	std::vector<std::unique_ptr<IPluginAdapter>> CreateAdapters() override
	{
		std::vector<std::unique_ptr<IPluginAdapter>> adapters;
		adapters.push_back(std::make_unique<ClaimingAdapter>(context_, handle_));
		return adapters;
	}

private:
	ServerContext &context_;
	DofParamHandle &handle_;
};

TEST(ServerContext, PluginClaimsDofParamInLoadAndBatchOnItIsRejected)
{
	char err[512] = "";
	mjSpec *spec  = mj_parseXMLString(R"(<mujoco><worldbody><body><joint name="j" type="hinge" frictionloss="0.1"/>
	  <geom size="0.1" mass="1"/></body></worldbody></mujoco>)",
	                                  nullptr, err, sizeof(err));
	ASSERT_NE(spec, nullptr) << err;
	mjModel *model = mj_compile(spec, nullptr);
	mj_deleteSpec(spec);
	ASSERT_NE(model, nullptr);
	mjData *data = mj_makeData(model);

	FakeControlBackend backend;
	MiddlewareCore core(backend);
	SensorHub sensors;
	RecordingContext context("srv", "/srv", core, sensors, nullptr);
	DofParamHandle handle;
	ClaimingFactory factory(context, handle);
	core.AttachPluginFactory(factory);

	// Outside the Load window the claim has no model to resolve against.
	EXPECT_THROW(context.claim_dof_param("j", ModelEditField::kDofFrictionloss), std::logic_error);

	PluginLoadReport report;
	{
		mujoco_nexus::middleware::ScopedDofWriteWindow window(core, *model, ModelGeneration(1),
		                                                      mujoco_nexus::middleware::DofWriteWindowKind::kLoad);
		report = core.RebindPlugins(model, data, ModelGeneration(1));
	}
	EXPECT_TRUE(report.failures.empty());
	EXPECT_TRUE(handle.valid());

	ModelEditBatch batch;
	batch.joint_edits.push_back({ "j", ModelEditField::kDofFrictionloss, 0.5 });
	const auto result = context.PollModelEditBatch(context.SubmitModelEditBatch(batch));
	ASSERT_TRUE(result.has_value());
	EXPECT_FALSE(result->ok);
	EXPECT_NE(result->reason.find("claimed"), std::string::npos) << result->reason;

	// Set after the window closed (as from Control/Passive) is refused.
	EXPECT_THROW(context.dof_param_writer().set(handle, 1.0), std::logic_error);

	core.QuiescePlugins();
	mj_deleteData(data);
	mj_deleteModel(model);
}

TEST(ServerContext, ModelEditBatchSubmitPendingThenCompleted)
{
	char err[512] = "";
	mjSpec *spec  = mj_parseXMLString(R"(<mujoco><worldbody><body><joint name="j" type="hinge" armature="0.1"/>
	  <geom size="0.1" mass="1"/></body></worldbody></mujoco>)",
	                                  nullptr, err, sizeof(err));
	ASSERT_NE(spec, nullptr) << err;
	mjModel *model = mj_compile(spec, nullptr);
	mj_deleteSpec(spec);
	ASSERT_NE(model, nullptr);
	mjData *data = mj_makeData(model);

	FakeControlBackend backend;
	MiddlewareCore core(backend);
	SensorHub sensors;
	RecordingContext context("mujoco_server", "/mujoco_server", core, sensors, nullptr);

	ModelEditBatch batch;
	batch.joint_edits.push_back({ "j", ModelEditField::kDofArmature, 0.5 });
	const ModelEditBatchId id = context.SubmitModelEditBatch(batch);
	EXPECT_NE(id, 0u);
	EXPECT_FALSE(context.PollModelEditBatch(id).has_value());
	EXPECT_DOUBLE_EQ(model->dof_armature[0], 0.1) << "submit must not touch the model";

	core.ApplyPendingModelEdits(*model, *data);
	const auto result = context.PollModelEditBatch(id);
	ASSERT_TRUE(result.has_value());
	EXPECT_TRUE(result->ok) << result->reason;
	EXPECT_DOUBLE_EQ(model->dof_armature[0], 0.5);

	ModelEditBatch bad;
	bad.joint_edits.push_back({ "nope", ModelEditField::kDofArmature, 1.0 });
	const ModelEditBatchId bad_id = context.SubmitModelEditBatch(bad);
	EXPECT_NE(bad_id, id);
	core.ApplyPendingModelEdits(*model, *data);
	const auto bad_result = context.PollModelEditBatch(bad_id);
	ASSERT_TRUE(bad_result.has_value());
	EXPECT_FALSE(bad_result->ok);
	EXPECT_FALSE(bad_result->reason.empty());

	mj_deleteData(data);
	mj_deleteModel(model);
}

} // namespace
} // namespace mujoco_nexus::ros
