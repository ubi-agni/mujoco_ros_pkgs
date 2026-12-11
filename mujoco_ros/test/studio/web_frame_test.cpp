// The web viewer's publish path (state capture, payload, 60 Hz gate, model bundles on a worker) and the Web viewer's
// headless UI frame in the LaunchStudio loop, driven through the LauncherConfig web_ui callbacks.

#include <gtest/gtest.h>

#include <imgui.h>
#include <mujoco/mujoco.h>
#include <mujoco_nexus/studio/web/model_store.hpp>
#include <mujoco_nexus/studio/web/web_frame.hpp>
#include <state_payload.h>
#include <studio/launcher.h>
#include <studio/ux/viewer_role.h>
#include <studio/web/web_ui_port.h>

#include <atomic>
#include <cfloat>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <new>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

// Counts operator new calls on this thread while enabled.
thread_local bool count_allocations = false;
thread_local int allocations        = 0;

} // namespace

void *operator new(std::size_t size)
{
	if (count_allocations) {
		++allocations;
	}
	if (void *p = std::malloc(size == 0 ? 1 : size)) {
		return p;
	}
	throw std::bad_alloc();
}

// Replaced too, so every allocation that reaches the replaced delete comes from malloc; sanitizers otherwise supply
// their own nothrow new.
void *operator new(std::size_t size, const std::nothrow_t &) noexcept
{
	if (count_allocations) {
		++allocations;
	}
	return std::malloc(size == 0 ? 1 : size);
}

void operator delete(void *p) noexcept
{
	std::free(p);
}

void operator delete(void *p, std::size_t) noexcept
{
	std::free(p);
}

namespace {

using mujoco::studio::Bytes;
using mujoco::studio::WebUiPort;
using mujoco_nexus::studio::web::ActiveViewState;
using mujoco_nexus::studio::web::BuildStatePayload;
using mujoco_nexus::studio::web::CaptureState;
using mujoco_nexus::studio::web::ClientCameraSync;
using mujoco_nexus::studio::web::Clock;
using mujoco_nexus::studio::web::ControllerView;
using mujoco_nexus::studio::web::ModelStore;
using mujoco_nexus::studio::web::PublishGate;
using mujoco_nexus::studio::web::WebStatePublisher;
using mujoco_nexus::studio::web::WebStateSlot;
using namespace std::chrono_literals;

constexpr char kOneBody[] = R"(
<mujoco>
  <option timestep="0.002"/>
  <worldbody>
    <body pos="3 0 1">
      <freejoint/>
      <geom type="box" size="0.1 0.2 0.3"/>
    </body>
  </worldbody>
</mujoco>)";

constexpr char kTwoBodies[] = R"(
<mujoco>
  <worldbody>
    <body pos="0 0 1">
      <freejoint/>
      <geom type="sphere" size="0.1"/>
    </body>
    <body pos="1 0 1">
      <joint type="hinge"/>
      <geom type="capsule" size="0.05 0.2"/>
    </body>
  </worldbody>
</mujoco>)";

struct ModelDeleter
{
	void operator()(mjModel *m) const { mj_deleteModel(m); }
};
struct DataDeleter
{
	void operator()(mjData *d) const { mj_deleteData(d); }
};
using ModelPtr = std::unique_ptr<mjModel, ModelDeleter>;
using DataPtr  = std::unique_ptr<mjData, DataDeleter>;

ModelPtr Compile(const char *xml)
{
	char error[1000] = "";
	mjSpec *spec     = mj_parseXMLString(xml, nullptr, error, sizeof(error));
	if (spec == nullptr) {
		throw std::runtime_error(error);
	}
	mjModel *model = mj_compile(spec, nullptr);
	mj_deleteSpec(spec);
	if (model == nullptr) {
		throw std::runtime_error("compile failed");
	}
	return ModelPtr(model);
}

struct Sim
{
	explicit Sim(const char *xml) : model(Compile(xml)), data(mj_makeData(model.get()))
	{
		for (int i = 0; i < model->nq; ++i) {
			data->qpos[i] += 0.01 * (i + 1);
		}
		mj_forward(model.get(), data.get());
	}
	ModelPtr model;
	DataPtr data;
};

std::vector<mjtNum> IntegrationState(const mjModel &m, const mjData &d)
{
	std::vector<mjtNum> state(mj_stateSize(&m, mjSTATE_INTEGRATION));
	mj_getState(&m, &d, state.data(), mjSTATE_INTEGRATION);
	return state;
}

struct Parsed
{
	mujoco::studio::StatePayloadView view;
	mujoco::studio::RenderStateView render;
	std::vector<mjtNum> state;
};

Parsed Parse(const std::vector<std::byte> &payload)
{
	Parsed parsed;
	if (!mujoco::studio::ParseStatePayload(payload.data(), payload.size(), &parsed.view) ||
	    parsed.view.render_state == nullptr) {
		throw std::runtime_error("malformed state payload");
	}
	mujoco::studio::ParseRenderState(parsed.view.render_state, &parsed.render);
	parsed.state.resize(parsed.view.physics_bytes / sizeof(mjtNum));
	std::memcpy(parsed.state.data(), parsed.view.physics, parsed.view.physics_bytes);
	return parsed;
}

template <typename Pred>
bool WaitFor(Pred pred, std::chrono::milliseconds limit = 5s)
{
	const auto deadline = std::chrono::steady_clock::now() + limit;
	while (!pred()) {
		if (std::chrono::steady_clock::now() > deadline) {
			return false;
		}
		std::this_thread::sleep_for(1ms);
	}
	return true;
}

// ---- Payload ----

TEST(WebFrame, PayloadRenderBlockUsesLiveModel)
{
	Sim sim(kOneBody);
	// The browser renders the served bundle; the payload must carry what changed in the live model since.
	const ModelPtr bundle(mj_copyModel(nullptr, sim.model.get()));
	sim.model->opt.timestep    = 0.0123;
	sim.model->vis.global.fovy = 33;
	sim.model->stat.meansize   = 0.77;

	WebStateSlot slot;
	CaptureState(*sim.model, *sim.data, slot);
	const Parsed p = Parse(BuildStatePayload(*bundle, slot, 0xabcdef12u));

	EXPECT_EQ(p.view.model_crc32, 0xabcdef12u);
	EXPECT_EQ(p.view.physics_spec, mjSTATE_INTEGRATION);
	EXPECT_EQ(p.state, IntegrationState(*sim.model, *sim.data));
	EXPECT_DOUBLE_EQ(p.render.opt.timestep, 0.0123);
	EXPECT_FLOAT_EQ(p.render.vis.global.fovy, 33);
	EXPECT_DOUBLE_EQ(p.render.stat.meansize, 0.77);
}

TEST(WebFrame, PayloadCameraFramesScene)
{
	Sim sim(kOneBody);
	ASSERT_GT(sim.model->stat.center[0], 1.0) << "the scene must sit away from the origin";
	WebStateSlot slot;
	CaptureState(*sim.model, *sim.data, slot);
	const Parsed p = Parse(BuildStatePayload(*sim.model, slot, 1));

	EXPECT_EQ(p.render.camera.type, mjCAMERA_FREE);
	for (int i = 0; i < 3; ++i) {
		EXPECT_NEAR(p.render.camera.lookat[i], sim.model->stat.center[i], 1e-9) << i;
	}
	EXPECT_GE(p.render.camera.distance, sim.model->stat.extent) << "the camera must see the whole scene";

	EXPECT_EQ(p.view.viewer_input.mouse_focus, 0) << "a spectator never drives the viewer's input mapping";
	EXPECT_EQ(p.view.viewer_input.keyboard_focus, 0);
	EXPECT_EQ(p.view.extra_geom_count, 0u);
}

mjvOption VacantVisOptions()
{
	mjvOption options;
	mjv_defaultOption(&options);
	options.geomgroup[2] = 0;
	return options;
}

TEST(WebFrame, VacantActivePayloadHidesGeomGroup2)
{
	Sim sim(kOneBody);
	WebStateSlot slot;
	CaptureState(*sim.model, *sim.data, slot);
	const Parsed p = Parse(BuildStatePayload(*sim.model, slot, 1, nullptr, nullptr));

	const mjvOption expected = VacantVisOptions();
	EXPECT_EQ(std::memcmp(&p.render.vis_options, &expected, sizeof(mjvOption)), 0);
	EXPECT_EQ(p.render.vis_options.geomgroup[2], 0);
	mjvPerturb default_perturb;
	mjv_defaultPerturb(&default_perturb);
	EXPECT_EQ(std::memcmp(&p.render.perturb, &default_perturb, sizeof(mjvPerturb)), 0);
	for (int i = 0; i < mjNRNDFLAG; ++i) {
		EXPECT_EQ(p.render.render_flags[i], mjRNDSTRING[i][1][0] == '1' ? 1 : 0) << i;
	}
}

TEST(WebFrame, PayloadUsesActiveVisOptionsNotStockDefaults)
{
	Sim sim(kOneBody);
	WebStateSlot slot;
	CaptureState(*sim.model, *sim.data, slot);
	ActiveViewState active{};
	mjv_defaultOption(&active.vis_options);
	mjv_defaultPerturb(&active.perturb);
	active.vis_options.flags[mjVIS_CONVEXHULL] = !active.vis_options.flags[mjVIS_CONVEXHULL];
	active.vis_options.geomgroup[2]            = 1;
	std::fill(std::begin(active.render_flags), std::end(active.render_flags), 0);
	active.render_flags[mjRND_WIREFRAME] = 1;
	const Parsed p                       = Parse(BuildStatePayload(*sim.model, slot, 1, nullptr, &active));

	EXPECT_EQ(std::memcmp(&p.render.vis_options, &active.vis_options, sizeof(mjvOption)), 0);
	const mjvOption vacant = VacantVisOptions();
	EXPECT_NE(p.render.vis_options.flags[mjVIS_CONVEXHULL], vacant.flags[mjVIS_CONVEXHULL]);
	for (int i = 0; i < mjNRNDFLAG; ++i) {
		EXPECT_EQ(p.render.render_flags[i], active.render_flags[i]) << i;
	}
}

TEST(WebFrame, PayloadCarriesActivePerturbSelect)
{
	Sim sim(kTwoBodies);
	WebStateSlot slot;
	CaptureState(*sim.model, *sim.data, slot);
	ActiveViewState active{};
	mjv_defaultOption(&active.vis_options);
	mjv_defaultPerturb(&active.perturb);
	active.perturb.select = 1;
	active.perturb.active = mjPERT_TRANSLATE;
	const Parsed p        = Parse(BuildStatePayload(*sim.model, slot, 1, nullptr, &active));

	EXPECT_EQ(p.render.perturb.select, 1);
	EXPECT_EQ(p.render.perturb.active, mjPERT_TRANSLATE);
}

TEST(WebFrame, PayloadCarriesTheControllersCameraAndInputMapping)
{
	Sim sim(kOneBody);
	WebStateSlot slot;
	CaptureState(*sim.model, *sim.data, slot);
	ControllerView view;
	mjv_defaultFreeCamera(sim.model.get(), &view.camera);
	view.camera.azimuth    = 33;
	view.camera.elevation  = -12;
	view.camera.distance   = 4.5;
	view.camera.lookat[0]  = 2;
	view.camera_index      = -2;
	view.mouse_focus       = true;
	view.keyboard_focus    = true;
	view.camera_generation = 7;
	const Parsed p         = Parse(BuildStatePayload(*sim.model, slot, 1, &view));

	EXPECT_EQ(p.render.camera.azimuth, 33);
	EXPECT_EQ(p.render.camera.elevation, -12);
	EXPECT_EQ(p.render.camera.distance, 4.5);
	EXPECT_EQ(p.render.camera.lookat[0], 2);
	EXPECT_EQ(p.view.viewer_input.camera_index, -2);
	EXPECT_EQ(p.view.viewer_input.mouse_focus, 1);
	EXPECT_EQ(p.view.viewer_input.keyboard_focus, 1);
	EXPECT_EQ(p.view.viewer_input.camera_generation, 7u);
}

// ---- Browser camera hand-off (stock ClientCameraSync rules) ----

std::vector<std::byte> CameraMessage(const mjvCamera &camera, std::uint32_t generation)
{
	const mujoco::studio::ClientCameraMessage message = mujoco::studio::MakeClientCameraMessage(camera, generation);
	std::vector<std::byte> bytes(sizeof(message));
	std::memcpy(bytes.data(), &message, sizeof(message));
	return bytes;
}

mjvCamera Orbited(mjvCamera camera)
{
	camera.azimuth += 30;
	camera.elevation -= 5;
	camera.distance *= 2;
	camera.lookat[0] += 1;
	return camera;
}

mjvCamera FreeCamera()
{
	mjvCamera camera;
	mjv_defaultFreeCamera(Sim(kOneBody).model.get(), &camera);
	return camera;
}

TEST(ClientCamera, AdoptsTheBrowsersOrbitWithoutStartingAGeneration)
{
	ClientCameraSync sync;
	mjvCamera camera = FreeCamera();
	ASSERT_EQ(sync.UpdateGeneration(camera), 0u);

	const mjvCamera orbit = Orbited(camera);
	ASSERT_TRUE(sync.Apply(camera, CameraMessage(orbit, 0)));
	EXPECT_EQ(camera.azimuth, orbit.azimuth);
	EXPECT_EQ(camera.elevation, orbit.elevation);
	EXPECT_EQ(camera.distance, orbit.distance);
	EXPECT_EQ(camera.lookat[0], orbit.lookat[0]);
	EXPECT_EQ(sync.UpdateGeneration(camera), 0u) << "an adopted browser camera is not a host change";
}

TEST(ClientCamera, DropsWhatTheBrowserMayNotSet)
{
	ClientCameraSync sync;
	const mjvCamera start = FreeCamera();
	mjvCamera camera      = start;
	sync.UpdateGeneration(camera);
	auto unchanged = [&](const std::vector<std::byte> &message) {
		return !sync.Apply(camera, message) && camera.azimuth == start.azimuth && camera.distance == start.distance;
	};

	EXPECT_TRUE(unchanged(CameraMessage(Orbited(start), 1))) << "another generation";

	mjvCamera tracking   = Orbited(start);
	tracking.type        = mjCAMERA_TRACKING;
	tracking.trackbodyid = 1;
	EXPECT_TRUE(unchanged(CameraMessage(tracking, 0))) << "the browser never switches the camera mode";
	mjvCamera fixed  = Orbited(start);
	fixed.fixedcamid = 3;
	EXPECT_TRUE(unchanged(CameraMessage(fixed, 0))) << "the browser never sets a camera index";
	mjvCamera ortho    = Orbited(start);
	ortho.orthographic = 1;
	EXPECT_TRUE(unchanged(CameraMessage(ortho, 0)));

	mjvCamera nan_camera = Orbited(start);
	nan_camera.azimuth   = std::nan("");
	EXPECT_TRUE(unchanged(CameraMessage(nan_camera, 0)));
	mjvCamera inf_camera = Orbited(start);
	inf_camera.distance  = INFINITY;
	EXPECT_TRUE(unchanged(CameraMessage(inf_camera, 0)));

	std::vector<std::byte> truncated = CameraMessage(Orbited(start), 0);
	truncated.pop_back();
	EXPECT_TRUE(unchanged(truncated));
	std::vector<std::byte> bad_magic = CameraMessage(Orbited(start), 0);
	bad_magic[0]                     = std::byte{ 0 };
	EXPECT_TRUE(unchanged(bad_magic));
	EXPECT_TRUE(unchanged({}));
}

TEST(ClientCamera, HostChangeStartsAGenerationAndStaleOrbitIsDropped)
{
	ClientCameraSync sync;
	mjvCamera camera = FreeCamera();
	sync.UpdateGeneration(camera);

	// The host moved the camera (a view gizmo, a pick): a browser camera built on the old view must not undo it.
	camera.azimuth += 90;
	const double host_azimuth = camera.azimuth;
	EXPECT_FALSE(sync.Apply(camera, CameraMessage(Orbited(camera), 0))) << "the change is not streamed yet";
	EXPECT_EQ(sync.UpdateGeneration(camera), 1u);
	EXPECT_FALSE(sync.Apply(camera, CameraMessage(Orbited(camera), 0))) << "built on the generation before";
	EXPECT_EQ(camera.azimuth, host_azimuth);
	EXPECT_TRUE(sync.Apply(camera, CameraMessage(Orbited(camera), 1)));
	EXPECT_EQ(sync.UpdateGeneration(camera), 1u);
}

TEST(WebFrame, PayloadRejectsStateOfAnotherModel)
{
	Sim one(kOneBody);
	Sim two(kTwoBodies);
	WebStateSlot slot;
	CaptureState(*one.model, *one.data, slot);
	EXPECT_THROW(BuildStatePayload(*two.model, slot, 1), std::invalid_argument);
}

TEST(WebFrame, CaptureDoesNotAllocateAfterFirstCall)
{
	Sim sim(kOneBody);
	WebStateSlot slot;
	CaptureState(*sim.model, *sim.data, slot);

	mj_step(sim.model.get(), sim.data.get());
	allocations       = 0;
	count_allocations = true;
	CaptureState(*sim.model, *sim.data, slot);
	count_allocations = false;
	EXPECT_EQ(allocations, 0);
	EXPECT_EQ(slot.state, IntegrationState(*sim.model, *sim.data)) << "the second capture holds the new state";
}

// ---- 60 Hz gate (clock as a parameter) ----

const Clock::time_point kT0{ 1000s };

TEST(WebFrame, PublishGateCapsAt60Hz)
{
	EXPECT_THROW(PublishGate(0us), std::invalid_argument);

	PublishGate gate;
	EXPECT_TRUE(gate.ShouldPublish(kT0)) << "the first state always goes out";
	EXPECT_FALSE(gate.ShouldPublish(kT0 + 1ms));
	EXPECT_FALSE(gate.ShouldPublish(kT0 + 16ms));
	EXPECT_TRUE(gate.ShouldPublish(kT0 + 16666us));
	EXPECT_FALSE(gate.ShouldPublish(kT0 + 16666us + 16665us));

	// A 1 kHz physics loop for one second.
	PublishGate fresh;
	int passed = 0;
	for (int i = 0; i < 1000; ++i) {
		passed += fresh.ShouldPublish(kT0 + i * 1ms) ? 1 : 0;
	}
	EXPECT_LE(passed, 60);
	EXPECT_GE(passed, 55);
}

// ---- Publisher: model bundles and state on the worker ----

struct Recorder
{
	ModelStore store;
	std::atomic<int> clients{ 1 };
	std::mutex mutex;
	std::vector<std::uint32_t> crcs;
	std::vector<std::vector<std::byte>> payloads;

	WebStatePublisher::Sink Sink()
	{
		return { .set_model =
			          [this](std::vector<std::byte> bundle) {
			             const std::uint32_t crc = store.SetCurrent(std::move(bundle));
			             const std::lock_guard<std::mutex> lock(mutex);
			             crcs.push_back(crc);
			             return crc;
			          },
			      .publish_state =
			          [this](std::vector<std::byte> payload) {
			             const std::lock_guard<std::mutex> lock(mutex);
			             payloads.push_back(std::move(payload));
			          },
			      .client_count = [this] { return clients.load(); } };
	}

	std::size_t PayloadCount()
	{
		const std::lock_guard<std::mutex> lock(mutex);
		return payloads.size();
	}
};

TEST(WebFrame, CaptureIsGatedAt60Hz)
{
	Sim sim(kOneBody);
	Recorder recorder;
	WebStatePublisher publisher(recorder.Sink());
	publisher.OnModelLoaded(sim.model.get());

	// The worker learns of the browser asynchronously; the first capture also opens the gate's window.
	Clock::time_point now = kT0;
	ASSERT_TRUE(WaitFor([&] { return publisher.Capture(*sim.model, *sim.data, now += 1ms); }));
	int captured                  = 1;
	const Clock::time_point start = now;
	while (now - start < 999ms) {
		captured += publisher.Capture(*sim.model, *sim.data, now += 1ms) ? 1 : 0;
	}
	EXPECT_LE(captured, 60) << "a 1 kHz physics loop captured more than 60 states in one second";
	EXPECT_GE(captured, 55);
	publisher.Stop();
	EXPECT_NO_THROW(publisher.ThrowIfFailed());
}

TEST(WebFrame, PublisherCaptureDoesNotAllocateOnceSlotsAreFilled)
{
	Sim sim(kOneBody);
	Recorder recorder;
	WebStatePublisher publisher(recorder.Sink());
	publisher.OnModelLoaded(sim.model.get());

	// Waiting for each payload makes the worker hand back a different slot, so three captures fill all three.
	Clock::time_point now = kT0;
	for (int i = 1; i <= 3; ++i) {
		ASSERT_TRUE(WaitFor([&] { return publisher.Capture(*sim.model, *sim.data, now += 20ms); }));
		ASSERT_TRUE(WaitFor([&] { return recorder.PayloadCount() >= static_cast<std::size_t>(i); }));
	}

	int captured = 0;
	for (int i = 0; i < 20; ++i) {
		mj_step(sim.model.get(), sim.data.get());
		allocations       = 0;
		count_allocations = true;
		captured += publisher.Capture(*sim.model, *sim.data, now += 20ms) ? 1 : 0;
		count_allocations = false;
		EXPECT_EQ(allocations, 0) << "capture " << i;
		ASSERT_TRUE(WaitFor([&] { return recorder.PayloadCount() >= static_cast<std::size_t>(3 + captured); }));
	}
	EXPECT_EQ(captured, 20);
	publisher.Stop();
	EXPECT_NO_THROW(publisher.ThrowIfFailed());
}

TEST(WebFrame, ZeroClientsSkipsCapture)
{
	Sim sim(kOneBody);
	Recorder recorder;
	recorder.clients = 0;
	WebStatePublisher publisher(recorder.Sink());
	publisher.OnModelLoaded(sim.model.get());

	Clock::time_point now = kT0;
	auto capture          = [&] {
      now += 20ms;
      return publisher.Capture(*sim.model, *sim.data, now);
	};
	EXPECT_FALSE(WaitFor(capture, 300ms)) << "captured with no browser connected";

	recorder.clients = 1;
	ASSERT_TRUE(WaitFor(capture)) << "a connected browser never got a capture";
	EXPECT_TRUE(WaitFor([&] { return recorder.PayloadCount() > 0; }));

	recorder.clients = 0;
	ASSERT_TRUE(WaitFor([&] { return !capture(); }));
	EXPECT_FALSE(WaitFor(capture, 300ms)) << "kept capturing after the last browser left";
	publisher.Stop();
	EXPECT_NO_THROW(publisher.ThrowIfFailed());
}

TEST(WebFrame, PublisherStreamsTheControllersViewUntilItLeaves)
{
	Sim sim(kOneBody);
	Recorder recorder;
	WebStatePublisher publisher(recorder.Sink());
	publisher.OnModelLoaded(sim.model.get());
	Clock::time_point now = kT0;
	auto latest_after     = [&](const std::function<void()> &act) {
      const std::size_t before = recorder.PayloadCount();
      act();
      EXPECT_TRUE(WaitFor([&] {
         now += 20ms;
         publisher.Capture(*sim.model, *sim.data, now);
         return recorder.PayloadCount() > before + 1;
      }));
      const std::lock_guard<std::mutex> lock(recorder.mutex);
      return Parse(recorder.payloads.back());
	};

	const Parsed spectator = latest_after([] {});
	EXPECT_EQ(spectator.view.viewer_input.mouse_focus, 0);
	EXPECT_EQ(spectator.view.viewer_input.camera_generation, 0u);

	mjvCamera camera    = FreeCamera();
	camera.azimuth      = 77;
	const Parsed holder = latest_after([&] { publisher.SetControllerView(camera, -2, true, true); });
	EXPECT_EQ(holder.render.camera.azimuth, 77);
	EXPECT_EQ(holder.view.viewer_input.camera_index, -2);
	EXPECT_EQ(holder.view.viewer_input.mouse_focus, 1);
	EXPECT_EQ(holder.view.viewer_input.keyboard_focus, 1);

	// A host-side change reaches the next state with a new generation.
	camera.azimuth += 20;
	const Parsed moved = latest_after([&] { publisher.SetControllerView(camera, -2, true, true); });
	EXPECT_EQ(moved.render.camera.azimuth, 97);
	EXPECT_EQ(moved.view.viewer_input.camera_generation, holder.view.viewer_input.camera_generation + 1);

	// No holder frame: the last camera stays (no jump for other browsers) but nobody has the focus to move it.
	const Parsed left = latest_after([&] { publisher.ClearControllerView(); });
	EXPECT_EQ(left.render.camera.azimuth, 97);
	EXPECT_EQ(left.view.viewer_input.camera_generation, moved.view.viewer_input.camera_generation);
	EXPECT_EQ(left.view.viewer_input.mouse_focus, 0);
	EXPECT_EQ(left.view.viewer_input.keyboard_focus, 0);
	publisher.Stop();
	EXPECT_NO_THROW(publisher.ThrowIfFailed());
}

using mujoco::studio::ViewerUiContext;
using mujoco_nexus::studio::web::SnapshotActiveView;

ViewerUiContext MakeContext(ViewerUiContext::Host host)
{
	return ViewerUiContext(host, [] { return true; }, nullptr, {});
}

// Drives captures until a payload newer than the call to `act` is on record, then parses it.
struct ActiveFeed
{
	Sim sim{ kOneBody };
	Recorder recorder;
	WebStatePublisher publisher{ recorder.Sink() };
	Clock::time_point now = kT0;

	ActiveFeed() { publisher.OnModelLoaded(sim.model.get()); }
	~ActiveFeed() { publisher.Stop(); }

	Parsed LatestAfter(const std::function<void()> &act)
	{
		const std::size_t before = recorder.PayloadCount();
		act();
		EXPECT_TRUE(WaitFor([&] {
			now += 20ms;
			publisher.Capture(*sim.model, *sim.data, now);
			return recorder.PayloadCount() > before + 1;
		}));
		const std::lock_guard<std::mutex> lock(recorder.mutex);
		return Parse(recorder.payloads.back());
	}
};

TEST(WebFrame, NativeActiveWebPayloadFollowsNativeFlags)
{
	ActiveFeed feed;
	ViewerUiContext native = MakeContext(ViewerUiContext::Host::kNative);

	const Parsed before = feed.LatestAfter([&] { feed.publisher.SetActiveViewState(SnapshotActiveView(native)); });
	EXPECT_EQ(before.render.vis_options.flags[mjVIS_CONVEXHULL], native.vis_options->flags[mjVIS_CONVEXHULL]);

	native.vis_options->flags[mjVIS_CONVEXHULL] = !native.vis_options->flags[mjVIS_CONVEXHULL];
	native.render_flags[mjRND_WIREFRAME]        = !native.render_flags[mjRND_WIREFRAME];
	const Parsed after = feed.LatestAfter([&] { feed.publisher.SetActiveViewState(SnapshotActiveView(native)); });
	EXPECT_EQ(after.render.vis_options.flags[mjVIS_CONVEXHULL], native.vis_options->flags[mjVIS_CONVEXHULL]);
	EXPECT_NE(after.render.vis_options.flags[mjVIS_CONVEXHULL], before.render.vis_options.flags[mjVIS_CONVEXHULL])
	    << "the Web payload did not follow the native flag";
	EXPECT_EQ(after.render.render_flags[mjRND_WIREFRAME], native.render_flags[mjRND_WIREFRAME]);
}

TEST(WebFrame, WebActivePayloadUsesWebContextOptions)
{
	ActiveFeed feed;
	ViewerUiContext native                   = MakeContext(ViewerUiContext::Host::kNative);
	ViewerUiContext web                      = MakeContext(ViewerUiContext::Host::kWeb);
	web.vis_options->flags[mjVIS_CONVEXHULL] = !native.vis_options->flags[mjVIS_CONVEXHULL];
	web.vis_options->geomgroup[3]            = !native.vis_options->geomgroup[3];

	const Parsed p = feed.LatestAfter([&] { feed.publisher.SetActiveViewState(SnapshotActiveView(web)); });
	EXPECT_EQ(p.render.vis_options.flags[mjVIS_CONVEXHULL], web.vis_options->flags[mjVIS_CONVEXHULL]);
	EXPECT_EQ(p.render.vis_options.geomgroup[3], web.vis_options->geomgroup[3]);
	EXPECT_NE(p.render.vis_options.flags[mjVIS_CONVEXHULL], native.vis_options->flags[mjVIS_CONVEXHULL]);
}

TEST(WebFrame, GeomGroup2OffInWebPayloadWhenActiveUsesDefaults)
{
	ActiveFeed feed;
	ViewerUiContext web = MakeContext(ViewerUiContext::Host::kWeb);
	// An Active viewer that never touched its options still hides the collision group.
	const Parsed active = feed.LatestAfter([&] { feed.publisher.SetActiveViewState(SnapshotActiveView(web)); });
	EXPECT_EQ(active.render.vis_options.geomgroup[2], 0);

	// Flipping group 2 on in Active shows up, and vacating returns to hidden.
	web.vis_options->geomgroup[2] = 1;
	const Parsed shown = feed.LatestAfter([&] { feed.publisher.SetActiveViewState(SnapshotActiveView(web)); });
	EXPECT_EQ(shown.render.vis_options.geomgroup[2], 1);
	const Parsed vacant = feed.LatestAfter([&] { feed.publisher.ClearActiveViewState(); });
	EXPECT_EQ(vacant.render.vis_options.geomgroup[2], 0);
}

TEST(WebFrame, ReloadPublishesNewBundleAndCrc)
{
	Sim one(kOneBody);
	Sim two(kTwoBodies);
	Recorder recorder;
	WebStatePublisher publisher(recorder.Sink());
	Clock::time_point now = kT0;

	publisher.OnModelLoaded(one.model.get());
	ASSERT_TRUE(WaitFor([&] {
		now += 20ms;
		publisher.Capture(*one.model, *one.data, now);
		return recorder.PayloadCount() > 0;
	}));
	std::uint32_t crc_one = 0;
	{
		const std::lock_guard<std::mutex> lock(recorder.mutex);
		ASSERT_EQ(recorder.crcs.size(), 1u);
		crc_one        = recorder.crcs[0];
		const Parsed p = Parse(recorder.payloads.back());
		EXPECT_EQ(p.view.model_crc32, crc_one) << "state not stamped with its model's bundle crc32";
		EXPECT_EQ(p.state, IntegrationState(*one.model, *one.data));
		const auto bundle = mujoco::studio::SerializeModelBundle(one.model.get());
		EXPECT_EQ(recorder.store.CurrentCrc32(), crc_one);
		EXPECT_EQ(recorder.crcs[0], ModelStore().SetCurrent(bundle)) << "the served bundle is not the model's";
	}

	publisher.OnModelLoaded(two.model.get());
	const std::size_t before = recorder.PayloadCount();
	ASSERT_TRUE(WaitFor([&] {
		now += 20ms;
		publisher.Capture(*two.model, *two.data, now);
		const std::lock_guard<std::mutex> lock(recorder.mutex);
		return recorder.payloads.size() > before && Parse(recorder.payloads.back()).view.model_crc32 != crc_one;
	})) << "no state stamped with the reloaded model";
	publisher.Stop();
	publisher.ThrowIfFailed();

	const std::lock_guard<std::mutex> lock(recorder.mutex);
	ASSERT_EQ(recorder.crcs.size(), 2u);
	EXPECT_NE(recorder.crcs[1], crc_one);
	EXPECT_EQ(recorder.store.CurrentCrc32(), recorder.crcs[1]);
	for (std::size_t i = before; i < recorder.payloads.size(); ++i) {
		const Parsed p = Parse(recorder.payloads[i]);
		if (p.view.model_crc32 == recorder.crcs[1]) {
			EXPECT_EQ(p.state.size(), IntegrationState(*two.model, *two.data).size()) << "payload " << i;
		} else {
			EXPECT_EQ(p.view.model_crc32, crc_one) << "payload " << i;
			EXPECT_EQ(p.state.size(), IntegrationState(*one.model, *one.data).size()) << "payload " << i;
		}
	}
}

// ObjectLauncher's RecompileModel path used to grow the live model without OnModelLoaded. The worker still held the
// old bundle while Capture stamped a larger state under the same serial → BuildStatePayload threw and stopped the
// publisher. Fail loud until the host reloads the web model.
TEST(WebFrame, CaptureLargerModelWithoutOnModelLoadedFailsLoud)
{
	Sim one(kOneBody);
	Sim two(kTwoBodies);
	ASSERT_NE(mj_stateSize(one.model.get(), mjSTATE_INTEGRATION), mj_stateSize(two.model.get(), mjSTATE_INTEGRATION));
	Recorder recorder;
	WebStatePublisher publisher(recorder.Sink());
	Clock::time_point now = kT0;

	publisher.OnModelLoaded(one.model.get());
	ASSERT_TRUE(WaitFor([&] {
		now += 20ms;
		publisher.Capture(*one.model, *one.data, now);
		return recorder.PayloadCount() > 0;
	}));

	ASSERT_TRUE(WaitFor([&] {
		now += 20ms;
		publisher.Capture(*two.model, *two.data, now);
		try {
			publisher.ThrowIfFailed();
			return false;
		} catch (const std::invalid_argument &e) {
			EXPECT_NE(std::string(e.what()).find("BuildStatePayload: the state does not fit the model"),
			          std::string::npos);
			return true;
		}
	})) << "publisher kept running after a size-changing capture without OnModelLoaded";
}

// ---- The Web viewer's UI frame in the LaunchStudio loop ----

// Input: header, u64 keys_down[4], ..., f32 framebuffer_scale @296, f32 mouse_pos[2] @300, u16 screen_size[2] @324.
// A key's bit is its offset from ImGuiKey_NamedKey_BEGIN (mujoco-studio 4.0.1 ui_codec.h).
Bytes Input(std::optional<ImGuiKey> key = std::nullopt)
{
	Bytes bytes(328);
	const std::uint32_t size  = 328;
	const std::uint16_t flags = 1;
	const float scale = 1.0f, mouse = -FLT_MAX;
	const std::uint16_t screen[] = { 1280, 720 };
	std::memcpy(bytes.data(), &size, 4);
	std::memcpy(bytes.data() + 4, &flags, 2);
	bytes[6] = std::byte{ 2 };
	bytes[7] = std::byte{ 1 };
	if (key) {
		const int bit      = static_cast<int>(*key) - ImGuiKey_NamedKey_BEGIN;
		std::uint64_t word = std::uint64_t{ 1 } << (bit % 64);
		std::memcpy(bytes.data() + 8 + 8 * (bit / 64), &word, 8);
	}
	std::memcpy(bytes.data() + 296, &scale, 4);
	std::memcpy(bytes.data() + 300, &mouse, 4);
	std::memcpy(bytes.data() + 304, &mouse, 4);
	std::memcpy(bytes.data() + 324, screen, 4);
	return bytes;
}

void StartSession(WebUiPort &port)
{
	const Bytes hello = { std::byte{ 8 }, std::byte{ 0 }, std::byte{ 0 }, std::byte{ 0 },
		                   std::byte{ 0 }, std::byte{ 0 }, std::byte{ 1 }, std::byte{ 1 } };
	Bytes reply;
	std::uint64_t generation = 0;
	std::string error;
	if (!port.StartSession(hello, &reply, &generation, &error)) {
		throw std::runtime_error("StartSession: " + error);
	}
}

// LaunchStudio on its own thread with the web_ui callbacks recording what reaches them and from which thread.
class WebUiLoop : public ::testing::Test
{
protected:
	void SetUp() override { ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0); }

	void TearDown() override
	{
		if (thread_.joinable()) {
			quit_ = true;
			thread_.join();
		}
	}

	void Launch()
	{
		std::packaged_task<int()> task([this] {
			launch_thread_ = std::this_thread::get_id();
			mujoco::studio::LauncherConfig config;
			config.window_width   = 320;
			config.window_height  = 240;
			config.model_file     = TEST_MODEL_FILE;
			config.gfx_mode       = "opengl_headless";
			config.handle_signals = false;
			config.may_mutate     = [] { return true; };
			config.quit_requested = [this] {
				++iterations_;
				return quit_.load();
			};
			config.web_ui.enable      = true;
			config.web_ui.may_mutate  = [] { return false; };
			config.web_ui.viewer_role = [this] {
				++role_calls_;
				foreign_thread_calls_ += std::this_thread::get_id() != launch_thread_ ? 1 : 0;
				return mujoco::studio::ViewerRoleStatus{ .active = false, .slot_vacant = false };
			};
			config.web_ui.on_port_ready   = [this](WebUiPort *port) { port_ = port; };
			config.web_ui.on_port_closing = [this] {
				port_ = nullptr;
				++closings_;
			};
			config.web_ui.adopt_client_camera = [this](mjvCamera &camera) {
				foreign_thread_calls_ += std::this_thread::get_id() != launch_thread_ ? 1 : 0;
				camera.lookat[0] = kAdoptedLookatX;
				return client_moves_camera_.load();
			};
			config.web_ui.publish_camera = [this](const mujoco::studio::WebCameraView *view) {
				foreign_thread_calls_ += std::this_thread::get_id() != launch_thread_ ? 1 : 0;
				const std::lock_guard<std::mutex> lock(view_mutex_);
				if (view == nullptr) {
					++null_views_;
					return;
				}
				++views_;
				last_view_ = { view->camera->lookat[0], view->camera_index, view->mouse_focus, view->keyboard_focus };
			};
			config.web_ui.active_host = [this]() -> std::optional<ViewerUiContext::Host> {
				const int host = active_host_.load();
				if (host < 0) {
					return std::nullopt;
				}
				return host == 0 ? ViewerUiContext::Host::kNative : ViewerUiContext::Host::kWeb;
			};
			config.web_ui.publish_active_view = [this](const ViewerUiContext *active) {
				foreign_thread_calls_ += std::this_thread::get_id() != launch_thread_ ? 1 : 0;
				const std::lock_guard<std::mutex> lock(view_mutex_);
				++active_publishes_;
				last_active_        = active == nullptr                              ? ActiveSeen::kVacant :
				                      active->host == ViewerUiContext::Host::kNative ? ActiveSeen::kNative :
				                                                                       ActiveSeen::kWeb;
				last_active_group2_ = active != nullptr ? active->vis_options->geomgroup[2] : -1;
			};
			config.web_ui.window_open   = [] { return true; };
			config.web_ui.publish_frame = [this](std::vector<Bytes> messages, std::uint64_t, std::uint64_t) {
				foreign_thread_calls_ += std::this_thread::get_id() != launch_thread_ ? 1 : 0;
				empty_publishes_ += messages.empty() ? 1 : 0;
				++publishes_;
			};
			char arg0[]  = "web_frame_test";
			char *argv[] = { arg0, nullptr };
			return mujoco::studio::LaunchStudio(1, argv, config);
		});
		exited_ = task.get_future();
		thread_ = std::thread(std::move(task));
		ASSERT_TRUE(WaitFor([&] { return port_.load() != nullptr; }, 20s)) << "no WebUiPort";
	}

	WebUiPort &Port() { return *port_.load(); }

	void WaitIterations(int n)
	{
		const int start = iterations_.load();
		ASSERT_TRUE(WaitFor([&] { return iterations_.load() >= start + n; }, 20s));
	}

	int Quit()
	{
		quit_ = true;
		thread_.join();
		return exited_.get();
	}

	static constexpr double kAdoptedLookatX = 12.5;
	struct SeenView
	{
		double lookat_x     = 0;
		int camera_index    = 0;
		bool mouse_focus    = false;
		bool keyboard_focus = false;
	};
	int Views()
	{
		const std::lock_guard<std::mutex> lock(view_mutex_);
		return views_;
	}
	int NullViews()
	{
		const std::lock_guard<std::mutex> lock(view_mutex_);
		return null_views_;
	}
	SeenView LastView()
	{
		const std::lock_guard<std::mutex> lock(view_mutex_);
		return last_view_;
	}

	enum class ActiveSeen
	{
		kNone,
		kVacant,
		kNative,
		kWeb,
	};
	ActiveSeen LastActive()
	{
		const std::lock_guard<std::mutex> lock(view_mutex_);
		return last_active_;
	}

	// -1: no Active viewer, 0: native, 1: Web.
	std::atomic<int> active_host_{ -1 };
	ActiveSeen last_active_ = ActiveSeen::kNone;
	int last_active_group2_ = -2;
	int active_publishes_   = 0;
	std::atomic<bool> client_moves_camera_{ false };
	std::mutex view_mutex_;
	int views_      = 0;
	int null_views_ = 0;
	SeenView last_view_;

	std::thread thread_;
	std::future<int> exited_;
	std::thread::id launch_thread_;
	std::atomic<bool> quit_{ false };
	std::atomic<WebUiPort *> port_{ nullptr };
	std::atomic<int> iterations_{ 0 };
	std::atomic<int> role_calls_{ 0 };
	std::atomic<int> foreign_thread_calls_{ 0 };
	std::atomic<int> publishes_{ 0 };
	std::atomic<int> empty_publishes_{ 0 };
	std::atomic<int> closings_{ 0 };
};

TEST_F(WebUiLoop, HeadlessFrameRunsOnLaunchStudioThread)
{
	ASSERT_NO_FATAL_FAILURE(Launch());
	StartSession(Port());
	ASSERT_TRUE(Port().PushInput(Input()));
	ASSERT_TRUE(WaitFor([&] { return publishes_.load() > 0; })) << "no Web UI frame was published";
	EXPECT_GT(role_calls_.load(), 0) << "the Web frame did not build the UI with the Web viewer's role";
	EXPECT_EQ(foreign_thread_calls_.load(), 0) << "the Web frame ran off the LaunchStudio thread";
	EXPECT_EQ(empty_publishes_.load(), 0);
	EXPECT_EQ(Quit(), 0);
	EXPECT_EQ(closings_.load(), 1);
	EXPECT_EQ(port_.load(), nullptr);
}

TEST_F(WebUiLoop, NoHeadlessFrameWithoutHolder)
{
	ASSERT_NO_FATAL_FAILURE(Launch());
	WaitIterations(30);
	EXPECT_EQ(role_calls_.load(), 0) << "a Web frame was built with no holder";
	EXPECT_EQ(publishes_.load(), 0);

	// A holder that left is no holder either.
	StartSession(Port());
	ASSERT_TRUE(Port().PushInput(Input()));
	ASSERT_TRUE(WaitFor([&] { return publishes_.load() > 0; }));
	Port().EndSession();
	WaitIterations(3);
	const int roles = role_calls_.load(), publishes = publishes_.load();
	WaitIterations(30);
	EXPECT_EQ(role_calls_.load(), roles) << "a Web frame was built after the holder left";
	EXPECT_EQ(publishes_.load(), publishes);
	EXPECT_EQ(empty_publishes_.load(), 0);
	EXPECT_EQ(Quit(), 0);
}

// The camera hand-off hooks run around the holder's frame on the LaunchStudio thread: the host adopts the browser's
// camera into the holder's own camera before the frame, and the frame's result is what the browser is shown.
TEST_F(WebUiLoop, CameraHooksSeeTheHoldersCameraAroundTheFrame)
{
	ASSERT_NO_FATAL_FAILURE(Launch());
	StartSession(Port());
	client_moves_camera_ = true;
	ASSERT_TRUE(Port().PushInput(Input()));
	// The first frame resets the new holder's camera to the model's default after the hook ran; later ones keep it.
	ASSERT_TRUE(WaitFor([&] { return Views() > 0 && LastView().lookat_x == kAdoptedLookatX; }))
	    << "the view is not the camera the adopt hook edited";
	SeenView view = LastView();
	EXPECT_EQ(view.camera_index, -3) << "a fresh holder starts in the tumble camera";
	EXPECT_TRUE(view.mouse_focus) << "the browser that moves the camera gets the mouse focus";
	EXPECT_TRUE(view.keyboard_focus);

	// The host moves the camera: nobody else may move it, whatever the UI focus is.
	client_moves_camera_ = false;
	ASSERT_TRUE(WaitFor([&] {
		view = LastView();
		return !view.mouse_focus;
	}));
	EXPECT_FALSE(view.keyboard_focus);
	EXPECT_EQ(foreign_thread_calls_.load(), 0) << "a camera hook ran off the LaunchStudio thread";
	EXPECT_EQ(Quit(), 0);
}

TEST_F(WebUiLoop, CameraViewIsWithdrawnWithoutAHolderFrame)
{
	ASSERT_NO_FATAL_FAILURE(Launch());
	ASSERT_TRUE(WaitFor([&] { return NullViews() > 0; })) << "no holder, yet no empty view was published";
	EXPECT_EQ(Views(), 0);

	StartSession(Port());
	ASSERT_TRUE(Port().PushInput(Input()));
	ASSERT_TRUE(WaitFor([&] { return Views() > 0; }));
	Port().EndSession();
	WaitIterations(3);
	const int nulls = NullViews();
	EXPECT_TRUE(WaitFor([&] { return NullViews() > nulls; })) << "the holder left but its view stayed published";
	EXPECT_EQ(Quit(), 0);
}

// The Active viewer is resolved on the LaunchStudio thread each iteration: native or Web context, else vacant.
TEST_F(WebUiLoop, ActiveViewIsResolvedEachFrameFromTheActiveKind)
{
	ASSERT_NO_FATAL_FAILURE(Launch());
	ASSERT_TRUE(WaitFor([&] { return LastActive() == ActiveSeen::kVacant; })) << "vacant Active was not published";

	active_host_ = 0;
	ASSERT_TRUE(WaitFor([&] { return LastActive() == ActiveSeen::kNative; }));
	{
		const std::lock_guard<std::mutex> lock(view_mutex_);
		EXPECT_EQ(last_active_group2_, 0) << "the native Active context hides geom group 2 by default";
	}

	// Web Active before the holder drew a frame has no context to read: vacant, never the native one.
	active_host_ = 1;
	ASSERT_TRUE(WaitFor([&] { return LastActive() == ActiveSeen::kVacant; }));
	StartSession(Port());
	ASSERT_TRUE(Port().PushInput(Input()));
	ASSERT_TRUE(WaitFor([&] { return LastActive() == ActiveSeen::kWeb; }))
	    << "the Web holder's context was not resolved";

	// Physical consequence: a Web-to-Web holder change while Web stays the Active kind. The previous holder's context
	// (and any perturb armed in it) must not stand in for the new holder before its first frame.
	Port().EndSession();
	StartSession(Port());
	ASSERT_TRUE(WaitFor([&] { return LastActive() == ActiveSeen::kVacant; }))
	    << "the previous holder's context stayed the Active source for the new session";
	WaitIterations(5);
	EXPECT_EQ(LastActive(), ActiveSeen::kVacant) << "still the old context before the new holder drew a frame";
	ASSERT_TRUE(Port().PushInput(Input()));
	ASSERT_TRUE(WaitFor([&] { return LastActive() == ActiveSeen::kWeb; }))
	    << "the new holder's own context was not resolved after its first frame";

	active_host_ = -1;
	ASSERT_TRUE(WaitFor([&] { return LastActive() == ActiveSeen::kVacant; }));
	EXPECT_EQ(foreign_thread_calls_.load(), 0);
	EXPECT_EQ(Quit(), 0);
}

TEST_F(WebUiLoop, HolderChangeResetsWebUiState)
{
	ASSERT_NO_FATAL_FAILURE(Launch());
	StartSession(Port());
	ASSERT_TRUE(Port().PushInput(Input()));
	ASSERT_TRUE(WaitFor([&] { return role_calls_.load() > 0; }));

	// F11 turns the holder's view full screen: no UI, so its role is no longer read.
	ASSERT_TRUE(Port().PushInput(Input(ImGuiKey_F11)));
	WaitIterations(3);
	ASSERT_TRUE(Port().PushInput(Input()));
	ASSERT_TRUE(WaitFor([&] {
		const int before = role_calls_.load();
		WaitIterations(10);
		return role_calls_.load() == before;
	})) << "F11 did not hide the Web UI";

	const int hidden = role_calls_.load();
	Port().EndSession();
	StartSession(Port());
	ASSERT_TRUE(Port().PushInput(Input()));
	EXPECT_TRUE(WaitFor([&] { return role_calls_.load() > hidden; }))
	    << "the next holder inherited the previous holder's full-screen UI state";
	EXPECT_EQ(Quit(), 0);
}

} // namespace
