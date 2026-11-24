#include <gtest/gtest.h>

#include <mujoco/mujoco.h>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <thread>
#include <vector>

#include <mujoco_ros/rendering/offscreen_host.hpp>
#include <mujoco_ros/rendering/render_backend_interface.hpp>

namespace mujoco_ros::rendering {
namespace {

using namespace std::chrono_literals;

constexpr auto kEveryStep = std::chrono::nanoseconds(1);
// Long enough that a submit which does not wait would have returned; short enough to keep the suite fast.
constexpr auto kBlockedWindow = 200ms;
constexpr auto kWakeBound     = 2s;

// Shared with the host, which owns the backend: tests keep the handle to observe and release renders.
struct BackendProbe
{
	std::mutex mutex;
	std::condition_variable changed;
	bool block = false;
	bool stop  = false;
	std::optional<RenderStatus> fail_with;
	bool throw_context_integrity = false;
	int entered                  = 0;
	int renders                  = 0;
	int in_progress              = 0;
	int max_overlap              = 0;
	std::vector<double> rendered_times;
	std::vector<const mjData *> rendered_data;

	void SetBlock(bool value)
	{
		std::lock_guard<std::mutex> lock(mutex);
		block = value;
		changed.notify_all();
	}

	int Entered()
	{
		std::lock_guard<std::mutex> lock(mutex);
		return entered;
	}

	int Renders()
	{
		std::lock_guard<std::mutex> lock(mutex);
		return renders;
	}

	void Release()
	{
		std::lock_guard<std::mutex> lock(mutex);
		block = false;
		changed.notify_all();
	}

	bool WaitForEntered(int count)
	{
		std::unique_lock<std::mutex> lock(mutex);
		return changed.wait_for(lock, kWakeBound, [&] { return entered >= count; });
	}

	bool WaitForRenders(int count)
	{
		std::unique_lock<std::mutex> lock(mutex);
		return changed.wait_for(lock, kWakeBound, [&] { return renders >= count; });
	}
};

class ProbeBackend final : public IRenderBackend
{
public:
	explicit ProbeBackend(std::shared_ptr<BackendProbe> probe) : probe_(std::move(probe)) {}

	RenderStatus Initialize(const mjModel &, const RenderConfiguration &) override { return RenderStatus::Ok(); }
	RenderStatus Resize(const RenderConfiguration &) override { return RenderStatus::Ok(); }

	RenderStatus Render(const RenderSnapshot &snapshot, const CameraDescriptor &camera, PlaneMask planes,
	                    FrameBoundary &boundary) override
	{
		{
			std::unique_lock<std::mutex> lock(probe_->mutex);
			++probe_->entered;
			++probe_->in_progress;
			probe_->max_overlap = std::max(probe_->max_overlap, probe_->in_progress);
			probe_->changed.notify_all();
			probe_->changed.wait(lock, [&] { return !probe_->block || probe_->stop; });
			--probe_->in_progress;
			if (probe_->stop) {
				return RenderStatus::Failure(RenderStatusCode::kStopped, "stopped");
			}
			if (probe_->throw_context_integrity) {
				throw ContextIntegrityError("injected context loss");
			}
			if (probe_->fail_with) {
				return *probe_->fail_with;
			}
		}
		const auto stamp = boundary.BeginCapture(snapshot.model_generation, snapshot.simulation_time_ns, camera.id);
		for (const auto plane : { PlaneKind::kRgb, PlaneKind::kDepth, PlaneKind::kSegmentation }) {
			if (!HasPlane(planes, plane)) {
				continue;
			}
			auto writer = boundary.TryAcquireWriter(boundary.generation(), stamp, plane, camera.layout(plane));
			if (!writer.status().ok() || !writer.Commit().ok()) {
				return RenderStatus::Failure(RenderStatusCode::kFrameUnavailable, "frame commit failed");
			}
		}
		std::lock_guard<std::mutex> lock(probe_->mutex);
		// Read at render time: a live-data renderer would see the mutations the test makes after Submit.
		probe_->rendered_times.push_back(snapshot.data->time);
		probe_->rendered_data.push_back(snapshot.data.get());
		++probe_->renders;
		probe_->changed.notify_all();
		return RenderStatus::Ok();
	}

	void ShutdownOnRenderThread() override {}

	void RequestStop() override
	{
		std::lock_guard<std::mutex> lock(probe_->mutex);
		probe_->stop = true;
		probe_->changed.notify_all();
	}

private:
	std::shared_ptr<BackendProbe> probe_;
};

constexpr char kSmallCameraModel[] = R"(<mujoco>
  <visual><global offwidth="8" offheight="6"/></visual>
  <worldbody>
    <body name="arm"><joint type="hinge"/><geom size="0.1"/><camera name="cam"/></body>
  </worldbody>
</mujoco>)";

struct ModelAndData
{
	explicit ModelAndData(const char *xml = kSmallCameraModel)
	{
		mjVFS vfs;
		mj_defaultVFS(&vfs);
		mj_addBufferVFS(&vfs, "offscreen_host.xml", xml, std::strlen(xml));
		char error[1024] = {};
		model            = mj_loadXML("offscreen_host.xml", &vfs, error, sizeof(error));
		mj_deleteVFS(&vfs);
		if (model == nullptr) {
			throw std::runtime_error(error);
		}
		data = mj_makeData(model);
	}
	~ModelAndData()
	{
		mj_deleteData(data);
		mj_deleteModel(model);
	}
	mjModel *model = nullptr;
	mjData *data   = nullptr;
};

class OffscreenHostTest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		host = std::make_unique<OffscreenHost>(std::make_unique<ProbeBackend>(probe));
		ASSERT_TRUE(host->BindModel(*sim.model, ModelGeneration(1)).ok());
	}

	// Submit from a separate "physics" thread so a submit that blocks shows up as a pending future.
	std::future<FrameStatus> SubmitAsync(double time)
	{
		return std::async(std::launch::async, [this, time] {
			sim.data->time = time;
			return host->Submit(*sim.data);
		});
	}

	std::shared_ptr<BackendProbe> probe = std::make_shared<BackendProbe>();
	ModelAndData sim;
	std::unique_ptr<OffscreenHost> host;
};

TEST_F(OffscreenHostTest, NoConsumerMeansNoRenderTurn)
{
	for (int step = 1; step <= 5; ++step) {
		sim.data->time = step * 0.001;
		ASSERT_TRUE(host->Submit(*sim.data).ok());
	}
	std::this_thread::sleep_for(50ms);
	EXPECT_EQ(probe->Entered(), 0);

	const auto consumer = host->OpenCamera("cam", kEveryStep, PlaneMask::kRgb);
	sim.data->time      = 0.006;
	ASSERT_TRUE(host->Submit(*sim.data).ok());
	ASSERT_TRUE(probe->WaitForRenders(1)) << "a due consumer must start a render turn";
	host->Quiesce();
	EXPECT_EQ(probe->Renders(), 1);

	EXPECT_THROW(host->AcquireLatest(consumer, PlaneKind::kRgb), std::logic_error);
}

TEST_F(OffscreenHostTest, OpenedCameraDeliversFrameLeases)
{
	EXPECT_THROW(host->OpenCamera("missing", kEveryStep, PlaneMask::kRgb), std::invalid_argument);
	const auto consumer = host->OpenCamera("cam", kEveryStep, PlaneMask::kRgb);
	sim.data->time      = 0.001;
	ASSERT_TRUE(host->Submit(*sim.data).ok());
	ASSERT_TRUE(probe->WaitForRenders(1));
	// The turn ends after the backend returns; the next submit waits for it, so the frame is committed then.
	sim.data->time  = 0.002;
	const auto next = host->Submit(*sim.data);
	EXPECT_TRUE(next.ok()) << next.message;
	const auto lease = host->AcquireLatest(consumer, PlaneKind::kRgb);
	ASSERT_TRUE(lease.has_value());
}

TEST_F(OffscreenHostTest, SecondSubmitBlocksPhysicsUntilTheInFlightTurnCompletes)
{
	host->OpenCamera("cam", kEveryStep, PlaneMask::kRgb);
	probe->SetBlock(true);

	auto first = SubmitAsync(0.001);
	ASSERT_EQ(first.wait_for(kWakeBound), std::future_status::ready) << "the first submit must not wait for its render";
	ASSERT_TRUE(first.get().ok());
	ASSERT_TRUE(probe->WaitForEntered(1));

	auto second = SubmitAsync(0.002);
	EXPECT_EQ(second.wait_for(kBlockedWindow), std::future_status::timeout)
	    << "a submit while a turn is in flight must block physics";

	probe->Release();
	ASSERT_EQ(second.wait_for(kWakeBound), std::future_status::ready);
	EXPECT_TRUE(second.get().ok());
	ASSERT_TRUE(probe->WaitForRenders(2)) << "the waiting capture must be rendered, not dropped";
	EXPECT_EQ(probe->max_overlap, 1);
	EXPECT_EQ(probe->rendered_times, (std::vector<double>{ 0.001, 0.002 }));
}

TEST_F(OffscreenHostTest, RendersAStateCopyNotTheLiveData)
{
	host->OpenCamera("cam", kEveryStep, PlaneMask::kRgb);
	probe->SetBlock(true);
	sim.data->time = 0.001;
	ASSERT_TRUE(host->Submit(*sim.data).ok());
	ASSERT_TRUE(probe->WaitForEntered(1));
	// Physics keeps stepping while the turn renders.
	sim.data->time = 5.0;
	probe->Release();
	ASSERT_TRUE(probe->WaitForRenders(1));
	EXPECT_EQ(probe->rendered_times.front(), 0.001);
	EXPECT_NE(probe->rendered_data.front(), sim.data);
}

TEST_F(OffscreenHostTest, ShutdownWakesABlockedSubmit)
{
	host->OpenCamera("cam", kEveryStep, PlaneMask::kRgb);
	probe->SetBlock(true);
	ASSERT_TRUE(SubmitAsync(0.001).get().ok());
	ASSERT_TRUE(probe->WaitForEntered(1));
	auto blocked = SubmitAsync(0.002);
	ASSERT_EQ(blocked.wait_for(kBlockedWindow), std::future_status::timeout);

	auto shutdown = std::async(std::launch::async, [this] { host->Shutdown(); });
	ASSERT_EQ(blocked.wait_for(kWakeBound), std::future_status::ready) << "shutdown must interrupt the physics wait";
	EXPECT_EQ(blocked.get().code, FrameStatusCode::kStopped);
	ASSERT_EQ(shutdown.wait_for(kWakeBound), std::future_status::ready);
	EXPECT_EQ(probe->Renders(), 0);
}

TEST_F(OffscreenHostTest, QuiesceWakesABlockedSubmitAndClosesConsumers)
{
	const auto consumer = host->OpenCamera("cam", kEveryStep, PlaneMask::kRgb);
	probe->SetBlock(true);
	ASSERT_TRUE(SubmitAsync(0.001).get().ok());
	ASSERT_TRUE(probe->WaitForEntered(1));
	auto blocked = SubmitAsync(0.002);
	ASSERT_EQ(blocked.wait_for(kBlockedWindow), std::future_status::timeout);

	auto quiesce = std::async(std::launch::async, [this] { host->Quiesce(); });
	ASSERT_EQ(blocked.wait_for(kWakeBound), std::future_status::ready) << "reload must interrupt the physics wait";
	EXPECT_EQ(blocked.get().code, FrameStatusCode::kStopped);
	probe->Release();
	ASSERT_EQ(quiesce.wait_for(kWakeBound), std::future_status::ready);

	EXPECT_THROW(host->AcquireLatest(consumer, PlaneKind::kRgb), std::logic_error);
	sim.data->time = 0.003;
	EXPECT_TRUE(host->Submit(*sim.data).ok());
	std::this_thread::sleep_for(50ms);
	EXPECT_EQ(probe->Entered(), 1) << "nothing renders after quiesce";

	ASSERT_TRUE(host->BindModel(*sim.model, ModelGeneration(2)).ok());
	host->OpenCamera("cam", kEveryStep, PlaneMask::kRgb);
	sim.data->time = 0.004;
	ASSERT_TRUE(host->Submit(*sim.data).ok());
	ASSERT_TRUE(probe->WaitForEntered(2)) << "a rebound model renders again";
}

TEST_F(OffscreenHostTest, FailedTurnSurfacesAtTheNextSubmit)
{
	const auto consumer = host->OpenCamera("cam", kEveryStep, PlaneMask::kRgb);
	probe->fail_with    = RenderStatus::Failure(RenderStatusCode::kFrameUnavailable, "injected frame failure");
	sim.data->time      = 0.001;
	ASSERT_TRUE(host->Submit(*sim.data).ok());
	sim.data->time    = 0.002;
	const auto second = host->Submit(*sim.data);
	EXPECT_EQ(second.code, FrameStatusCode::kFrameUnavailable) << second.message;

	// Without demand the failure is still reported, so it does not flap back to ok between turns.
	host->CloseCamera(consumer);
	sim.data->time = 0.003;
	EXPECT_EQ(host->Submit(*sim.data).code, FrameStatusCode::kFrameUnavailable);

	ASSERT_TRUE(host->BindModel(*sim.model, ModelGeneration(2)).ok());
	sim.data->time = 0.004;
	EXPECT_TRUE(host->Submit(*sim.data).ok()) << "rebinding clears the previous model's failure";
}

TEST_F(OffscreenHostTest, ContextIntegrityFailureStopsSubmitting)
{
	host->OpenCamera("cam", kEveryStep, PlaneMask::kRgb);
	probe->throw_context_integrity = true;
	sim.data->time                 = 0.001;
	ASSERT_TRUE(host->Submit(*sim.data).ok());
	sim.data->time    = 0.002;
	const auto second = host->Submit(*sim.data);
	EXPECT_EQ(second.code, FrameStatusCode::kBackendFailure) << second.message;
	sim.data->time = 0.003;
	EXPECT_EQ(host->Submit(*sim.data).code, FrameStatusCode::kBackendFailure);
	std::this_thread::sleep_for(50ms);
	EXPECT_EQ(probe->Entered(), 1) << "no turn may start after a context-integrity failure";
}

TEST(OffscreenHost, BindModelRejectsCamerasOverTheFrameBudget)
{
	const ModelAndData sim(R"(<mujoco>
	  <visual><global offwidth="4096" offheight="4096"/></visual>
	  <worldbody><camera name="cam"/></worldbody>
	</mujoco>)");
	OffscreenHost host(std::make_unique<ProbeBackend>(std::make_shared<BackendProbe>()));
	const auto status = host.BindModel(*sim.model, ModelGeneration(1));
	EXPECT_EQ(status.code, FrameStatusCode::kGenerationCapacityExhausted) << status.message;
	EXPECT_THROW(host.OpenCamera("cam", kEveryStep, PlaneMask::kRgb), std::logic_error);
}

} // namespace
} // namespace mujoco_ros::rendering
