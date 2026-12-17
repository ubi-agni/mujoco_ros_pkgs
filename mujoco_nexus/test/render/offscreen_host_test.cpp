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

#include <mujoco_nexus/rendering/offscreen_host.hpp>
#include <mujoco_nexus/rendering/render_backend_interface.hpp>

#include "offscreen_probe_backend.hpp"

namespace mujoco_nexus::rendering {
namespace {

using namespace std::chrono_literals;
using namespace test_support;

constexpr auto kEveryStep = std::chrono::nanoseconds(1);
// Long enough that a submit which does not wait would have returned; short enough to keep the suite fast.
constexpr auto kBlockedWindow = 200ms;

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

TEST_F(OffscreenHostTest, OffscreenConsumerVisualOptionsAreIsolated)
{
	const auto first             = host->OpenCamera("cam", kEveryStep, PlaneMask::kRgb);
	const auto second            = host->OpenCamera("cam", kEveryStep, PlaneMask::kRgb);
	auto com_options             = DefaultCameraVisualOptions();
	com_options.flags[mjVIS_COM] = 1;

	// The camera keeps one latest frame, so a differing sibling would be served this consumer's pixels.
	EXPECT_THROW(host->SetVisualOptions(first, com_options), std::logic_error);
	EXPECT_TRUE(SameVisualOptions(host->VisualOptions(first), DefaultCameraVisualOptions()));
	EXPECT_TRUE(SameVisualOptions(host->VisualOptions(second), DefaultCameraVisualOptions()));

	// Consumers on identical options still share one render.
	sim.data->time = 0.001;
	ASSERT_TRUE(host->Submit(*sim.data).ok());
	ASSERT_TRUE(probe->WaitForRenders(1));
	host->Quiesce();
	std::lock_guard<std::mutex> lock(probe->mutex);
	ASSERT_EQ(probe->rendered_options.size(), 1U);
	EXPECT_TRUE(SameVisualOptions(probe->rendered_options.front(), DefaultCameraVisualOptions()));
}

TEST_F(OffscreenHostTest, SoleConsumerRendersWithItsOwnOptionsUntilASiblingWouldMismatch)
{
	const auto first         = host->OpenCamera("cam", kEveryStep, PlaneMask::kRgb);
	auto options             = DefaultCameraVisualOptions();
	options.flags[mjVIS_COM] = 1;
	options.geomgroup[1]     = 0;
	host->SetVisualOptions(first, options);
	EXPECT_TRUE(SameVisualOptions(host->VisualOptions(first), options));
	EXPECT_THROW(host->OpenCamera("cam", kEveryStep, PlaneMask::kRgb), std::logic_error)
	    << "a default-option consumer must not share a camera rendering custom options";

	sim.data->time = 0.001;
	ASSERT_TRUE(host->Submit(*sim.data).ok());
	ASSERT_TRUE(probe->WaitForRenders(1));
	sim.data->time = 0.002;
	ASSERT_TRUE(host->Submit(*sim.data).ok());
	const auto lease = host->AcquireLatest(first, PlaneKind::kRgb);
	ASSERT_TRUE(lease.has_value());

	host->CloseCamera(first);
	EXPECT_NO_THROW(host->OpenCamera("cam", kEveryStep, PlaneMask::kRgb)) << "closing frees the camera";
	host->Quiesce();
	std::lock_guard<std::mutex> lock(probe->mutex);
	ASSERT_GE(probe->rendered_options.size(), 1U);
	EXPECT_TRUE(SameVisualOptions(probe->rendered_options.front(), options));
}

TEST_F(OffscreenHostTest, SetVisualOptionsRejectsClosedConsumer)
{
	const auto consumer = host->OpenCamera("cam", kEveryStep, PlaneMask::kRgb);
	host->CloseCamera(consumer);
	EXPECT_THROW(host->SetVisualOptions(consumer, DefaultCameraVisualOptions()), std::logic_error);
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

TEST_F(OffscreenHostTest, SetCameraResolutionsChangesRenderedPlaneSize)
{
	ASSERT_TRUE(host->SetCameraResolutions({ { "cam", { 16, 10 } } }).ok());
	const auto consumer = host->OpenCamera("cam", kEveryStep, PlaneMask::kRgb);
	sim.data->time      = 0.001;
	ASSERT_TRUE(host->Submit(*sim.data).ok());
	ASSERT_TRUE(probe->WaitForRenders(1));
	sim.data->time = 0.002;
	ASSERT_TRUE(host->Submit(*sim.data).ok());
	const auto lease = host->AcquireLatest(consumer, PlaneKind::kRgb);
	ASSERT_TRUE(lease.has_value());
	EXPECT_EQ(lease->layout().width, 16);
	EXPECT_EQ(lease->layout().height, 10);
}

TEST_F(OffscreenHostTest, SetCameraResolutionsFailsLoudWhileConsumersAreOpen)
{
	host->OpenCamera("cam", kEveryStep, PlaneMask::kRgb);
	EXPECT_THROW(host->SetCameraResolutions({ { "cam", { 16, 10 } } }), std::logic_error);
}

TEST_F(OffscreenHostTest, SetCameraResolutionsRejectsNonPositiveSize)
{
	EXPECT_THROW(host->SetCameraResolutions({ { "cam", { 0, 10 } } }), std::invalid_argument);
	EXPECT_THROW(host->SetCameraResolutions({ { "cam", { 16, -1 } } }), std::invalid_argument);
}

TEST_F(OffscreenHostTest, OpenCameraRejectsEmptyPlaneMask)
{
	EXPECT_THROW(host->OpenCamera("cam", kEveryStep, PlaneMask::kNone), std::invalid_argument);
}

} // namespace
} // namespace mujoco_nexus::rendering
