#include <gtest/gtest.h>

#include <mujoco_nexus/middleware/i_config_source.hpp>
#include <mujoco_nexus/middleware/detail/i_control_backend.hpp>
#include <mujoco_nexus/middleware/i_time_publisher.hpp>
#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/plugin_host.hpp>

#include "middleware_fakes.hpp"

#include <chrono>
#include <future>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace mujoco_nexus::middleware {
namespace {

using namespace test_support;

TEST(MiddlewareCore, MiddlewareCoreApplyRuntimeOptionsMatchesEnvContract)
{
	FakeControlBackend backend;
	mj_defaultOption(&backend.option);
	MiddlewareCore core(backend);

	const auto before = core.GetRuntimeOptions();
	ASSERT_TRUE(before.ok());
	const auto start_epoch = before.epoch;

	const auto applied = core.ApplyRuntimeOptions({ { "timestep", 0.002 } });
	ASSERT_TRUE(applied.ok());
	EXPECT_EQ(applied.epoch.value(), start_epoch.value() + 1);
	EXPECT_DOUBLE_EQ(backend.option.timestep, 0.002);
	EXPECT_EQ(backend.settings_changed, 1);

	// Invalid patch: rejected, epoch preserved, model untouched.
	const auto invalid = core.ApplyRuntimeOptions({ { "timestep", -1.0 } });
	EXPECT_FALSE(invalid.ok());
	EXPECT_EQ(invalid.epoch.value(), applied.epoch.value());
	EXPECT_DOUBLE_EQ(backend.option.timestep, 0.002);

	// Loading Window: same reject string as MujocoEnv, epoch preserved.
	backend.lifecycle  = ModelLifecyclePhase::kLoading;
	const auto loading = core.ApplyRuntimeOptions({ { "timestep", 0.004 } });
	ASSERT_FALSE(loading.ok());
	EXPECT_EQ(loading.error->message, "Runtime Options unavailable during Loading Window");
	EXPECT_EQ(loading.error->field, "");
	EXPECT_EQ(loading.epoch.value(), applied.epoch.value());
	EXPECT_FALSE(core.GetRuntimeOptions().ok());
	EXPECT_DOUBLE_EQ(backend.option.timestep, 0.002);
}

TEST(MiddlewareCore, TogglePausedKeepsAdminHashRule)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	EXPECT_FALSE(core.TogglePaused(true, "wrong"));
	EXPECT_TRUE(backend.running);
	EXPECT_TRUE(core.TogglePaused(true, "secret"));
	EXPECT_FALSE(backend.running);
	EXPECT_TRUE(core.TogglePaused(false, "wrong")); // unpausing is not gated
	EXPECT_TRUE(backend.running);
}

TEST(MiddlewareCore, RequestShutdownCallsBackendWhenHashOk)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	ASSERT_EQ(backend.shutdown_calls, 0);
	EXPECT_TRUE(core.RequestShutdown("secret"));
	EXPECT_EQ(backend.shutdown_calls, 1);
}

TEST(MiddlewareCore, RequestShutdownRejectsBadHash)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	EXPECT_FALSE(core.RequestShutdown("wrong"));
	EXPECT_FALSE(core.RequestShutdown());
	EXPECT_EQ(backend.shutdown_calls, 0);
	EXPECT_EQ(backend.errors.size(), 2u);
}

TEST(MiddlewareCore, AttachFromStringRequiresAdminHash)
{
	FakeControlBackend backend;
	backend.eval_mode = true;
	MiddlewareCore core(backend);
	EXPECT_THROW(core.AttachFromString("<mujoco/>", "world", "wrong"), std::runtime_error);
	EXPECT_THROW(core.AttachFromPath("/tmp/model.xml", "world", "wrong"), std::runtime_error);
	mjSpec *child = reinterpret_cast<mjSpec *>(0x1);
	EXPECT_THROW(core.AttachFromSpec(child, "world", "wrong"), std::runtime_error);
	EXPECT_THROW(core.DetachBody("sphere", "wrong"), std::runtime_error);
	EXPECT_EQ(backend.attach_calls, 0);
	EXPECT_EQ(backend.detach_calls, 0);
	EXPECT_EQ(backend.errors.size(), 4u);
}

TEST(MiddlewareCore, AttachFromStringDispatchesToBackend)
{
	FakeControlBackend backend;
	backend.eval_mode = true;
	MiddlewareCore core(backend);
	EXPECT_EQ(core.AttachFromString("<mujoco/>", "world", backend.admin_hash), "sphere");
	EXPECT_EQ(backend.attach_calls, 1);
	EXPECT_EQ(backend.last_attach_kind, "string");
	EXPECT_EQ(backend.last_attach_payload, "<mujoco/>");
	EXPECT_EQ(backend.last_attach_parent, "world");
}

TEST(MiddlewareCore, AttachFromStringPropagatesBackendFailure)
{
	FakeControlBackend backend;
	backend.throw_on_attach_detach = true;
	MiddlewareCore core(backend);
	EXPECT_THROW(core.AttachFromString("<mujoco/>", "world", backend.admin_hash), std::runtime_error);
	EXPECT_EQ(backend.attach_calls, 1);
}

TEST(MiddlewareCore, AttachFromPathAndSpecDispatchToBackend)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	EXPECT_EQ(core.AttachFromPath("/tmp/model.xml", "arm", backend.admin_hash), "sphere");
	EXPECT_EQ(backend.last_attach_kind, "path");
	EXPECT_EQ(backend.last_attach_payload, "/tmp/model.xml");
	EXPECT_EQ(backend.last_attach_parent, "arm");

	mjSpec *child = reinterpret_cast<mjSpec *>(0x1); // opaque to the Core and the Fake
	EXPECT_EQ(core.AttachFromSpec(child, "arm", backend.admin_hash), "sphere");
	EXPECT_EQ(backend.last_attach_kind, "spec");
	EXPECT_EQ(backend.last_attach_spec, child);
	EXPECT_EQ(backend.attach_calls, 2);
}

TEST(MiddlewareCore, DetachBodyDispatchesToBackend)
{
	FakeControlBackend backend;
	backend.eval_mode = true;
	MiddlewareCore core(backend);
	core.DetachBody("sphere", backend.admin_hash);
	EXPECT_EQ(backend.detach_calls, 1);
	EXPECT_EQ(backend.last_detach_body, "sphere");
}

TEST(MiddlewareCore, DetachBodyPropagatesBackendFailure)
{
	FakeControlBackend backend;
	backend.throw_on_attach_detach = true;
	MiddlewareCore core(backend);
	EXPECT_THROW(core.DetachBody("sphere", backend.admin_hash), std::runtime_error);
	EXPECT_EQ(backend.detach_calls, 1);
}

TEST(MiddlewareCore, ControlApiWithoutBackendFailsLoud)
{
	FakeConfigSource config;
	FakeTimePublisher time_pub;
	MiddlewareCore core(config, time_pub);
	EXPECT_THROW(core.ApplyRuntimeOptions({}), std::logic_error);
}

TEST(MiddlewareCore, UnattachedPortsFailLoud)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	EXPECT_THROW(core.config_source(), std::logic_error);
	EXPECT_THROW(core.time_publisher(), std::logic_error);

	FakeConfigSource config;
	FakeTimePublisher time_pub;
	core.AttachPorts(config, time_pub);
	EXPECT_EQ(&core.config_source(), &config);
	EXPECT_EQ(&core.time_publisher(), &time_pub);
}

TEST(MiddlewareCore, MiddlewareCoreConstructsWithFakePorts)
{
	FakeConfigSource config;
	FakeTimePublisher time_pub;
	MiddlewareCore core(config, time_pub);
	EXPECT_EQ(&core.config_source(), &config);
	EXPECT_EQ(&core.time_publisher(), &time_pub);
	EXPECT_EQ(time_pub.count, 0);
}

// --- Plugin Host owned by the Core (no MujocoEnv anywhere in this translation unit) ---

struct CountingPluginState
{
	int controls = 0;
};

class CountingAdapter : public IPluginAdapter
{
public:
	explicit CountingAdapter(int *live) : live_(live) { ++*live_; }
	~CountingAdapter() override { --*live_; }

	const std::string &Name() const override { return name_; }
	const std::string &Type() const override { return type_; }
	bool Load(const mjModel *, mjData *, std::string &) override { return true; }
	void Control(const mjModel *, mjData *) override { ++state_.controls; }
	void Passive(const mjModel *, mjData *) override {}
	void Render(const mjModel *, mjData *, mjvScene *) override {}
	void LastStage(const mjModel *, mjData *) override {}
	void Reset() override {}
	void GeometryChanged(const mjModel *, mjData *, int) override {}
	PluginStat Statistics() const override
	{
		PluginStat stat;
		stat.name = name_;
		stat.type = type_;
		return stat;
	}
	void *BackendObject() override { return &state_; }

private:
	int *live_;
	CountingPluginState state_;
	std::string name_ = "counter";
	std::string type_ = "test/CountingAdapter";
};

class CountingFactory final : public IPluginAdapterFactory
{
public:
	std::vector<std::unique_ptr<IPluginAdapter>> CreateAdapters() override
	{
		++creations;
		std::vector<std::unique_ptr<IPluginAdapter>> adapters;
		adapters.push_back(std::make_unique<CountingAdapter>(&live));
		return adapters;
	}
	int live      = 0;
	int creations = 0;
};

TEST(MiddlewareCore, RebindPluginsBumpsPluginGenerationAndDropsCrossGenerationState)
{
	FakeControlBackend backend;
	CountingFactory factory;
	MiddlewareCore core(backend);
	core.AttachPluginFactory(factory);

	const auto first = core.RebindPlugins(nullptr, nullptr, ModelGeneration(1));
	EXPECT_EQ(first.generation.value(), 1u);
	EXPECT_EQ(first.model_generation.value(), 1u);
	EXPECT_TRUE(first.failures.empty());
	ASSERT_EQ(core.GetPluginHandles().size(), 1u);
	const auto old_handle = core.GetPluginHandles().front();

	core.DispatchControl(ModelGeneration(1), nullptr, nullptr);
	EXPECT_EQ(old_handle.WithBackend<CountingPluginState>([](CountingPluginState &s) { return s.controls; }), 1);

	const auto second = core.RebindPlugins(nullptr, nullptr, ModelGeneration(2));
	EXPECT_EQ(second.generation.value(), 2u);
	EXPECT_EQ(core.plugin_generation().value(), 2u);
	EXPECT_EQ(factory.creations, 2);
	EXPECT_EQ(factory.live, 1) << "old Plugin Generation must be destroyed before the new one is active";

	// Old handle is rejected; the new generation starts from fresh plugin state.
	EXPECT_THROW(old_handle.WithAccess([](const ScopedPluginAccess &) {}), std::runtime_error);
	const auto new_handles = core.GetPluginHandles();
	ASSERT_EQ(new_handles.size(), 1u);
	EXPECT_EQ(new_handles.front().Generation().value(), 2u);
	EXPECT_EQ(new_handles.front().WithBackend<CountingPluginState>([](CountingPluginState &s) { return s.controls; }),
	          0);

	// Stale Model Generation callbacks are refused by the Core-hosted Plugin Host.
	EXPECT_THROW(core.DispatchControl(ModelGeneration(1), nullptr, nullptr), std::runtime_error);

	core.QuiescePlugins();
	EXPECT_EQ(factory.live, 0);
	EXPECT_EQ(core.ReadyPluginCount(), 0u);
}

TEST(MiddlewareCore, PluginHandleInvalidationDrainsAdmittedAccess)
{
	FakeControlBackend backend;
	CountingFactory factory;
	auto core = std::make_unique<MiddlewareCore>(backend);
	core->AttachPluginFactory(factory);
	core->RebindPlugins(nullptr, nullptr, ModelGeneration(1));
	auto handles = core->GetPluginHandles();
	ASSERT_EQ(handles.size(), 1u);
	const auto handle = handles.front();

	std::promise<void> access_entered_promise;
	auto access_entered = access_entered_promise.get_future();
	std::promise<void> release_access_promise;
	auto release_access = release_access_promise.get_future();
	std::exception_ptr access_error;
	std::thread active_access([&] {
		try {
			handle.WithAccess([&](const ScopedPluginAccess &) {
				access_entered_promise.set_value();
				release_access.wait();
			});
		} catch (...) {
			access_error = std::current_exception();
		}
	});
	if (access_entered.wait_for(std::chrono::seconds(2)) != std::future_status::ready) {
		release_access_promise.set_value();
		active_access.join();
		EXPECT_EQ(access_error, nullptr) << "plugin handle call failed before admission";
		FAIL() << "plugin handle call was not admitted";
	}

	std::promise<void> invalidation_started_promise;
	auto invalidation_started = invalidation_started_promise.get_future();
	std::promise<void> invalidation_returned_promise;
	auto invalidation_returned = invalidation_returned_promise.get_future();
	std::thread invalidation([&] {
		invalidation_started_promise.set_value();
		core->InvalidatePluginHandles();
		invalidation_returned_promise.set_value();
	});
	if (invalidation_started.wait_for(std::chrono::seconds(2)) != std::future_status::ready) {
		release_access_promise.set_value();
		active_access.join();
		invalidation.join();
		FAIL() << "handle invalidation did not start";
	}

	std::promise<bool> later_call_rejected_promise;
	auto later_call_rejected = later_call_rejected_promise.get_future();
	std::thread later_access([&] {
		try {
			handle.WithAccess([](const ScopedPluginAccess &) {});
			later_call_rejected_promise.set_value(false);
		} catch (const std::runtime_error &) {
			later_call_rejected_promise.set_value(true);
		} catch (...) {
			later_call_rejected_promise.set_value(false);
		}
	});
	const auto later_call_status = later_call_rejected.wait_for(std::chrono::seconds(2));
	EXPECT_EQ(later_call_status, std::future_status::ready)
	    << "new handle access must be rejected before admitted calls drain";
	if (later_call_status == std::future_status::ready) {
		EXPECT_TRUE(later_call_rejected.get());
	}
	const auto invalidation_status = invalidation_returned.wait_for(std::chrono::milliseconds(100));
	EXPECT_EQ(invalidation_status, std::future_status::timeout)
	    << "invalidation must wait for access admitted before shutdown";

	release_access_promise.set_value();
	active_access.join();
	later_access.join();
	invalidation.join();
	EXPECT_EQ(invalidation_returned.wait_for(std::chrono::milliseconds(0)), std::future_status::ready);
	try {
		handle.WithAccess([](const ScopedPluginAccess &) {});
		FAIL() << "invalidated handle access was admitted";
	} catch (const std::runtime_error &error) {
		EXPECT_STREQ(error.what(), "plugin handle belongs to a destroyed Middleware Core");
	}
}

TEST(MiddlewareCore, RequestReloadWorldForwardsToBackend)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);

	EXPECT_TRUE(core.RequestReloadWorld());
	EXPECT_EQ(backend.reload_world_requests, 1);
	EXPECT_EQ(backend.reload_requests, 0) << "stock Reload is a different action";
	EXPECT_EQ(backend.reset_requests, 0);
}

TEST(MiddlewareCore, RequestReloadWorldFromPathRoutesEmptyToStockAndNonEmptyWithPlacement)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);

	EXPECT_TRUE(core.RequestReloadWorldFromPath(""));
	EXPECT_EQ(backend.reload_world_requests, 1) << "an empty world is the stock Reload world";
	EXPECT_TRUE(backend.reload_world_path.empty());

	const mujoco_nexus::WorldPlacement pose{ { 1, 2, 3 }, { 1, 0, 0, 0 } };
	EXPECT_TRUE(core.RequestReloadWorldFromPath("/worlds/a.xml", pose));
	EXPECT_EQ(backend.reload_world_requests, 1);
	EXPECT_EQ(backend.reload_world_path, "/worlds/a.xml");
	ASSERT_TRUE(backend.reload_world_pose.has_value());
	EXPECT_EQ(backend.reload_world_pose->pos[2], 3);

	EXPECT_FALSE(core.RequestReloadWorldFromPath("", pose)) << "a placement without a world would be ignored";
	EXPECT_EQ(backend.reload_world_requests, 1);
	ASSERT_EQ(backend.errors.size(), 1u);
}

TEST(MiddlewareCore, RequestReloadWorldRefusalIsLoggedNotThrown)
{
	FakeControlBackend backend;
	backend.reject_reset_reload = true;
	MiddlewareCore core(backend);

	bool accepted = true;
	EXPECT_NO_THROW(accepted = core.RequestReloadWorld());
	EXPECT_FALSE(accepted);
	ASSERT_EQ(backend.errors.size(), 1u);
	EXPECT_NE(backend.errors[0].find("Reload world"), std::string::npos) << backend.errors[0];
}

TEST(MiddlewareCore, AfterRecompileRebindsPluginsAndReappliesRuntimeOptions)
{
	FakeControlBackend backend;
	CountingFactory factory;
	MiddlewareCore core(backend);
	core.AttachPluginFactory(factory);
	core.RebindPlugins(nullptr, nullptr, ModelGeneration(1));
	const auto before = core.plugin_generation().value();

	mjModel model{};
	mj_defaultOption(&model.opt);
	RuntimeOptionsPatch patch;
	patch.timestep = 0.004;
	core.SetPendingRuntimeOptionsPatch(patch);

	core.PrepareRecompile();
	EXPECT_EQ(core.plugin_generation().value(), before) << "Prepare must not rebind";

	const auto result = core.AfterRecompile(&model, nullptr, ModelGeneration(2));
	EXPECT_EQ(result.plugins.generation.value(), before + 1);
	EXPECT_EQ(core.plugin_generation().value(), before + 1);
	EXPECT_EQ(core.plugin_model_generation().value(), 2u);
	EXPECT_EQ(factory.live, 1);
	EXPECT_FALSE(result.options_error.has_value());
	EXPECT_DOUBLE_EQ(model.opt.timestep, 0.004);

	EXPECT_THROW(core.AfterRecompile(nullptr, nullptr, ModelGeneration(3)), std::logic_error);
}

TEST(MiddlewareCore, PrepareRecompileCallsControlCopyBackToSpec)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	ASSERT_EQ(backend.copy_back_calls, 0);

	core.PrepareRecompile();

	EXPECT_EQ(backend.copy_back_calls, 1);
}

TEST(MiddlewareCore, PrepareRecompilePropagatesCopyBackFailure)
{
	struct ThrowingBackend : FakeControlBackend
	{
		void ControlCopyBackToSpec() override { throw std::runtime_error("copyBack failed"); }
	} backend;
	MiddlewareCore core(backend);

	EXPECT_THROW(core.PrepareRecompile(), std::runtime_error);
}

TEST(MiddlewareCore, AfterRecompileReappliesLastAppliedRuntimeOptions)
{
	FakeControlBackend backend;
	mj_defaultOption(&backend.option);
	CountingFactory factory;
	MiddlewareCore core(backend);
	core.AttachPluginFactory(factory);
	ASSERT_TRUE(core.ApplyRuntimeOptions({ { "timestep", 0.004 } }).ok());
	core.ClearPendingRuntimeOptions();

	mjModel model{};
	mj_defaultOption(&model.opt);
	ASSERT_DOUBLE_EQ(model.opt.timestep, 0.002);
	const auto epoch = core.options_epoch().value();

	const auto result = core.AfterRecompile(&model, nullptr, ModelGeneration(2));
	EXPECT_FALSE(result.options_error.has_value());
	EXPECT_DOUBLE_EQ(model.opt.timestep, 0.004);
	EXPECT_EQ(core.options_epoch().value(), epoch + 1);
}

TEST(MiddlewareCore, AfterRecompileReappliesLastAppliedTwice)
{
	FakeControlBackend backend;
	mj_defaultOption(&backend.option);
	CountingFactory factory;
	MiddlewareCore core(backend);
	core.AttachPluginFactory(factory);
	ASSERT_TRUE(core.ApplyRuntimeOptions({ { "timestep", 0.004 } }).ok());

	for (unsigned gen = 2; gen <= 3; ++gen) {
		mjModel model{};
		mj_defaultOption(&model.opt);
		EXPECT_FALSE(core.AfterRecompile(&model, nullptr, ModelGeneration(gen)).options_error.has_value());
		EXPECT_DOUBLE_EQ(model.opt.timestep, 0.004) << "recompile " << gen;
	}
}

TEST(MiddlewareCore, AfterRecompileWithoutLastAppliedKeepsEpoch)
{
	FakeControlBackend backend;
	CountingFactory factory;
	MiddlewareCore core(backend);
	core.AttachPluginFactory(factory);
	mjModel model{};
	mj_defaultOption(&model.opt);
	const auto epoch = core.options_epoch().value();
	EXPECT_FALSE(core.AfterRecompile(&model, nullptr, ModelGeneration(2)).options_error.has_value());
	EXPECT_DOUBLE_EQ(model.opt.timestep, 0.002);
	EXPECT_EQ(core.options_epoch().value(), epoch);
}

TEST(MiddlewareCore, PluginApiWithoutFactoryFailsLoud)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	EXPECT_THROW(core.RebindPlugins(nullptr, nullptr, ModelGeneration(1)), std::logic_error);
	EXPECT_THROW(core.WithPluginAccess([](const ScopedPluginAccess &) {}), std::runtime_error);
}

TEST(MiddlewareCore, PendingRuntimeOptionsReapplyOnceToReboundModel)
{
	FakeControlBackend backend;
	mj_defaultOption(&backend.option);
	MiddlewareCore core(backend);

	RuntimeOptionsPatch patch;
	patch.timestep = 0.004;
	core.SetPendingRuntimeOptionsPatch(patch);
	const auto epoch = core.options_epoch().value();

	mjOption fresh;
	mj_defaultOption(&fresh);
	EXPECT_FALSE(core.ApplyPendingRuntimeOptions(fresh).has_value());
	EXPECT_DOUBLE_EQ(fresh.timestep, 0.004);
	EXPECT_EQ(core.options_epoch().value(), epoch + 1);

	// consumed: a later model generation does not receive it again
	mjOption next;
	mj_defaultOption(&next);
	EXPECT_FALSE(core.ApplyPendingRuntimeOptions(next).has_value());
	EXPECT_DOUBLE_EQ(next.timestep, 0.002);
	EXPECT_EQ(core.options_epoch().value(), epoch + 1);
}

} // namespace
} // namespace mujoco_nexus::middleware
