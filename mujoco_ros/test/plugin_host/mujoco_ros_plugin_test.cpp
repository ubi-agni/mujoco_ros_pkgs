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

/* Authors: David P. Leins */

// Product plugin lifecycle on the ROS Simulation Server (Studio host, in-process via StudioRosHarness): load, config,
// Control/Passive/LastStage dispatch, reset, statistics, failed load and reload rebinding. Every assertion goes
// through the Middleware Core (plugin handles, stats) or a client node, never through host-private state.

#include <gtest/gtest.h>

#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/ros/ros_version.hpp>
#include <mujoco_nexus/ros/studio/studio_ros_harness.hpp>
#include <mujoco_ros_msgs/srv/get_plugin_stats.hpp>
#include <mujoco_ros_testing_utils/ros_client_test_helpers.hpp>
#include <mujoco_ros_testing_utils/spinning_client_node.hpp>

#include "test_plugin/test_plugin.hpp"

#include <rcl_interfaces/srv/set_parameters.hpp>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#if MJR_ROS_VERSION == ROS_2

using namespace mujoco_nexus;
using namespace mujoco_nexus::ros;
using mujoco_nexus::ros::studio::testing::StudioRosHarness;
using mujoco_nexus::ros::studio::testing::StudioRosHarnessOptions;
using namespace std::chrono_literals;

namespace {

using Params = std::vector<std::pair<std::string, rclcpp::ParameterValue>>;

constexpr const char *kPluginName = "test_plugin";
constexpr const char *kPluginType = "mujoco_nexus_ros/TestPlugin";

bool WaitUntil(const std::function<bool()> &condition, std::chrono::milliseconds timeout = 5s)
{
	const auto deadline = std::chrono::steady_clock::now() + timeout;
	while (!condition() && std::chrono::steady_clock::now() < deadline) {
		std::this_thread::sleep_for(5ms);
	}
	return condition();
}

class StudioPluginTest : public ::testing::Test
{
protected:
	void SetUp() override { ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0); }

	void TearDown() override
	{
		client_.reset();
		harness_.Shutdown();
	}

	/// Starts the server with the test plugin configured under the name `test_plugin`.
	void StartServer(Params extra = {}, const std::string &model = "empty_world.xml")
	{
		StudioRosHarnessOptions options;
		options.modelfile = testing::get_test_model_path(model);
		options.param_overrides.emplace_back("MujocoPlugins.names",
		                                     rclcpp::ParameterValue(std::vector<std::string>{ kPluginName }));
		options.param_overrides.emplace_back(std::string("MujocoPlugins.") + kPluginName + ".type",
		                                     rclcpp::ParameterValue(std::string(kPluginType)));
		for (auto &param : extra) {
			options.param_overrides.push_back(std::move(param));
		}
		harness_.Start(options);
		client_ = std::make_unique<testing::SpinningClientNode>("plugin_test_client");
	}

	middleware::MiddlewareCore &core() { return harness_.handle().core(); }

	/// Runs `func(TestPlugin *)` on the live plugin instance of the active Plugin Generation. Throws when no plugin is
	/// ready, so a stale or failed plugin cannot be read by accident.
	template <typename Func>
	decltype(auto) WithTestPlugin(Func &&func)
	{
		const auto handles = core().GetPluginHandles();
		if (handles.size() != 1) {
			throw std::runtime_error("expected exactly one plugin handle, got " + std::to_string(handles.size()));
		}
		return handles.front().template WithBackend<TestPlugin>([&](TestPlugin &plugin) { return func(&plugin); });
	}

	bool Step(int count = 1) { return core().Step(count, true); }

	/// True once a plugin rebind newer than `previous` has loaded its Plugin Generation.
	bool WaitForRebind(PluginGeneration previous)
	{
		return WaitUntil([&] {
			if (core().plugin_generation().value() <= previous.value()) {
				return false;
			}
			try {
				return core().ActivePluginModelGeneration() == core().plugin_model_generation();
			} catch (const std::runtime_error &) {
				return false; // LoadGeneration still running
			}
		});
	}

	std::string ServerService(const std::string &name) const { return harness_.server_namespace() + "/" + name; }

	StudioRosHarness harness_;
	std::unique_ptr<testing::SpinningClientNode> client_;
};

} // namespace

TEST_F(StudioPluginTest, ControlCallback)
{
	StartServer();
	ASSERT_TRUE(WithTestPlugin([](TestPlugin *plugin) {
		plugin->ran_control_cb.store(false);
		return true;
	}));
	EXPECT_TRUE(Step());
	EXPECT_TRUE(WithTestPlugin([](TestPlugin *plugin) { return plugin->ran_control_cb.load(); }));
}

TEST_F(StudioPluginTest, PassiveCallback)
{
	StartServer();
	ASSERT_TRUE(WithTestPlugin([](TestPlugin *plugin) {
		plugin->ran_passive_cb.store(false);
		return true;
	}));
	EXPECT_TRUE(Step());
	EXPECT_TRUE(WithTestPlugin([](TestPlugin *plugin) { return plugin->ran_passive_cb.load(); }));
}

TEST_F(StudioPluginTest, LastCallback)
{
	StartServer();
	EXPECT_FALSE(WithTestPlugin([](TestPlugin *plugin) { return plugin->ran_last_cb.load(); }));
	EXPECT_TRUE(Step());
	EXPECT_TRUE(WithTestPlugin([](TestPlugin *plugin) { return plugin->ran_last_cb.load(); }));
}

TEST_F(StudioPluginTest, LoadPlugin)
{
	StartServer();
	EXPECT_EQ(core().PluginStatistics().size(), 1U) << "the server should have 1 plugin registered";
	EXPECT_EQ(core().ReadyPluginCount(), 1U) << "the server should have 1 plugin loaded";
	EXPECT_EQ(core().OperationalStatus(), 0);
}

TEST_F(StudioPluginTest, ResetPlugin)
{
	StartServer();
	ASSERT_TRUE(WithTestPlugin([](TestPlugin *plugin) {
		plugin->ran_reset.store(false);
		return true;
	}));
	EXPECT_TRUE(core().RequestReset());
	EXPECT_TRUE(WaitUntil([&] { return WithTestPlugin([](TestPlugin *plugin) { return plugin->ran_reset.load(); }); }))
	    << "the plugin Reset was not called before the timeout";
}

TEST_F(StudioPluginTest, GetConfigToplevel)
{
	StartServer();
	EXPECT_TRUE(WithTestPlugin([](TestPlugin *plugin) { return plugin->got_config_param.load(); }));
}

TEST_F(StudioPluginTest, GetConfigArray)
{
	StartServer();
	EXPECT_TRUE(WithTestPlugin([](TestPlugin *plugin) { return plugin->got_lvl1_nested_array.load(); }));
	EXPECT_TRUE(WithTestPlugin([](TestPlugin *plugin) { return plugin->got_lvl2_nested_array.load(); }));
}

TEST_F(StudioPluginTest, GetConfigStruct)
{
	StartServer();
	EXPECT_TRUE(WithTestPlugin([](TestPlugin *plugin) { return plugin->got_lvl1_nested_struct.load(); }));
	EXPECT_TRUE(WithTestPlugin([](TestPlugin *plugin) { return plugin->got_lvl2_nested_struct.load(); }));
}

TEST_F(StudioPluginTest, FailedLoad)
{
	StartServer({ { "should_fail", rclcpp::ParameterValue(true) } });

	const auto stats = core().PluginStatistics();
	ASSERT_EQ(stats.size(), 1U) << "the server should have 1 plugin registered";
	EXPECT_EQ(stats.front().type, kPluginType);
	EXPECT_EQ(core().ReadyPluginCount(), 0U) << "a plugin whose Load failed must not be ready";
	const auto diagnostics = core().PluginDiagnostics();
	ASSERT_EQ(diagnostics.size(), 1U);
	EXPECT_EQ(diagnostics.front().name, kPluginName);
	EXPECT_EQ(diagnostics.front().type, kPluginType);
	EXPECT_EQ(diagnostics.front().phase, "load");
}

TEST_F(StudioPluginTest, FailedLoadRecoverReload)
{
	StartServer({ { "should_fail", rclcpp::ParameterValue(true) } });
	ASSERT_EQ(core().PluginStatistics().size(), 1U);
	ASSERT_EQ(core().ReadyPluginCount(), 0U);

	// The plugin reads should_fail from the server node on every Load, so clearing it lets the reload recover.
	testing::ServiceCall<rcl_interfaces::srv::SetParameters> set;
	rcl_interfaces::msg::Parameter parameter;
	parameter.name             = "should_fail";
	parameter.value.type       = rcl_interfaces::msg::ParameterType::PARAMETER_BOOL;
	parameter.value.bool_value = false;
	set.request.parameters     = { parameter };
	ASSERT_TRUE(testing::service_call_for_test(client_->get(), ServerService("set_parameters"), set));
	ASSERT_EQ(set.response.results.size(), 1U);
	ASSERT_TRUE(set.response.results.front().successful) << set.response.results.front().reason;

	const auto before = core().plugin_generation();
	ASSERT_TRUE(core().RequestReload());
	ASSERT_TRUE(WaitForRebind(before)) << "the reload did not rebind the plugins";
	EXPECT_EQ(core().PluginStatistics().size(), 1U);
	EXPECT_EQ(core().ReadyPluginCount(), 1U) << "the plugin should load after the failure is cleared";
}

TEST_F(StudioPluginTest, FailedLoadReset)
{
	StartServer({ { "should_fail", rclcpp::ParameterValue(true) } });
	ASSERT_EQ(core().ReadyPluginCount(), 0U);

	EXPECT_TRUE(core().RequestReset());
	EXPECT_TRUE(WaitUntil([&] { return !core().GetControlSnapshot().reset_requested; }))
	    << "the reset request was not consumed before the timeout";
	EXPECT_TRUE(Step(10));
	EXPECT_EQ(core().ReadyPluginCount(), 0U) << "a failed plugin must remain inactive";
}

TEST_F(StudioPluginTest, ReloadRejectsOldPluginGenerationAndActivatesOnlyNewCallbacks)
{
	StartServer();

	PluginGeneration old_generation;
	core().WithPluginAccess([&](const ScopedPluginAccess &access) { old_generation = access.Generation(); });

	ASSERT_TRUE(core().RequestReload());
	ASSERT_TRUE(WaitForRebind(old_generation));
	EXPECT_THROW(core().WithPluginAccess(old_generation, [](const ScopedPluginAccess &) {}), std::runtime_error);

	ASSERT_TRUE(WithTestPlugin([](TestPlugin *plugin) {
		plugin->ran_control_cb.store(false);
		return true;
	}));
	ASSERT_TRUE(Step());
	EXPECT_TRUE(WithTestPlugin([](TestPlugin *plugin) { return plugin->ran_control_cb.load(); }));
}

TEST_F(StudioPluginTest, ReloadRebindBumpsPluginGenerationAndDropsCrossGenerationState)
{
	StartServer();

	ASSERT_TRUE(Step());
	ASSERT_TRUE(WithTestPlugin([](TestPlugin *plugin) { return plugin->ran_control_cb.load(); }))
	    << "the old generation plugin must have run Control before the reload";

	PluginGeneration old_generation;
	core().WithPluginAccess([&](const ScopedPluginAccess &access) { old_generation = access.Generation(); });
	const int previous_loads        = TestPlugin::load_count.load();
	const int previous_destructions = TestPlugin::destruction_count.load();

	ASSERT_TRUE(core().RequestReload());
	ASSERT_TRUE(WaitForRebind(old_generation));

	PluginGeneration new_generation;
	core().WithPluginAccess([&](const ScopedPluginAccess &access) { new_generation = access.Generation(); });
	EXPECT_GT(new_generation.value(), old_generation.value()) << "a rebind must bump the Plugin Generation";
	EXPECT_GT(TestPlugin::load_count.load(), previous_loads) << "a rebind must load a fresh plugin instance";
	EXPECT_GT(TestPlugin::destruction_count.load(), previous_destructions)
	    << "a rebind must destroy the previous plugin instance";
	EXPECT_EQ(core().ReadyPluginCount(), 1U);
	EXPECT_THROW(core().WithPluginAccess(old_generation, [](const ScopedPluginAccess &) {}), std::runtime_error);

	// A new instance has no callback state from the previous generation.
	EXPECT_TRUE(WithTestPlugin([](TestPlugin *plugin) { return !plugin->ran_control_cb.load(); }))
	    << "plugin state leaked across Plugin Generations";
	for (const auto &handle : core().GetPluginHandles()) {
		EXPECT_EQ(handle.Generation(), new_generation);
	}
}

namespace {

class StudioPluginStatsTest : public StudioPluginTest
{
protected:
	/// The stats as a remote client sees them, through the get_plugin_stats service.
	mujoco_ros_msgs::srv::GetPluginStats::Response ServiceStats()
	{
		testing::ServiceCall<mujoco_ros_msgs::srv::GetPluginStats> call;
		EXPECT_TRUE(testing::service_call_for_test(client_->get(), ServerService("get_plugin_stats"), call))
		    << "the get_plugin_stats service call failed";
		return call.response;
	}
};

} // namespace

TEST_F(StudioPluginStatsTest, PluginStats_InitialPaused)
{
	StartServer();
	EXPECT_FALSE(core().GetControlSnapshot().running) << "the server should start paused";

	const auto response = ServiceStats();
	ASSERT_EQ(response.stats.size(), 1U);
	EXPECT_EQ(response.stats[0].plugin_type, kPluginType);
	EXPECT_GT(response.stats[0].load_time, -1.f) << "the load time should be set";
	EXPECT_EQ(response.stats[0].reset_time, -1.f) << "the reset time should be unset";
	EXPECT_NEAR(response.stats[0].ema_steptime_control, 0, 1e-7) << "Control has not run yet";
	EXPECT_NEAR(response.stats[0].ema_steptime_passive, 0, 1e-7) << "Passive has not run yet";
	EXPECT_NEAR(response.stats[0].ema_steptime_render, 0, 1e-8);
	EXPECT_NEAR(response.stats[0].ema_steptime_last_stage, 0, 1e-8) << "LastStage has not run yet";

	const auto stats = core().PluginStatistics();
	ASSERT_EQ(stats.size(), 1U);
	EXPECT_EQ(stats[0].type, kPluginType);
	EXPECT_GT(stats[0].load_time, -1);
	EXPECT_EQ(stats[0].reset_time, -1);
	EXPECT_NEAR(stats[0].ema_steptime_control, 0, 1e-7);
	EXPECT_NEAR(stats[0].ema_steptime_passive, 0, 1e-7);
	EXPECT_NEAR(stats[0].ema_steptime_render, 0, 1e-8);
	EXPECT_NEAR(stats[0].ema_steptime_last_stage, 0, 1e-8);
}

TEST_F(StudioPluginStatsTest, PluginStats_SetTimesOnStep)
{
	StartServer();
	EXPECT_FALSE(core().GetControlSnapshot().running) << "the server should start paused";

	ASSERT_TRUE(Step(1));

	const auto response = ServiceStats();
	ASSERT_EQ(response.stats.size(), 1U);
	EXPECT_EQ(response.stats[0].plugin_type, kPluginType);
	EXPECT_GT(response.stats[0].load_time, -1.f);
	EXPECT_EQ(response.stats[0].reset_time, -1.f);
	EXPECT_GT(response.stats[0].ema_steptime_control, 0.f) << "Control time should be recorded after a step";
	EXPECT_GT(response.stats[0].ema_steptime_passive, 0.f) << "Passive time should be recorded after a step";
	EXPECT_GT(response.stats[0].ema_steptime_last_stage, 0.f) << "LastStage time should be recorded after a step";

	const auto stats = core().PluginStatistics();
	ASSERT_EQ(stats.size(), 1U);
	EXPECT_EQ(stats[0].type, kPluginType);
	EXPECT_EQ(stats[0].reset_time, -1);
	EXPECT_GT(stats[0].ema_steptime_control, 0);
	EXPECT_GT(stats[0].ema_steptime_passive, 0);
	EXPECT_GT(stats[0].ema_steptime_last_stage, 0);
}

TEST_F(StudioPluginStatsTest, PluginStats_ResetTimeOnReset)
{
	StartServer();
	ASSERT_TRUE(core().RequestReset());
	ASSERT_TRUE(WaitUntil([&] { return core().PluginStatistics().front().reset_time > -1; }))
	    << "the plugin reset stats were not recorded before the timeout";

	const auto response = ServiceStats();
	ASSERT_EQ(response.stats.size(), 1U);
	EXPECT_EQ(response.stats[0].plugin_type, kPluginType);
	EXPECT_GT(response.stats[0].reset_time, -1.f);
}

// A plugin entry without a type, and one naming an unknown type, must become visible failed plugins: counted as
// registered, never ready, with the reason in the diagnostics, and the server keeps stepping around them.
TEST(StudioPluginFailures, MissingTypeAndUnknownTypeBecomeFailedPlugins)
{
	ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0);
	StudioRosHarness harness;
	StudioRosHarnessOptions options;
	options.modelfile = testing::get_test_model_path("empty_world.xml");
	options.param_overrides.emplace_back("MujocoPlugins.names",
	                                     rclcpp::ParameterValue(std::vector<std::string>{ "missing_type", "bad_type" }));
	options.param_overrides.emplace_back("MujocoPlugins.bad_type.type",
	                                     rclcpp::ParameterValue(std::string("mujoco_nexus_ros/DoesNotExistPlugin")));
	harness.Start(options);
	auto &core = harness.handle().core();

	const auto stats = core.PluginStatistics();
	ASSERT_EQ(stats.size(), 2U);
	EXPECT_EQ(stats[0].name, "missing_type");
	EXPECT_EQ(stats[0].type, "");
	EXPECT_EQ(stats[1].name, "bad_type");
	EXPECT_EQ(stats[1].type, "mujoco_nexus_ros/DoesNotExistPlugin");
	EXPECT_EQ(core.ReadyPluginCount(), 0U);
	EXPECT_EQ(core.OperationalStatus(), 0) << "failed plugin adapters must leave the server idle";

	const auto diagnostics = core.PluginDiagnostics();
	ASSERT_EQ(diagnostics.size(), 2U);
	const auto find = [&](const std::string &name) {
		return std::find_if(diagnostics.begin(), diagnostics.end(),
		                    [&](const PluginLoadFailure &failure) { return failure.name == name; });
	};
	ASSERT_NE(find("missing_type"), diagnostics.end());
	EXPECT_EQ(find("missing_type")->error, "ROS 2 plugin configuration entry is missing type");
	ASSERT_NE(find("bad_type"), diagnostics.end());
	EXPECT_FALSE(find("bad_type")->error.empty());

	// Dispatch skips failed plugins: stepping and resetting around them must neither throw nor crash.
	EXPECT_TRUE(core.Step(3, true));
	EXPECT_TRUE(core.RequestReset());
	EXPECT_TRUE(core.Step(3, true));
	EXPECT_EQ(core.ReadyPluginCount(), 0U);
}

namespace {

class PairTestPlugin final : public MujocoPlugin, public IGeomPairConsumer
{
public:
	bool Load(const mjModel *, mjData *) override { return true; }
	void Reset() override {}
	bool CanSuppress() const noexcept override { return true; }
	PairDisposition OnGeomPair(const mjModel *, mjData *, int, int, mjtNum) override
	{
		return PairDisposition::Suppress;
	}
};

} // namespace

TEST(RosPluginAdapter, DiscoversOptionalGeomPairConsumer)
{
	auto plugin    = std::make_unique<PairTestPlugin>();
	auto *consumer = static_cast<IGeomPairConsumer *>(plugin.get());
	plugin_utils::RosPluginAdapter adapter(std::move(plugin));

	std::string error;
	ASSERT_TRUE(adapter.Load(nullptr, nullptr, error)) << error;
	ASSERT_EQ(adapter.GeomPairConsumer(), consumer);
	EXPECT_TRUE(consumer->CanSuppress());
	EXPECT_EQ(consumer->OnGeomPair(nullptr, nullptr, 0, 1, 0), PairDisposition::Suppress);
}

int main(int argc, char **argv)
{
	// The plugin node `/mujoco_server/test_plugin` takes its config from a parameter file, as a launch file would
	// give it; the server node's own parameters come from the harness.
	std::vector<char *> args(argv, argv + argc);
	std::string ros_args         = "--ros-args";
	std::string params_file_flag = "--params-file";
	std::string params_file      = TEST_PLUGIN_PARAMS_FILE;
	args.insert(args.end(), { ros_args.data(), params_file_flag.data(), params_file.data() });
	int ros_argc = static_cast<int>(args.size());
	rclcpp::init(ros_argc, args.data());
	::testing::InitGoogleTest(&argc, argv);
	const int ret = RUN_ALL_TESTS();
	rclcpp::shutdown();
	return ret;
}

#endif
