/*********************************************************************
 * Software License Agreement (BSD 3-Clause License)
 *
 *  Copyright (c) 2022-2026, Bielefeld University
 *  Copyright (c) 2026, Neura Robotics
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
 *   * Neither the name of Bielefeld University nor Neura Robotics nor the names of their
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

#include <gtest/gtest.h>

#include <mujoco_ros/middleware/middleware_core.hpp>
#include <mujoco_ros/studio/studio_ros_harness.hpp>
#include <mujoco_ros/util.hpp>
#include <mujoco_ros_laser/laser.hpp>
#include <mujoco_ros_testing_utils/ros_client_test_helpers.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <utility>
#include <vector>

using namespace mujoco_ros;
using namespace mujoco_ros::sensors::laser;
using mujoco_ros::studio::testing::StudioRosHarness;
using mujoco_ros::studio::testing::StudioRosHarnessOptions;
using namespace std::chrono_literals;

namespace {

using LaserScanMsg      = sensor_msgs::msg::LaserScan;
using LaserScanConstPtr = LaserScanMsg::ConstSharedPtr;
using Params            = std::vector<std::pair<std::string, rclcpp::ParameterValue>>;

std::string get_laser_model_path(const char *asset = "laser_world.xml")
{
	return ament_index_cpp::get_package_share_directory("mujoco_ros_laser") + "/assets/" + asset;
}

Params laser_plugin_params()
{
	using rclcpp::ParameterValue;
	const std::string p = "MujocoPlugins.mujoco_ros_laser.";
	return {
		{ p + "type", ParameterValue(std::string("mujoco_ros_laser/LaserPlugin")) },
		{ p + "sensors", ParameterValue(std::vector<std::string>{ "scan" }) },
		{ p + "scan.site_attached", ParameterValue(std::string("laser_site")) },
		{ p + "scan.frame_id", ParameterValue(std::string("scan")) },
		{ p + "scan.visualize", ParameterValue(true) },
		{ p + "scan.update_rate", ParameterValue(10.0) },
		{ p + "scan.min_range", ParameterValue(0.1) },
		{ p + "scan.max_range", ParameterValue(30.0) },
		{ p + "scan.range_resolution", ParameterValue(0.01) },
		{ p + "scan.angular_resolution", ParameterValue(0.02) },
		{ p + "scan.min_angle", ParameterValue(-1.57) },
		{ p + "scan.max_angle", ParameterValue(1.57) },
	};
}

// Spins a separate client node, as a downstream node would, so subscriptions deliver while the test thread steps. A
// stop flag instead of executor.cancel(): cancel() before spin() has started is lost and the join would hang.
class ClientNode
{
public:
	ClientNode() : node_(std::make_shared<rclcpp::Node>("laser_test_client"))
	{
		executor_.add_node(node_);
		spin_ = std::thread([this] {
			while (!stop_.load()) {
				executor_.spin_once(10ms);
			}
		});
	}
	~ClientNode()
	{
		stop_.store(true);
		spin_.join();
	}
	rclcpp::Node *get() { return node_.get(); }

private:
	rclcpp::Node::SharedPtr node_;
	rclcpp::executors::SingleThreadedExecutor executor_;
	std::atomic<bool> stop_{ false };
	std::thread spin_;
};

template <typename StampT>
int64_t stamp_to_ns(const StampT &stamp)
{
	return rclcpp::Time(stamp).nanoseconds();
}

// The sim is paused and driven by Step, so every scan is produced by the batch the test just stepped.
constexpr int kStepBatch = 5;

class LaserStudioFixture : public ::testing::Test
{
protected:
	virtual Params ExtraParams() const { return {}; }
	virtual std::vector<std::string> PluginOrder() const { return { "mujoco_ros_laser" }; }
	virtual std::string ModelPath() const { return get_laser_model_path(); }
	virtual bool ExpectLoaded() const { return true; }

	void SetUp() override
	{
		ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0);
		StudioRosHarnessOptions options;
		options.modelfile       = ModelPath();
		options.param_overrides = laser_plugin_params();
		options.param_overrides.emplace_back("MujocoPlugins.names", rclcpp::ParameterValue(PluginOrder()));
		options.param_overrides.emplace_back(
		    "MujocoPlugins.mujoco_ros_sensors.type",
		    rclcpp::ParameterValue(std::string("mujoco_ros_sensors/MujocoRosSensorsPlugin")));
		for (auto &override_param : ExtraParams()) {
			options.param_overrides.push_back(std::move(override_param));
		}
		harness_.Start(options);
		client_ = std::make_unique<ClientNode>();
		if (ExpectLoaded()) {
			ASSERT_EQ(core().PluginStatistics().size(), 1u);
			ASSERT_EQ(core().ReadyPluginCount(), 1u);
		}
	}

	void TearDown() override
	{
		client_.reset();
		harness_.Shutdown();
	}

	middleware::MiddlewareCore &core() { return harness_.handle().core(); }
	std::string scan_topic() const { return harness_.server_namespace() + "/scan"; }

	bool WaitForScanTopic()
	{
		const auto deadline = std::chrono::steady_clock::now() + 5s;
		while (std::chrono::steady_clock::now() < deadline) {
			if (testing::has_topic(testing::get_available_topics_for_test(client_->get()), scan_topic())) {
				return true;
			}
			std::this_thread::sleep_for(10ms);
		}
		return false;
	}

	template <typename Callback>
	auto Subscribe(Callback &&callback)
	{
		return client_->get()->create_subscription<LaserScanMsg>(scan_topic(), rclcpp::QoS(10),
		                                                         std::forward<Callback>(callback));
	}

	// Steps the paused sim until `done` holds; fails the caller's assertion on timeout.
	template <typename Done>
	bool StepUntil(std::chrono::seconds timeout, Done &&done)
	{
		const auto deadline = std::chrono::steady_clock::now() + timeout;
		while (!done() && std::chrono::steady_clock::now() < deadline) {
			core().Step(kStepBatch);
			std::this_thread::sleep_for(10ms);
		}
		return done();
	}

	LaserScanConstPtr WaitForScanMessage()
	{
		std::mutex mutex;
		LaserScanConstPtr message;
		auto sub = Subscribe([&](LaserScanConstPtr msg) {
			std::lock_guard<std::mutex> lock(mutex);
			message = msg;
		});
		StepUntil(5s, [&] {
			std::lock_guard<std::mutex> lock(mutex);
			return message != nullptr;
		});
		std::lock_guard<std::mutex> lock(mutex);
		return message;
	}

	StudioRosHarness harness_;
	std::unique_ptr<ClientNode> client_;
};

TEST_F(LaserStudioFixture, PluginLoaded)
{
	EXPECT_EQ(core().PluginStatistics().front().type, "mujoco_ros_laser/LaserPlugin") << "Plugin loading failed!";
}

// The laser is a custom-kind provider: it is on hub.Custom() and the unified Get, not on hub.Native().
TEST_F(LaserStudioFixture, RegistersOnHubUnderCustom)
{
	const auto &hub = harness_.sensors();
	const auto *s   = hub.Custom().Get("scan");
	ASSERT_NE(s, nullptr);
	EXPECT_TRUE(s->is_public());
	EXPECT_EQ(s->name(), "scan");
	EXPECT_EQ(hub.Get("scan"), s);
	EXPECT_EQ(hub.Native().Get("scan"), nullptr);
	EXPECT_EQ(hub.Custom().Names(), std::vector<std::string>{ "scan" });
}

TEST_F(LaserStudioFixture, ScanTopicCreated)
{
	EXPECT_TRUE(WaitForScanTopic()) << "Laser scan topic " << scan_topic() << " should have been generated";
}

TEST_F(LaserStudioFixture, PublishesLaserScan)
{
	const auto msg = WaitForScanMessage();
	ASSERT_TRUE(msg != nullptr) << "Could not get message on " << scan_topic();

	EXPECT_EQ(msg->header.frame_id, "scan");
	EXPECT_NEAR(msg->range_min, 0.1, 1e-6);
	EXPECT_NEAR(msg->range_max, 30.0, 1e-6);
	EXPECT_NEAR(msg->angle_min, -1.57, 1e-6);
	EXPECT_NEAR(msg->angle_max, 1.57, 1e-6);
	EXPECT_NEAR(msg->angle_increment, 0.02, 1e-6);
	EXPECT_FALSE(msg->ranges.empty());

	// Stamp is sim time (data->time): never ahead of the sim, and within a few step batches of it (the sim is paused
	// once a scan is seen, but delivery to the client lags the stepping loop).
	int64_t time_ns = 0;
	int64_t step_ns = 0;
	harness_.handle().WithBorrowedModel([&](const mjModel *m, const mjData *d) {
		time_ns = mujoco_ros::util::simTimeToNanoseconds(d->time);
		step_ns = mujoco_ros::util::simTimeToNanoseconds(m->opt.timestep);
	});
	const auto stamp_ns = stamp_to_ns(msg->header.stamp);
	EXPECT_EQ(stamp_ns % step_ns, 0);
	EXPECT_LE(stamp_ns, time_ns);
	EXPECT_GE(stamp_ns, time_ns - 30 * step_ns) << "Stamp lags data->time by more than a few step batches";
}

// Studio keeps sim time across an in-place reset and only follows the state backwards with sim_time_rewind on (history
// scrub, step back). Plugins survive that, so the laser's rate gate has to cope; the test rewinds data->time itself.
class RewindingLaserFixture : public LaserStudioFixture
{
protected:
	Params ExtraParams() const override { return { { "sim_time_rewind", rclcpp::ParameterValue(true) } }; }
};

TEST_F(RewindingLaserFixture, ScanStampRestartsAfterTimeRewind)
{
	std::atomic<int64_t> last_stamp_ns{ -1 };
	auto sub = Subscribe([&last_stamp_ns](LaserScanConstPtr msg) { last_stamp_ns = stamp_to_ns(msg->header.stamp); });

	ASSERT_TRUE(StepUntil(5s, [&] { return last_stamp_ns.load() >= 200'000'000; }))
	    << "Sim never advanced to 0.2 s before the rewind";
	const int64_t before_reset_ns = last_stamp_ns.load();

	harness_.handle().ApplyDataEdits([](mjModel *, mjData *d) { d->time = 0; });
	const bool restarted = StepUntil(3s, [&] {
		const int64_t latest = last_stamp_ns.load();
		return latest >= 0 && latest < before_reset_ns;
	});
	EXPECT_TRUE(restarted) << "No scan with a stamp below " << before_reset_ns << " ns after the rewind (last "
	                       << last_stamp_ns.load() << " ns): rate gate muted scans or stamp is not sim time";
}

// A Studio reset keeps sim time (see above) and the plugins; the laser must keep publishing across it.
TEST_F(LaserStudioFixture, ScanStillPublishedAfterReset)
{
	ASSERT_TRUE(WaitForScanMessage() != nullptr);
	ASSERT_TRUE(core().RequestReset());
	EXPECT_EQ(core().ReadyPluginCount(), 1u) << "The plugin must survive the reset";
	EXPECT_TRUE(WaitForScanMessage() != nullptr) << "No scan on " << scan_topic() << " after reset";
}

// Two plugins want the public name "scan"; the first one loaded keeps it, the second one's Load fails loud.
class HubCollisionFixture : public LaserStudioFixture
{
protected:
	std::string ModelPath() const override { return get_laser_model_path("laser_native_collision_world.xml"); }
	bool ExpectLoaded() const override { return false; }
};

class LaserAfterNativeFixture : public HubCollisionFixture
{
protected:
	std::vector<std::string> PluginOrder() const override { return { "mujoco_ros_sensors", "mujoco_ros_laser" }; }
};

class NativeAfterLaserFixture : public HubCollisionFixture
{
protected:
	std::vector<std::string> PluginOrder() const override { return { "mujoco_ros_laser", "mujoco_ros_sensors" }; }
};

class DuplicateLaserNameFixture : public HubCollisionFixture
{
protected:
	std::vector<std::string> PluginOrder() const override { return { "mujoco_ros_laser" }; }
	std::string ModelPath() const override { return get_laser_model_path("laser_world.xml"); }
	Params ExtraParams() const override
	{
		Params params;
		params.emplace_back("MujocoPlugins.mujoco_ros_laser.sensors",
		                    rclcpp::ParameterValue(std::vector<std::string>{ "first", "second" }));
		for (const char *key : { "first", "second" }) {
			const std::string prefix = std::string("MujocoPlugins.mujoco_ros_laser.") + key;
			params.emplace_back(prefix + ".site_attached", rclcpp::ParameterValue(std::string("laser_site")));
			params.emplace_back(prefix + ".name", rclcpp::ParameterValue(std::string("dup")));
		}
		return params;
	}
};

TEST_F(LaserAfterNativeFixture, DuplicateNameWithNativeFailsLoud)
{
	// The native stream registered first and stays; the laser's Load failed, so it never reached the hub.
	const auto &hub = harness_.sensors();
	ASSERT_NE(hub.Native().Get("scan"), nullptr);
	EXPECT_EQ(hub.Custom().Get("scan"), nullptr);
	EXPECT_EQ(hub.Custom().Names().size(), 0u);
	EXPECT_EQ(hub.Get("scan"), hub.Native().Get("scan"));

	EXPECT_EQ(core().ReadyPluginCount(), 1u) << "Only the native plugin may be callback-ready";
}

TEST_F(NativeAfterLaserFixture, NativeCollisionWithLaserFailsLoud)
{
	// The laser registered first and stays; the native plugin's Load failed instead of throwing uncaught.
	const auto &hub = harness_.sensors();
	ASSERT_NE(hub.Custom().Get("scan"), nullptr);
	EXPECT_EQ(hub.Native().Get("scan"), nullptr);
	EXPECT_EQ(hub.Native().Names().size(), 0u);
	EXPECT_EQ(hub.Get("scan"), hub.Custom().Get("scan"));

	EXPECT_EQ(core().ReadyPluginCount(), 1u) << "Only the laser plugin may be callback-ready";
}

TEST_F(DuplicateLaserNameFixture, DuplicateNamesInsideLaserPluginFailLoad)
{
	const auto &hub = harness_.sensors();
	EXPECT_EQ(hub.Custom().Names().size(), 0u);
	EXPECT_EQ(hub.Get("dup"), nullptr);
	EXPECT_EQ(core().ReadyPluginCount(), 0u) << "A laser plugin with duplicate names must not load";
}

class NoiseFreeLaserFixture : public LaserStudioFixture
{
protected:
	Params ExtraParams() const override
	{
		return { { "MujocoPlugins.mujoco_ros_laser.scan.sensor_std", rclcpp::ParameterValue(0.0) } };
	}
};

// Published ranges must equal a serial per-ray mj_ray loop with the laser's ray set and arguments, i.e. the
// mj_multiRay hot path is output-identical to the former serial path (noise disabled).
TEST_F(NoiseFreeLaserFixture, RangesMatchSerialMjRay)
{
	const auto msg = WaitForScanMessage();
	ASSERT_TRUE(msg != nullptr) << "Could not get message on " << scan_topic();
	ASSERT_GT(msg->ranges.size(), 100u);

	harness_.handle().WithBorrowedModel([&](const mjModel *m, const mjData *d) {
		const int site = mj_name2id(m, mjOBJ_SITE, "laser_site");
		ASSERT_GE(site, 0);

		mjtByte groups[mjNGROUP];
		std::fill(std::begin(groups), std::end(groups), 1);
		groups[1] = 0;

		const int mocap_body = mj_name2id(m, mjOBJ_BODY, "mocap_obs");
		ASSERT_GE(mocap_body, 0);

		int hits = 0; // hits on anything but the mocap box, so obs0..2 stay exercised
		for (size_t i = 0; i < msg->ranges.size(); ++i) {
			const double angle    = msg->angle_min + static_cast<double>(i) * msg->angle_increment;
			const mjtNum local[3] = { mju_cos(angle), mju_sin(angle), 0 };
			mjtNum dir[3];
			mju_mulMatVec3(dir, d->site_xmat + 9 * site, local);
			int geomid      = -1;
			mjtNum expected = mj_ray(m, d, d->site_xpos + 3 * site, dir, groups, 1, -1, &geomid, nullptr);
			hits += expected >= 0 && expected < msg->range_max && m->geom_bodyid[geomid] != mocap_body;
			if (expected < 0) {
				expected = msg->range_max;
			}
			expected = std::min<mjtNum>(std::max<mjtNum>(msg->range_min, expected), msg->range_max);
			// Boxes rest on the plane and may creep by micrometres between the scan step and this check.
			EXPECT_NEAR(msg->ranges[i], expected, 1e-4) << "ray " << i;
		}
		EXPECT_GT(hits, 5) << "Scan should hit the free obstacles in the laser world";
	});
}

// A mocap box in the beam must register in the scan and the range must follow mocap_pos, and a static world geom
// must still be hit. Guards MuJoCo >= 3.12 ray semantics: flg_static=1 hits mocap, dynamic and static geoms, while
// flg_static=0 would drop the static wall (and the ground plane).
TEST_F(NoiseFreeLaserFixture, RangesFollowMocapObstacle)
{
	int site = -1, mocap_id = -1, wall = -1;
	double half_extent = 0, sx = 0, sy = 0, box_y = 0;
	harness_.handle().WithBorrowedModel([&](const mjModel *m, const mjData *d) {
		site           = mj_name2id(m, mjOBJ_SITE, "laser_site");
		const int body = mj_name2id(m, mjOBJ_BODY, "mocap_obs");
		wall           = mj_name2id(m, mjOBJ_GEOM, "static_wall");
		ASSERT_GE(site, 0);
		ASSERT_GE(body, 0);
		ASSERT_GE(wall, 0);
		mocap_id = m->body_mocapid[body];
		ASSERT_GE(mocap_id, 0) << "mocap_obs must be a mocap body";
		ASSERT_EQ(m->body_weldid[m->geom_bodyid[wall]], 0) << "static_wall must be a world geom";
		half_extent = m->geom_size[3 * m->body_geomadr[body]];
		sx          = d->site_xpos[3 * site];
		sy          = d->site_xpos[3 * site + 1];
		box_y       = d->mocap_pos[3 * mocap_id + 1];
	});
	ASSERT_GE(mocap_id, 0);
	ASSERT_GE(site, 0);
	ASSERT_GE(wall, 0);

	// Ray index closest to the bearing of (x, y) from the laser site; the laser frame is axis-aligned with the world.
	auto ray_towards = [](const LaserScanMsg &msg, double x, double y, double &angle) {
		const size_t idx = static_cast<size_t>(std::lround((std::atan2(y, x) - msg.angle_min) / msg.angle_increment));
		angle            = msg.angle_min + static_cast<double>(idx) * msg.angle_increment;
		return idx;
	};

	// Range to the mocap box's -x face along the ray aimed at the box centre.
	auto mocap_range = [&](double box_x) -> double {
		harness_.handle().ApplyDataEdits([&](mjModel *, mjData *d) { d->mocap_pos[3 * mocap_id] = box_x; });
		const auto msg = WaitForScanMessage();
		EXPECT_TRUE(msg != nullptr);
		if (msg == nullptr) {
			return -1;
		}
		double angle;
		const size_t idx      = ray_towards(*msg, box_x - sx, box_y - sy, angle);
		const double expected = (box_x - half_extent - sx) / std::cos(angle);
		EXPECT_NEAR(msg->ranges[idx], expected, 1e-3) << "mocap box at x=" << box_x;
		return msg->ranges[idx];
	};

	const double near_range = mocap_range(3.0);
	const double far_range  = mocap_range(4.0);
	// Both ranges are checked analytically above; the oblique ray makes the delta slightly differ from 1.0.
	EXPECT_GT(far_range - near_range, 0.9) << "Range must follow the moved mocap box";

	// Static wall at +y, not shadowed by the mocap box (at -y): ray hits its -y face.
	const auto msg = WaitForScanMessage();
	ASSERT_TRUE(msg != nullptr);
	harness_.handle().WithBorrowedModel([&](const mjModel *m, const mjData *d) {
		const double *wc = d->geom_xpos + 3 * wall;
		double angle;
		const size_t idx    = ray_towards(*msg, wc[0] - sx, wc[1] - sy, angle);
		const double face_y = wc[1] - m->geom_size[3 * wall + 1];
		const double hit_x  = sx + (face_y - sy) / std::tan(angle);
		ASSERT_LT(std::abs(hit_x - wc[0]), m->geom_size[3 * wall]) << "test ray must land on the wall face";
		EXPECT_NEAR(msg->ranges[idx], (face_y - sy) / std::sin(angle), 1e-3) << "static world geom must be hit";
	});
}

// Every ray of a scan must advance the shared noise generator. Rays with identical true range then get distinct noise.
TEST(LaserNoise, RaysDrawDistinctNoiseSamples)
{
	const LaserConfig config("scan", "scan", 0, false, 10.0, 0.1, 30.0, 0.01, 0.02, -0.1, 0.1, 0.05);
	ASSERT_TRUE(config.is_set);
	ASSERT_GE(config.nrays, 3u);

	std::mt19937 generator(42);
	std::normal_distribution<double> noise_dist(0.0, 1.0);
	const mjtNum pos[3]     = { 0, 0, 0 };
	const mjtNum dir[3]     = { 1, 0, 0 };
	const float rgba[4]     = { 0, 0, 1, 1 };
	const mjtNum true_range = 5.0;

	LaserScan scan;
	scan.ranges.resize(config.nrays);
	for (uint i = 0; i < config.nrays; ++i) {
		ProcessRay(generator, noise_dist, config, nullptr, pos, dir, true_range, rgba, scan, static_cast<int>(i));
	}

	std::vector<float> distinct(scan.ranges.begin(), scan.ranges.end());
	std::sort(distinct.begin(), distinct.end());
	distinct.erase(std::unique(distinct.begin(), distinct.end()), distinct.end());
	EXPECT_GT(distinct.size(), config.nrays / 2) << "Rays of one scan reuse the same noise draw";

	// Same seed, same scan: reproducible.
	std::mt19937 generator2(42);
	std::normal_distribution<double> noise_dist2(0.0, 1.0);
	LaserScan scan2;
	scan2.ranges.resize(config.nrays);
	for (uint i = 0; i < config.nrays; ++i) {
		ProcessRay(generator2, noise_dist2, config, nullptr, pos, dir, true_range, rgba, scan2, static_cast<int>(i));
	}
	EXPECT_EQ(scan.ranges, scan2.ranges);
}

// The laser's own mount body carries a geom in the beam path. The scan must ignore it and report the real target.
class SelfHitLaserFixture : public NoiseFreeLaserFixture
{
protected:
	std::string ModelPath() const override { return get_laser_model_path("laser_self_hit_world.xml"); }
};

TEST_F(SelfHitLaserFixture, MountBodyGeomIsNotHit)
{
	const auto msg = WaitForScanMessage();
	ASSERT_TRUE(msg != nullptr) << "Could not get message on " << scan_topic();

	harness_.handle().WithBorrowedModel([&](const mjModel *m, const mjData *d) {
		const int site    = mj_name2id(m, mjOBJ_SITE, "laser_site");
		const int target  = mj_name2id(m, mjOBJ_GEOM, "target_wall");
		const int bracket = mj_name2id(m, mjOBJ_GEOM, "mount_bracket");
		ASSERT_GE(site, 0);
		ASSERT_GE(target, 0);
		ASSERT_GE(bracket, 0);
		ASSERT_EQ(m->geom_bodyid[bracket], m->site_bodyid[site]) << "bracket must belong to the laser's mount body";

		// Ray along the site x axis: expected range is the distance to the target wall's -x face.
		const size_t idx      = static_cast<size_t>(std::lround(-msg->angle_min / msg->angle_increment));
		const double angle    = msg->angle_min + static_cast<double>(idx) * msg->angle_increment;
		const double face_x   = d->geom_xpos[3 * target] - m->geom_size[3 * target];
		const double expected = (face_x - d->site_xpos[3 * site]) / std::cos(angle);
		EXPECT_GT(expected, 2.0);
		EXPECT_NEAR(msg->ranges[idx], expected, 1e-3) << "Ray reports the mount body's own bracket instead of the target";
	});
}

} // namespace

int main(int argc, char **argv)
{
	rclcpp::init(argc, argv);
	::testing::InitGoogleTest(&argc, argv);
	const int ret = RUN_ALL_TESTS();
	rclcpp::shutdown();
	return ret;
}
