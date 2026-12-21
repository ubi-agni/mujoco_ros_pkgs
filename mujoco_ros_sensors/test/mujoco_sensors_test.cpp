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

#include <gtest/gtest.h>

#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/ros/studio/studio_ros_harness.hpp>
#include <mujoco_nexus/ros/util.hpp>
#include <mujoco_ros_sensors/mujoco_sensor_handler_plugin.hpp>
#include <mujoco_ros_sensors/sensor_stream.hpp>
#include <mujoco_ros_testing_utils/ros_client_test_helpers.hpp>
#include <mujoco_ros_testing_utils/spinning_client_node.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/quaternion_stamped.hpp>
#include <geometry_msgs/msg/vector3_stamped.hpp>
#include <mujoco_ros_msgs/msg/cam_projection_stamped.hpp>
#include <mujoco_ros_msgs/msg/geom_from_to_stamped.hpp>
#include <mujoco_ros_msgs/msg/scalar_stamped.hpp>
#include <mujoco_ros_msgs/msg/sensor_noise_model.hpp>
#include <mujoco_ros_msgs/srv/register_sensor_noise_models.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <Eigen/Dense>
#include <tf2/LinearMath/Matrix3x3.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

using namespace mujoco_nexus;
using namespace mujoco_nexus::ros;
using mujoco_nexus::ros::studio::testing::StudioRosHarness;
using mujoco_nexus::ros::studio::testing::StudioRosHarnessOptions;

namespace {

static constexpr int NUM_SAMPLES                      = 5000;
static constexpr double FIRST_MESSAGE_TIMEOUT_SECONDS = 5.0;
static constexpr double NOISY_MEAN_TOLERANCE          = 2e-3;
static constexpr double NOISY_VARIANCE_TOLERANCE      = 1e-4;
// GT samples are constant; Eigen variance is still denormal FP noise (~1e-28), not exact 0.
static constexpr double GT_VARIANCE_TOLERANCE = 1e-12;
// The sim is paused and driven by Step, so every message is produced by the batch the test just stepped.
static constexpr int kStepBatch = 5;

using CamProjectionStamped      = mujoco_ros_msgs::msg::CamProjectionStamped;
using GeomFromToStamped         = mujoco_ros_msgs::msg::GeomFromToStamped;
using PointStamped              = geometry_msgs::msg::PointStamped;
using QuaternionStamped         = geometry_msgs::msg::QuaternionStamped;
using RegisterSensorNoiseModels = mujoco_ros_msgs::srv::RegisterSensorNoiseModels;
using ScalarStamped             = mujoco_ros_msgs::msg::ScalarStamped;
using SensorNoiseModel          = mujoco_ros_msgs::msg::SensorNoiseModel;
using Vector3Stamped            = geometry_msgs::msg::Vector3Stamped;
using Params                    = std::vector<std::pair<std::string, rclcpp::ParameterValue>>;

template <typename MessageT>
using MessageConstPtr = typename MessageT::ConstSharedPtr;

std::string get_sensors_model_path(const std::string &file = "sensors_world.xml")
{
	return ament_index_cpp::get_package_share_directory("mujoco_ros_sensors") + "/test/" + file;
}

void wait_for_subscription_discovery()
{
	std::this_thread::sleep_for(std::chrono::milliseconds(250));
}

void compare_vectors(const std::vector<double> &a, const std::vector<double> &b, double tol, bool same)
{
	EXPECT_EQ(a.size(), b.size()) << "Size of compared vectors must be equal!";
	for (std::size_t i = 0; i < a.size(); i++) {
		if (same) {
			EXPECT_NEAR(a[i], b[i], tol) << "Vectors are not equal at index " << i;
		} else {
			EXPECT_NE(a[i], b[i]) << "Vectors are equal at index " << i;
		}
	}
}

int collected_samples(const std::atomic<int> &samples)
{
	return samples.load(std::memory_order_acquire);
}

int min_collected_samples(const std::atomic<int> &n, const std::atomic<int> &n_gt)
{
	return std::min(collected_samples(n), collected_samples(n_gt));
}

template <typename SampleWriterT>
void store_next_sample(std::atomic<int> &sample_count, SampleWriterT &&sample_writer)
{
	const int sample = sample_count.load(std::memory_order_relaxed);
	if (sample >= NUM_SAMPLES) {
		return;
	}

	sample_writer(sample);
	sample_count.store(sample + 1, std::memory_order_release);
}

struct SensorInfo
{
	int id        = -1;
	int adr       = 0;
	int dim       = 0;
	double cutoff = 1.0;
};

} // namespace

class SensorsFixture : public ::testing::Test
{
protected:
	/// Hook for params that must exist before the plugin loads (e.g. update_rate).
	virtual Params ExtraParams() const { return {}; }

	void setup(bool eval_mode, const std::string &model_file = "sensors_world.xml")
	{
		ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0);
		StudioRosHarnessOptions options;
		options.modelfile = get_sensors_model_path(model_file);
		options.param_overrides.emplace_back("MujocoPlugins.names",
		                                     rclcpp::ParameterValue(std::vector<std::string>{ "mujoco_ros_sensors" }));
		options.param_overrides.emplace_back(
		    "MujocoPlugins.mujoco_ros_sensors.type",
		    rclcpp::ParameterValue(std::string("mujoco_nexus_ros_sensors/MujocoRosSensorsPlugin")));
		options.param_overrides.emplace_back("eval_mode", rclcpp::ParameterValue(eval_mode));
		if (eval_mode) {
			options.admin_hash = "some_hash";
		}
		for (auto &param : ExtraParams()) {
			options.param_overrides.push_back(std::move(param));
		}
		harness_.Start(options);
		client_ = std::make_unique<testing::SpinningClientNode>("sensors_test_client");
	}

	void TearDown() override
	{
		client_.reset();
		harness_.Shutdown();
	}

	middleware::MiddlewareCore &core() { return harness_.handle().core(); }

	std::string TopicOf(const std::string &sensor) const { return harness_.server_namespace() + "/" + sensor; }

	std::vector<testing::TopicInfo> AvailableTopics() { return testing::get_available_topics_for_test(client_->get()); }

	SensorInfo FindSensor(const std::string &name)
	{
		SensorInfo info;
		harness_.handle().WithBorrowedModel([&](const mjModel *m, const mjData *) {
			info.id = mj_name2id(m, mjOBJ_SENSOR, name.c_str());
			if (info.id < 0) {
				return;
			}
			info.adr    = m->sensor_adr[info.id];
			info.dim    = m->sensor_dim[info.id];
			info.cutoff = m->sensor_cutoff[info.id] > 0 ? m->sensor_cutoff[info.id] : 1;
		});
		EXPECT_GE(info.id, 0) << "Could not find sensor `" << name << "' in model";
		return info;
	}

	/// Live sensordata value as the native streams publish it (divided by the sensor cutoff).
	double SensorData(const SensorInfo &sensor, int i = 0)
	{
		double value = 0.0;
		harness_.handle().WithBorrowedModel(
		    [&](const mjModel *, const mjData *d) { value = d->sensordata[sensor.adr + i] / sensor.cutoff; });
		return value;
	}

	std::vector<std::string> NamedSensors()
	{
		std::vector<std::string> names;
		harness_.handle().WithBorrowedModel([&](const mjModel *m, const mjData *) {
			for (int n = 0; n < m->nsensor; n++) {
				if (m->names[m->name_sensoradr[n]]) {
					names.emplace_back(mj_id2name(m, mjOBJ_SENSOR, n));
				}
			}
		});
		return names;
	}

	double SimTime()
	{
		double time = 0.0;
		harness_.handle().WithBorrowedModel([&](const mjModel *, const mjData *d) { time = d->time; });
		return time;
	}

	double Timestep()
	{
		double step = 0.0;
		harness_.handle().WithBorrowedModel([&](const mjModel *m, const mjData *) { step = m->opt.timestep; });
		return step;
	}

	mujoco_nexus::ros::sensors::ISensorStream *NativeStream(const std::string &name)
	{
		return const_cast<mujoco_nexus::ros::sensors::ISensorStream *>(
		    static_cast<const mujoco_nexus::ros::sensors::ISensorStream *>(harness_.sensors().Native().Get(name)));
	}

	template <typename MessageT, typename CallbackT>
	auto Subscribe(const std::string &topic, int queue_size, CallbackT &&callback)
	{
		return client_->get()->create_subscription<MessageT>(topic, rclcpp::QoS(queue_size),
		                                                     std::forward<CallbackT>(callback));
	}

	/// Steps the paused sim until `done` holds or the timeout passes.
	template <typename Done>
	bool StepUntil(std::chrono::duration<double> timeout, Done &&done)
	{
		const auto deadline = std::chrono::steady_clock::now() + timeout;
		while (!done() && std::chrono::steady_clock::now() < deadline) {
			core().Step(kStepBatch);
			std::this_thread::sleep_for(std::chrono::milliseconds(10));
		}
		return done();
	}

	template <typename MessageT>
	MessageConstPtr<MessageT> WaitForMessage(const std::string &topic, double timeout_seconds)
	{
		std::mutex mutex;
		MessageConstPtr<MessageT> message;
		auto sub = Subscribe<MessageT>(topic, 10, [&](MessageConstPtr<MessageT> msg) {
			std::lock_guard<std::mutex> lock(mutex);
			message = msg;
		});
		StepUntil(std::chrono::duration<double>(timeout_seconds), [&] {
			std::lock_guard<std::mutex> lock(mutex);
			return message != nullptr;
		});
		std::lock_guard<std::mutex> lock(mutex);
		return message;
	}

	template <typename MessageT>
	MessageConstPtr<MessageT> ExpectValueAndGt(const std::string &sensor)
	{
		wait_for_subscription_discovery();
		const auto gt    = WaitForMessage<MessageT>(TopicOf(sensor + "_GT"), FIRST_MESSAGE_TIMEOUT_SECONDS);
		const auto value = WaitForMessage<MessageT>(TopicOf(sensor), FIRST_MESSAGE_TIMEOUT_SECONDS);
		EXPECT_TRUE(gt != nullptr) << "No GT message for " << sensor;
		EXPECT_TRUE(value != nullptr) << "No value message for " << sensor;
		return value;
	}

	bool CallRegisterNoiseModels(testing::ServiceCall<RegisterSensorNoiseModels> &srv)
	{
		const auto service_name = TopicOf("mujoco_ros_sensors/sensors/register_noise_models");
		const auto deadline     = std::chrono::steady_clock::now() + std::chrono::seconds(2);
		while (!testing::service_exists(client_->get(), service_name, false) &&
		       std::chrono::steady_clock::now() < deadline) {
			std::this_thread::sleep_for(std::chrono::milliseconds(10));
		}
		return testing::service_call_for_test(client_->get(), service_name, srv);
	}

	/// Steps the paused sim in batches until NUM_SAMPLES arrived on both subscriptions.
	bool CollectSamples(std::atomic<int> &n, std::atomic<int> &n_gt)
	{
		static constexpr int STEP_BATCH_SIZE = 100;
		static constexpr int WARMUP_SAMPLES  = 5;

		wait_for_subscription_discovery();

		core().Step(WARMUP_SAMPLES);
		const auto warmup_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(250);
		while (min_collected_samples(n, n_gt) < WARMUP_SAMPLES && std::chrono::steady_clock::now() < warmup_deadline) {
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
		}
		n.store(0, std::memory_order_release);
		n_gt.store(0, std::memory_order_release);

		// The host runs one manual step per update tick, so a slow runner (coverage build, shared CPUs) only stretches
		// the wall time. Give up when the sample count stops advancing, not after a fixed total; the ctest TIMEOUT
		// still bounds the whole test.
		static constexpr auto STALL_LIMIT = std::chrono::seconds(30);
		auto deadline                     = std::chrono::steady_clock::now() + STALL_LIMIT;
		int best                          = 0;
		while ((collected_samples(n) < NUM_SAMPLES || collected_samples(n_gt) < NUM_SAMPLES) &&
		       std::chrono::steady_clock::now() < deadline) {
			if (const int now_collected = min_collected_samples(n, n_gt); now_collected > best) {
				best     = now_collected;
				deadline = std::chrono::steady_clock::now() + STALL_LIMIT;
			}
			const int missing_samples = NUM_SAMPLES - min_collected_samples(n, n_gt);
			const int steps_to_run    = std::min(STEP_BATCH_SIZE, std::max(1, missing_samples));
			const int target_samples  = std::min(NUM_SAMPLES, min_collected_samples(n, n_gt) + steps_to_run);
			core().Step(steps_to_run);

			const auto drain_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(250);
			while (min_collected_samples(n, n_gt) < target_samples && std::chrono::steady_clock::now() < drain_deadline) {
				std::this_thread::sleep_for(std::chrono::milliseconds(1));
			}
		}

		return collected_samples(n) >= NUM_SAMPLES && collected_samples(n_gt) >= NUM_SAMPLES;
	}

	std::vector<testing::TopicInfo> WaitForSensorTopics(bool expect_gt_topics)
	{
		std::vector<testing::TopicInfo> topics;
		const auto names    = NamedSensors();
		const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);

		while (std::chrono::steady_clock::now() < deadline) {
			topics = AvailableTopics();

			bool found_all_topics = true;
			for (const auto &sensor_name : names) {
				found_all_topics &= testing::has_topic(topics, TopicOf(sensor_name));
				if (expect_gt_topics) {
					found_all_topics &= testing::has_topic(topics, TopicOf(sensor_name + "_GT"));
				}
			}

			if (found_all_topics) {
				return topics;
			}

			std::this_thread::sleep_for(std::chrono::milliseconds(10));
		}

		return topics;
	}

	StudioRosHarness harness_;
	std::unique_ptr<testing::SpinningClientNode> client_;
};

class TrainEnvFixture : public SensorsFixture
{
protected:
	void SetUp() override { setup(false); }
};

class EvalEnvFixture : public SensorsFixture
{
protected:
	void SetUp() override { setup(true); }
};

/// World with sensors the plugin must skip (Ignore types, unresolvable refs) next to one valid sensor.
class SkipWorldFixture : public SensorsFixture
{
protected:
	void SetUp() override { setup(false, "sensors_skip_world.xml"); }
};

TEST_F(TrainEnvFixture, PluginLoaded)
{
	ASSERT_EQ(core().PluginStatistics().size(), 1u);
	EXPECT_EQ(core().ReadyPluginCount(), 1u);
	EXPECT_EQ(core().PluginStatistics().front().type, "mujoco_nexus_ros_sensors/MujocoRosSensorsPlugin");
}

TEST_F(TrainEnvFixture, NativeStreamsRegisteredInHub)
{
	WaitForSensorTopics(true);
	const auto native = harness_.sensors().Native();
	const auto names  = NamedSensors();
	for (const auto &sensor_name : names) {
		const auto *stream = native.Get(sensor_name);
		ASSERT_NE(stream, nullptr) << "No native stream for sensor " << sensor_name;
		EXPECT_TRUE(stream->is_public());
		EXPECT_EQ(stream->name(), sensor_name);
	}
	EXPECT_FALSE(names.empty());
	EXPECT_EQ(native.Names().size(), names.size());
	EXPECT_EQ(harness_.sensors().Custom().Names().size(), 0u);
}

TEST_F(TrainEnvFixture, SensorCreatedTrain)
{
	const auto topics = WaitForSensorTopics(true);

	for (const auto &sensor_name : NamedSensors()) {
		EXPECT_TRUE(testing::has_topic(topics, TopicOf(sensor_name)))
		    << "Value topic should have been generated for sensor " << sensor_name;
		EXPECT_TRUE(testing::has_topic(topics, TopicOf(sensor_name + "_GT")))
		    << "GT topic should have been generated for sensor " << sensor_name;
	}
}

TEST_F(EvalEnvFixture, SensorCreatedEval)
{
	const auto topics = WaitForSensorTopics(false);

	for (const auto &sensor_name : NamedSensors()) {
		EXPECT_TRUE(testing::has_topic(topics, TopicOf(sensor_name)))
		    << "Value topic should have been generated for sensor " << sensor_name;
		EXPECT_FALSE(testing::has_topic(topics, TopicOf(sensor_name + "_GT")))
		    << "GT topic should not have been generated for sensor " << sensor_name;
	}
}

TEST_F(TrainEnvFixture, Sensor3DOF)
{
	const auto sensor = FindSensor("vel_EE");
	ASSERT_GE(sensor.id, 0);

	const auto msgPtr_GT = WaitForMessage<Vector3Stamped>(TopicOf("vel_EE_GT"), FIRST_MESSAGE_TIMEOUT_SECONDS);
	const auto msgPtr    = WaitForMessage<Vector3Stamped>(TopicOf("vel_EE"), FIRST_MESSAGE_TIMEOUT_SECONDS);

	ASSERT_TRUE(msgPtr != nullptr) << "Could not get message on /vel_EE topic!";
	ASSERT_TRUE(msgPtr_GT != nullptr) << "Could not get message on /vel_EE_GT topic!";

	compare_vectors({ msgPtr_GT->vector.x, msgPtr_GT->vector.y, msgPtr_GT->vector.z },
	                { msgPtr->vector.x, msgPtr->vector.y, msgPtr->vector.z }, 1e-4, true);

	SensorNoiseModel noise_model;
	noise_model.mean        = { 0.0, 1.0, 0.0 };
	noise_model.std         = { 0.025, 0.0, 0.0 };
	noise_model.set_flag    = 7;
	noise_model.sensor_name = "vel_EE";

	testing::ServiceCall<RegisterSensorNoiseModels> srv;
	srv.request.noise_models.emplace_back(noise_model);
	srv.request.admin_hash = "example_hash";
	EXPECT_TRUE(CallRegisterNoiseModels(srv)) << "Service call failed!";

	std::array<double, 3 * NUM_SAMPLES> values{};
	std::array<double, 3 * NUM_SAMPLES> values_gt{};
	std::atomic<int> n{ 0 };
	std::atomic<int> n_gt{ 0 };

	auto sub = Subscribe<Vector3Stamped>(TopicOf("vel_EE"), NUM_SAMPLES,
	                                     [&values, &n](const MessageConstPtr<Vector3Stamped> &msg) {
		                                     store_next_sample(n, [&values, &msg](int sample) {
			                                     values[sample * 3]     = msg->vector.x;
			                                     values[sample * 3 + 1] = msg->vector.y;
			                                     values[sample * 3 + 2] = msg->vector.z;
		                                     });
	                                     });

	auto sub_gt = Subscribe<Vector3Stamped>(TopicOf("vel_EE_GT"), NUM_SAMPLES,
	                                        [&values_gt, &n_gt](const MessageConstPtr<Vector3Stamped> &msg) {
		                                        store_next_sample(n_gt, [&values_gt, &msg](int sample) {
			                                        values_gt[sample * 3]     = msg->vector.x;
			                                        values_gt[sample * 3 + 1] = msg->vector.y;
			                                        values_gt[sample * 3 + 2] = msg->vector.z;
		                                        });
	                                        });

	ASSERT_TRUE(CollectSamples(n, n_gt)) << "Sample collection stalled (got " << collected_samples(n) << " and "
	                                     << collected_samples(n_gt) << " of " << NUM_SAMPLES
	                                     << " expected, respectively)";

	compare_vectors({ values_gt[0], values_gt[1], values_gt[2] },
	                { SensorData(sensor, 0), SensorData(sensor, 1), SensorData(sensor, 2) }, 0.0001, true);

	Eigen::Map<Eigen::Matrix<double, NUM_SAMPLES, 3, Eigen::RowMajor>> values_map(values.data());
	Eigen::Map<Eigen::Matrix<double, NUM_SAMPLES, 3, Eigen::RowMajor>> values_gt_map(values_gt.data());

	auto diff                             = values_map - values_gt_map;
	Eigen::Matrix<double, 1, 3> means     = diff.colwise().mean();
	Eigen::Matrix<double, 1, 3> variances = (diff.rowwise() - diff.colwise().mean()).array().square().colwise().mean();

	EXPECT_NEAR(means(0), 0, NOISY_MEAN_TOLERANCE);
	EXPECT_NEAR(means(1), 1, NOISY_MEAN_TOLERANCE);
	EXPECT_NEAR(means(2), 0, NOISY_MEAN_TOLERANCE);

	EXPECT_NEAR(variances(0), 0.000625, NOISY_VARIANCE_TOLERANCE);
	EXPECT_NEAR(variances(1), 0., 5e-5);
	EXPECT_NEAR(variances(2), 0., 5e-5);

	Eigen::Matrix<double, 1, 3> means_gt = values_gt_map.colwise().mean();
	Eigen::Matrix<double, 1, 3> variances_gt =
	    (values_gt_map.rowwise() - values_gt_map.colwise().mean()).array().square().colwise().mean();

	EXPECT_NEAR(means_gt(0), SensorData(sensor, 0), 1e-3);
	EXPECT_NEAR(means_gt(1), SensorData(sensor, 1), 1e-3);
	EXPECT_NEAR(means_gt(2), SensorData(sensor, 2), 1e-3);

	EXPECT_NEAR(variances_gt(0), 0, GT_VARIANCE_TOLERANCE);
	EXPECT_NEAR(variances_gt(1), 0, GT_VARIANCE_TOLERANCE);
	EXPECT_NEAR(variances_gt(2), 0, GT_VARIANCE_TOLERANCE);
}

TEST_F(TrainEnvFixture, StampFollowsSimTime)
{
	const auto step_ns = util::simTimeToNanoseconds(Timestep());
	const auto before  = util::simTimeToNanoseconds(SimTime());
	const auto msg     = WaitForMessage<Vector3Stamped>(TopicOf("vel_EE_GT"), FIRST_MESSAGE_TIMEOUT_SECONDS);
	const auto after   = util::simTimeToNanoseconds(SimTime());
	ASSERT_TRUE(msg != nullptr) << "Could not get message on vel_EE_GT topic!";

	const auto stamp_ns = rclcpp::Time(msg->header.stamp).nanoseconds();
	// Stamps come from data->time: on the sim step grid, never ahead of the sim, and not stale or zero.
	EXPECT_EQ(stamp_ns % step_ns, 0) << "Stamp " << stamp_ns << " ns is not a multiple of the sim step " << step_ns;
	EXPECT_LE(stamp_ns, after) << "Stamp is ahead of data->time (wall/ROS clock leak?)";
	EXPECT_GE(stamp_ns, before - 10 * step_ns) << "Stamp lags data->time (stale or zero stamp?)";
}

TEST_F(TrainEnvFixture, Framepos)
{
	const auto sensor = FindSensor("immovable_pos");
	ASSERT_GE(sensor.id, 0);

	const auto msgPtr_GT = WaitForMessage<PointStamped>(TopicOf("immovable_pos_GT"), FIRST_MESSAGE_TIMEOUT_SECONDS);
	const auto msgPtr    = WaitForMessage<PointStamped>(TopicOf("immovable_pos"), FIRST_MESSAGE_TIMEOUT_SECONDS);

	ASSERT_TRUE(msgPtr != nullptr) << "Could not get message on /immovable_pos topic!";
	ASSERT_TRUE(msgPtr_GT != nullptr) << "Could not get message on /immovable_pos_GT topic!";

	compare_vectors({ msgPtr_GT->point.x, msgPtr_GT->point.y, msgPtr_GT->point.z },
	                { msgPtr->point.x, msgPtr->point.y, msgPtr->point.z }, 0.0001, true);

	SensorNoiseModel noise_model;
	noise_model.mean        = { 0.0, 1.0, 0.0 };
	noise_model.std         = { 0.025, 0.0, 0.0 };
	noise_model.set_flag    = 7;
	noise_model.sensor_name = "immovable_pos";

	testing::ServiceCall<RegisterSensorNoiseModels> srv;
	srv.request.noise_models.emplace_back(noise_model);
	srv.request.admin_hash = "example_hash";
	EXPECT_TRUE(CallRegisterNoiseModels(srv)) << "Service call failed!";

	std::array<double, 3 * NUM_SAMPLES> values{};
	std::array<double, 3 * NUM_SAMPLES> values_gt{};
	std::atomic<int> n{ 0 };
	std::atomic<int> n_gt{ 0 };

	auto sub = Subscribe<PointStamped>(TopicOf("immovable_pos"), NUM_SAMPLES,
	                                   [&values, &n](const MessageConstPtr<PointStamped> &msg) {
		                                   store_next_sample(n, [&values, &msg](int sample) {
			                                   values[sample * 3]     = msg->point.x;
			                                   values[sample * 3 + 1] = msg->point.y;
			                                   values[sample * 3 + 2] = msg->point.z;
		                                   });
	                                   });

	auto sub_gt = Subscribe<PointStamped>(TopicOf("immovable_pos_GT"), NUM_SAMPLES,
	                                      [&values_gt, &n_gt](const MessageConstPtr<PointStamped> &msg) {
		                                      store_next_sample(n_gt, [&values_gt, &msg](int sample) {
			                                      values_gt[sample * 3]     = msg->point.x;
			                                      values_gt[sample * 3 + 1] = msg->point.y;
			                                      values_gt[sample * 3 + 2] = msg->point.z;
		                                      });
	                                      });

	ASSERT_TRUE(CollectSamples(n, n_gt)) << "Sample collection stalled (got " << collected_samples(n) << " and "
	                                     << collected_samples(n_gt) << " of " << NUM_SAMPLES
	                                     << " expected, respectively)";

	compare_vectors({ values_gt[0], values_gt[1], values_gt[2] },
	                { SensorData(sensor, 0), SensorData(sensor, 1), SensorData(sensor, 2) }, 0.0001, true);

	Eigen::Map<Eigen::Matrix<double, NUM_SAMPLES, 3, Eigen::RowMajor>> values_map(values.data());
	Eigen::Map<Eigen::Matrix<double, NUM_SAMPLES, 3, Eigen::RowMajor>> values_gt_map(values_gt.data());

	auto diff                             = values_map - values_gt_map;
	Eigen::Matrix<double, 1, 3> means     = diff.colwise().mean();
	Eigen::Matrix<double, 1, 3> variances = (diff.rowwise() - diff.colwise().mean()).array().square().colwise().mean();

	EXPECT_NEAR(means(0), 0, NOISY_MEAN_TOLERANCE);
	EXPECT_NEAR(means(1), 1., NOISY_MEAN_TOLERANCE);
	EXPECT_NEAR(means(2), 0., NOISY_MEAN_TOLERANCE);

	EXPECT_NEAR(variances(0), 0.000625, NOISY_VARIANCE_TOLERANCE);
	EXPECT_NEAR(variances(1), 0., 5e-5);
	EXPECT_NEAR(variances(2), 0., 5e-5);

	Eigen::Matrix<double, 1, 3> means_gt = values_gt_map.colwise().mean();
	Eigen::Matrix<double, 1, 3> variances_gt =
	    (values_gt_map.rowwise() - values_gt_map.colwise().mean()).array().square().colwise().mean();

	EXPECT_NEAR(means_gt[0], SensorData(sensor, 0), 1e-3);
	EXPECT_NEAR(means_gt[1], SensorData(sensor, 1), 1e-3);
	EXPECT_NEAR(means_gt[2], SensorData(sensor, 2), 1e-3);

	EXPECT_NEAR(variances_gt[0], 0, GT_VARIANCE_TOLERANCE);
	EXPECT_NEAR(variances_gt[1], 0, GT_VARIANCE_TOLERANCE);
	EXPECT_NEAR(variances_gt[2], 0, GT_VARIANCE_TOLERANCE);
}

TEST_F(TrainEnvFixture, ScalarStamped)
{
	const auto sensor = FindSensor("vel_joint2");
	ASSERT_GE(sensor.id, 0);

	const auto msgPtr_GT = WaitForMessage<ScalarStamped>(TopicOf("vel_joint2_GT"), FIRST_MESSAGE_TIMEOUT_SECONDS);
	const auto msgPtr    = WaitForMessage<ScalarStamped>(TopicOf("vel_joint2"), FIRST_MESSAGE_TIMEOUT_SECONDS);

	ASSERT_TRUE(msgPtr != nullptr) << "Could not get message on /vel_joint2 topic!";
	ASSERT_TRUE(msgPtr_GT != nullptr) << "Could not get message on /vel_joint2_GT topic!";

	EXPECT_NEAR(msgPtr_GT->value, msgPtr->value, 0.0001) << "Without noise sensor value should equal GT";

	SensorNoiseModel noise_model;
	noise_model.mean        = { 1.0 };
	noise_model.std         = { 0.025 };
	noise_model.set_flag    = 1;
	noise_model.sensor_name = "vel_joint2";

	testing::ServiceCall<RegisterSensorNoiseModels> srv;
	srv.request.noise_models.emplace_back(noise_model);
	srv.request.admin_hash = "example_hash";
	EXPECT_TRUE(CallRegisterNoiseModels(srv)) << "Service call failed!";

	std::array<double, NUM_SAMPLES> values{};
	std::array<double, NUM_SAMPLES> values_gt{};
	std::atomic<int> n{ 0 };
	std::atomic<int> n_gt{ 0 };

	auto sub = Subscribe<ScalarStamped>(
	    TopicOf("vel_joint2"), NUM_SAMPLES, [&values, &n](const MessageConstPtr<ScalarStamped> &msg) {
		    store_next_sample(n, [&values, &msg](int sample) { values[sample] = msg->value; });
	    });

	auto sub_gt = Subscribe<ScalarStamped>(
	    TopicOf("vel_joint2_GT"), NUM_SAMPLES, [&values_gt, &n_gt](const MessageConstPtr<ScalarStamped> &msg) {
		    store_next_sample(n_gt, [&values_gt, &msg](int sample) { values_gt[sample] = msg->value; });
	    });

	ASSERT_TRUE(CollectSamples(n, n_gt)) << "Sample collection stalled (got " << collected_samples(n) << " and "
	                                     << collected_samples(n_gt) << " of " << NUM_SAMPLES
	                                     << " expected, respectively)";

	EXPECT_NEAR(values_gt[0], SensorData(sensor, 0), 0.0001) << "GT differs from actual sensor value";

	Eigen::Map<Eigen::Matrix<double, NUM_SAMPLES, 1>> values_map(values.data());
	Eigen::Map<Eigen::Matrix<double, NUM_SAMPLES, 1>> values_gt_map(values_gt.data());

	auto diff       = values_map - values_gt_map;
	double mean     = diff.colwise().mean()(0);
	double variance = (diff.rowwise() - diff.colwise().mean()).array().square().colwise().mean()(0);

	EXPECT_NEAR(mean, 1, 0.01);
	EXPECT_NEAR(variance, 0.000625, 0.0001);

	double mean_gt     = values_gt_map.colwise().mean()(0);
	double variance_gt = (values_gt_map.rowwise() - values_gt_map.colwise().mean()).array().square().colwise().mean()(0);

	EXPECT_NEAR(mean_gt, SensorData(sensor, 0), 0.0001);
	EXPECT_NEAR(variance_gt, 0, GT_VARIANCE_TOLERANCE);
}

TEST_F(TrainEnvFixture, Quaternion)
{
	const auto sensor = FindSensor("immovable_quat");
	ASSERT_GE(sensor.id, 0);

	const auto msgPtr_GT =
	    WaitForMessage<QuaternionStamped>(TopicOf("immovable_quat_GT"), FIRST_MESSAGE_TIMEOUT_SECONDS);
	const auto msgPtr = WaitForMessage<QuaternionStamped>(TopicOf("immovable_quat"), FIRST_MESSAGE_TIMEOUT_SECONDS);

	ASSERT_TRUE(msgPtr != nullptr) << "Could not get message on /immovable_quat topic!";
	ASSERT_TRUE(msgPtr_GT != nullptr) << "Could not get message on /immovable_quat_GT topic!";

	compare_vectors(
	    { msgPtr_GT->quaternion.w, msgPtr_GT->quaternion.x, msgPtr_GT->quaternion.y, msgPtr_GT->quaternion.z },
	    { msgPtr->quaternion.w, msgPtr->quaternion.x, msgPtr->quaternion.y, msgPtr->quaternion.z }, 0.0001, true);

	SensorNoiseModel noise_model;
	noise_model.mean        = { 0.0, 0.0, 1.0 };
	noise_model.std         = { 0.0, 0.0, 0.025 };
	noise_model.set_flag    = 7;
	noise_model.sensor_name = "immovable_quat";

	testing::ServiceCall<RegisterSensorNoiseModels> srv;
	srv.request.noise_models.emplace_back(noise_model);
	srv.request.admin_hash = "example_hash";
	EXPECT_TRUE(CallRegisterNoiseModels(srv)) << "Service call failed!";

	std::array<double, 3 * NUM_SAMPLES> values{};
	std::array<double, 3 * NUM_SAMPLES> values_gt{};
	std::vector<double> gt_quat;
	std::atomic<int> n{ 0 };
	std::atomic<int> n_gt{ 0 };

	auto sub = Subscribe<QuaternionStamped>(
	    TopicOf("immovable_quat"), NUM_SAMPLES, [&values, &n](const MessageConstPtr<QuaternionStamped> &msg) {
		    store_next_sample(n, [&values, &msg](int sample) {
			    tf2::Quaternion q;
			    tf2::fromMsg(msg->quaternion, q);
			    auto m = tf2::Matrix3x3(q);
			    m.getRPY(values[sample * 3], values[sample * 3 + 1], values[sample * 3 + 2]);
		    });
	    });

	auto sub_gt = Subscribe<QuaternionStamped>(
	    TopicOf("immovable_quat_GT"), NUM_SAMPLES,
	    [&values_gt, &gt_quat, &n_gt](const MessageConstPtr<QuaternionStamped> &msg) {
		    store_next_sample(n_gt, [&values_gt, &gt_quat, &msg](int sample) {
			    if (sample == 0) {
				    gt_quat = { msg->quaternion.w, msg->quaternion.x, msg->quaternion.y, msg->quaternion.z };
			    }
			    tf2::Quaternion q;
			    tf2::fromMsg(msg->quaternion, q);
			    auto m = tf2::Matrix3x3(q);
			    m.getRPY(values_gt[sample * 3], values_gt[sample * 3 + 1], values_gt[sample * 3 + 2]);
		    });
	    });

	ASSERT_TRUE(CollectSamples(n, n_gt)) << "Sample collection stalled (got " << collected_samples(n) << " and "
	                                     << collected_samples(n_gt) << " of " << NUM_SAMPLES
	                                     << " expected, respectively)";

	compare_vectors(gt_quat,
	                { SensorData(sensor, 0), SensorData(sensor, 1), SensorData(sensor, 2), SensorData(sensor, 3) },
	                0.0001, true);

	Eigen::Map<Eigen::Matrix<double, NUM_SAMPLES, 3, Eigen::RowMajor>> values_map(values.data());
	Eigen::Map<Eigen::Matrix<double, NUM_SAMPLES, 3, Eigen::RowMajor>> values_gt_map(values_gt.data());

	auto diff                             = values_map - values_gt_map;
	Eigen::Matrix<double, 1, 3> means     = diff.colwise().mean();
	Eigen::Matrix<double, 1, 3> variances = (diff.rowwise() - diff.colwise().mean()).array().square().colwise().mean();

	EXPECT_EQ(means(0), 0);
	EXPECT_EQ(means(1), 0);
	EXPECT_NEAR(means(2), 1, 0.01);

	EXPECT_NEAR(variances(0), 0., 5e-5);
	EXPECT_NEAR(variances(1), 0., 5e-5);
	EXPECT_NEAR(variances(2), 0.000625, 0.0001);

	Eigen::Matrix<double, 1, 3> means_gt = values_gt_map.colwise().mean();
	Eigen::Matrix<double, 1, 3> variances_gt =
	    (values_gt_map.rowwise() - values_gt_map.colwise().mean()).array().square().colwise().mean();

	double R, P, Y;
	tf2::Quaternion q;
	tf2::fromMsg(msgPtr_GT->quaternion, q);
	auto m = tf2::Matrix3x3(q);
	m.getRPY(R, P, Y);

	EXPECT_NEAR(means_gt(0), R, 0.0001);
	EXPECT_NEAR(means_gt(1), P, 0.0001);
	EXPECT_NEAR(means_gt(2), Y, 0.0001);

	EXPECT_NEAR(variances_gt(0), 0, GT_VARIANCE_TOLERANCE);
	EXPECT_NEAR(variances_gt(1), 0, GT_VARIANCE_TOLERANCE);
	EXPECT_NEAR(variances_gt(2), 0, GT_VARIANCE_TOLERANCE);
}

TEST_F(EvalEnvFixture, NoAdmEvalNoiseModelChange)
{
	SensorNoiseModel noise_model;
	noise_model.mean        = { 0.0, 1.0 };
	noise_model.std         = { 0.025, 0.0 };
	noise_model.set_flag    = 3;
	noise_model.sensor_name = "vel_EE";

	testing::ServiceCall<RegisterSensorNoiseModels> srv;
	srv.request.noise_models.emplace_back(noise_model);
	srv.request.admin_hash = "some_wrong_hash";

	EXPECT_TRUE(CallRegisterNoiseModels(srv)) << "Service call failed!";
	EXPECT_FALSE(srv.response.success) << "Service call should have failed!";
}

TEST_F(EvalEnvFixture, AllowedEvalNoiseModelChange)
{
	SensorNoiseModel noise_model;
	noise_model.mean        = { 0.0, 1.0 };
	noise_model.std         = { 0.025, 0.0 };
	noise_model.set_flag    = 3;
	noise_model.sensor_name = "vel_EE";

	testing::ServiceCall<RegisterSensorNoiseModels> srv;
	srv.request.noise_models.emplace_back(noise_model);
	srv.request.admin_hash = "some_hash";

	EXPECT_TRUE(CallRegisterNoiseModels(srv)) << "Service call failed!";
	EXPECT_TRUE(srv.response.success) << "Service call should have succeeded!";
}

TEST_F(TrainEnvFixture, UnknownSensorAddNoise)
{
	SensorNoiseModel noise_model;
	noise_model.mean        = { 0.0, 1.0 };
	noise_model.std         = { 0.025, 0.0 };
	noise_model.set_flag    = 3;
	noise_model.sensor_name = "unknown_sensor";

	testing::ServiceCall<RegisterSensorNoiseModels> srv;
	srv.request.noise_models.emplace_back(noise_model);
	srv.request.admin_hash = "example_hash";

	EXPECT_TRUE(CallRegisterNoiseModels(srv)) << "Service call failed!";
	EXPECT_TRUE(srv.response.success) << "Service call should have succeeded!";
}

namespace {

bool is_finite(double v)
{
	return std::isfinite(v);
}
} // namespace

TEST_F(TrainEnvFixture, FrameAngVelPublishesVector3)
{
	const auto world = ExpectValueAndGt<Vector3Stamped>("angvel_world");
	ASSERT_TRUE(world != nullptr);
	EXPECT_EQ(world->header.frame_id, "world");
	EXPECT_TRUE(is_finite(world->vector.x) && is_finite(world->vector.y) && is_finite(world->vector.z));

	const auto ref = ExpectValueAndGt<Vector3Stamped>("angvel_ref");
	ASSERT_TRUE(ref != nullptr);
	EXPECT_EQ(ref->header.frame_id, "base_link");
}

TEST_F(TrainEnvFixture, TendonActFrcPublishesScalar)
{
	const auto msg = ExpectValueAndGt<ScalarStamped>("tendon_act_frc");
	ASSERT_TRUE(msg != nullptr);
	EXPECT_EQ(msg->header.frame_id, "world");
	EXPECT_TRUE(is_finite(msg->value));
}

TEST_F(TrainEnvFixture, EnergySensorsPublishScalarWorldFrame)
{
	for (const char *name : { "energy_pot", "energy_kin" }) {
		const auto msg = ExpectValueAndGt<ScalarStamped>(name);
		ASSERT_TRUE(msg != nullptr) << name;
		EXPECT_EQ(msg->header.frame_id, "world") << name;
		EXPECT_TRUE(is_finite(msg->value)) << name;
	}
}

TEST_F(TrainEnvFixture, InsideSitePublishesScalar)
{
	const auto msg = ExpectValueAndGt<ScalarStamped>("inside_ball");
	ASSERT_TRUE(msg != nullptr);
	// Frame is the body owning the ref site (joint2_site sits on end_link).
	EXPECT_EQ(msg->header.frame_id, "end_link");
	EXPECT_TRUE(msg->value == 0.0 || msg->value == 1.0);
}

TEST_F(TrainEnvFixture, GeomDistNormalFromToPublish)
{
	const int dist_id = FindSensor("geom_dist").id;
	const int from_id = FindSensor("geom_fromto").id;
	ASSERT_GE(dist_id, 0);
	ASSERT_GE(from_id, 0);

	const auto dist = ExpectValueAndGt<ScalarStamped>("geom_dist");
	ASSERT_TRUE(dist != nullptr);
	EXPECT_EQ(dist->header.frame_id, "world");
	EXPECT_TRUE(is_finite(dist->value));

	const auto normal = ExpectValueAndGt<Vector3Stamped>("geom_normal");
	ASSERT_TRUE(normal != nullptr);
	EXPECT_EQ(normal->header.frame_id, "world");
	EXPECT_TRUE(is_finite(normal->vector.x) && is_finite(normal->vector.y) && is_finite(normal->vector.z));

	const auto from_to = ExpectValueAndGt<GeomFromToStamped>("geom_fromto");
	ASSERT_TRUE(from_to != nullptr);
	EXPECT_EQ(from_to->header.frame_id, "world");
	EXPECT_TRUE(is_finite(from_to->point_from.x) && is_finite(from_to->point_to.z));
}

TEST_F(TrainEnvFixture, GeomFromToValueMatchesSensordata)
{
	const auto sensor = FindSensor("geom_fromto");
	ASSERT_GE(sensor.id, 0);
	// A truncated or shifted 6-wide read would show up here as a mismatch.
	ASSERT_EQ(sensor.dim, 6);

	auto *native_stream = NativeStream("geom_fromto");
	ASSERT_NE(native_stream, nullptr);
	harness_.handle().WithBorrowedModel([&](const mjModel *m, const mjData *d) {
		const auto msg      = std::any_cast<GeomFromToStamped>(native_stream->BuildValue(m, d));
		const int adr       = m->sensor_adr[sensor.id];
		const double cutoff = m->sensor_cutoff[sensor.id] > 0 ? m->sensor_cutoff[sensor.id] : 1;
		EXPECT_NEAR(msg.point_from.x, d->sensordata[adr] / cutoff, 1e-6);
		EXPECT_NEAR(msg.point_from.z, d->sensordata[adr + 2] / cutoff, 1e-6);
		EXPECT_NEAR(msg.point_to.x, d->sensordata[adr + 3] / cutoff, 1e-6);
		EXPECT_NEAR(msg.point_to.z, d->sensordata[adr + 5] / cutoff, 1e-6);
	});
}

TEST_F(TrainEnvFixture, CamProjectionPublishesUV)
{
	const auto msg = ExpectValueAndGt<CamProjectionStamped>("cam_proj");
	ASSERT_TRUE(msg != nullptr);
	EXPECT_EQ(msg->header.frame_id, "cam1");
	EXPECT_TRUE(is_finite(msg->u) && is_finite(msg->v));
}

TEST_F(SkipWorldFixture, ValidSensorSurvivesSkippedNeighbours)
{
	const auto topics = WaitForSensorTopics(false);
	EXPECT_TRUE(testing::has_topic(topics, TopicOf("ball_pos")));
	EXPECT_NE(harness_.sensors().Native().Get("ball_pos"), nullptr);
}

TEST_F(SkipWorldFixture, UnresolvedInsideSiteSkipped)
{
	WaitForSensorTopics(false);
	const auto topics = AvailableTopics();
	for (const char *suffix : { "", "_GT" }) {
		EXPECT_FALSE(testing::has_topic(topics, TopicOf(std::string("inside_unnamed_body") + suffix)));
	}
	EXPECT_EQ(harness_.sensors().Native().Get("inside_unnamed_body"), nullptr);
}

TEST_F(SkipWorldFixture, IgnoreTypesHaveNoTopicsOrHubEntries)
{
	WaitForSensorTopics(false);
	const auto topics = AvailableTopics();
	for (const char *name : { "sim_clock", "ball_contact", "user_sensor" }) {
		for (const char *suffix : { "", "_GT" }) {
			EXPECT_FALSE(testing::has_topic(topics, TopicOf(std::string(name) + suffix))) << name << suffix;
		}
		EXPECT_EQ(harness_.sensors().Native().Get(name), nullptr) << name;
	}
	EXPECT_EQ(harness_.sensors().Native().Names().size(), 1u);
}

namespace {

constexpr double RATE_HZ = 10.0;

} // namespace

TEST_F(TrainEnvFixture, NoValuePublishWithoutSubscriber)
{
	auto *stream = NativeStream("vel_joint2");
	ASSERT_NE(stream, nullptr);
	auto gt_sub = Subscribe<ScalarStamped>(TopicOf("vel_joint2_GT"), 10, [](MessageConstPtr<ScalarStamped>) {});
	wait_for_subscription_discovery();
	core().Step(20);
	EXPECT_EQ(stream->value_publish_count(), 0u);
	EXPECT_GT(stream->gt_publish_count(), 0u);
}

TEST_F(TrainEnvFixture, NoGtPublishWithoutSubscriber)
{
	auto *stream = NativeStream("vel_joint2");
	ASSERT_NE(stream, nullptr);
	auto sub = Subscribe<ScalarStamped>(TopicOf("vel_joint2"), 10, [](MessageConstPtr<ScalarStamped>) {});
	wait_for_subscription_discovery();
	core().Step(20);
	EXPECT_GT(stream->value_publish_count(), 0u);
	EXPECT_EQ(stream->gt_publish_count(), 0u);
}

TEST_F(TrainEnvFixture, NoPublishWithoutAnySubscriber)
{
	auto *stream = NativeStream("vel_joint2");
	ASSERT_NE(stream, nullptr);
	core().Step(20);
	EXPECT_EQ(stream->value_publish_count(), 0u);
	EXPECT_EQ(stream->gt_publish_count(), 0u);
}

// Without a subscriber or an in-process reader a step builds nothing (no message, no noise draw): the first read
// after the step builds from the mjData it finds.
TEST_F(TrainEnvFixture, UnwatchedStreamIsNotBuiltByTheStep)
{
	auto *stream = NativeStream("vel_joint2");
	ASSERT_NE(stream, nullptr);
	const auto sensor = FindSensor("vel_joint2");
	ASSERT_GE(sensor.id, 0);
	core().Step(1);
	// Edit and read inside one hold: nothing may re-forward the model in between and overwrite the planted value.
	harness_.handle().HoldPhysics([&] {
		harness_.handle().EditLive([&](mjModel *, mjData *d) { d->sensordata[sensor.adr] = 123.5; }, false);
		harness_.handle().WithBorrowedModel([&](const mjModel *m, const mjData *d) {
			EXPECT_DOUBLE_EQ(std::any_cast<ScalarStamped>(stream->GroundTruth(m, d)).value, 123.5 / sensor.cutoff);
		});
	});
}

TEST_F(TrainEnvFixture, UnsetUpdateRatePublishesEveryStep)
{
	auto *stream = NativeStream("vel_joint2");
	ASSERT_NE(stream, nullptr);
	EXPECT_EQ(stream->config().update_rate, 0.0);
	auto sub = Subscribe<ScalarStamped>(TopicOf("vel_joint2"), 10, [](MessageConstPtr<ScalarStamped>) {});
	wait_for_subscription_discovery();
	const auto before = stream->value_publish_count();
	core().Step(20);
	EXPECT_EQ(stream->value_publish_count() - before, 20u);
}

class RateFixture : public SensorsFixture
{
protected:
	void SetUp() override { setup(false); }
	Params ExtraParams() const override
	{
		return { { "MujocoPlugins.mujoco_ros_sensors.vel_joint2.update_rate", rclcpp::ParameterValue(RATE_HZ) },
			      { "sim_time_rewind", rclcpp::ParameterValue(true) } };
	}
};

// Python reads BuildValue every step regardless of rate (covered by the Python launch test).
TEST_F(RateFixture, UpdateRateLimitsRosPublishCadence)
{
	auto *stream = NativeStream("vel_joint2");
	ASSERT_NE(stream, nullptr);
	EXPECT_DOUBLE_EQ(stream->config().update_rate, RATE_HZ);
	auto sub = Subscribe<ScalarStamped>(TopicOf("vel_joint2"), 10, [](MessageConstPtr<ScalarStamped>) {});
	wait_for_subscription_discovery();

	const int steps         = static_cast<int>(std::ceil(1.0 / Timestep()));
	const auto before       = stream->value_publish_count();
	const double start_time = SimTime();
	core().Step(steps);
	const double elapsed = SimTime() - start_time;
	const auto published = stream->value_publish_count() - before;
	// One publish per period, plus the first step after the (possibly stale) last publish.
	EXPECT_NEAR(static_cast<double>(published), elapsed * RATE_HZ, 1.5) << "elapsed " << elapsed;
	EXPECT_LT(published, static_cast<uint64_t>(steps) / 2);
	EXPECT_GE(published, 1u);
}

TEST_F(RateFixture, UpdateRateResetsOnSimTimeRewind)
{
	auto *stream = NativeStream("vel_joint2");
	ASSERT_NE(stream, nullptr);
	auto sub = Subscribe<ScalarStamped>(TopicOf("vel_joint2"), 10, [](MessageConstPtr<ScalarStamped>) {});
	wait_for_subscription_discovery();
	core().Step(5);
	// Move far ahead so the period is long over, then rewind: only the rewind rule can allow the next publish.
	harness_.handle().ApplyDataEdits([](mjModel *, mjData *d) { d->time += 100.0; });
	core().Step(1);
	const auto after_forward = stream->value_publish_count();
	harness_.handle().ApplyDataEdits([](mjModel *, mjData *d) { d->time = 0.0; });
	core().Step(1);
	EXPECT_EQ(stream->value_publish_count(), after_forward + 1);
	core().Step(1);
	EXPECT_EQ(stream->value_publish_count(), after_forward + 1)
	    << "rate limit must apply again after the rewind publish";
}

int main(int argc, char **argv)
{
	rclcpp::init(argc, argv);
	::testing::InitGoogleTest(&argc, argv);
	const int ret = RUN_ALL_TESTS();
	rclcpp::shutdown();
	return ret;
}
