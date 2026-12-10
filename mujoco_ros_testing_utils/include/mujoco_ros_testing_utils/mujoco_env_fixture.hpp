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

#include <mujoco_ros_testing_utils/ros_client_test_helpers.hpp>

#include <mujoco_ros/mujoco_env.hpp>

using namespace mujoco_ros;
namespace mju = ::mujoco::sample_util;

class MujocoEnvTestWrapper : public MujocoEnv
{
public:
#if MJR_ROS_VERSION == ROS_1
	MujocoEnvTestWrapper(const std::string &admin_hash = std::string(), ros::NodeHandle *test_nh = nullptr)
	    : MujocoEnv(admin_hash), construction_complete_(true)
	{
	}
	MujocoEnvTestWrapper(ros::NodeHandle * /*test_nh*/) : MujocoEnvTestWrapper("") {}
#else // MJR_ROS_VERSION == ROS_2
	MujocoEnvTestWrapper(const std::string &admin_hash = std::string(), testing::TestNodeHandle *test_nh = nullptr)
	    : MujocoEnv(std::make_shared<rclcpp::executors::SingleThreadedExecutor>(), admin_hash, false)
	    , test_nh_(test_nh)
	    , construction_complete_(false)
	{
		GetExecutorPtr()->add_node(this->get_node_base_interface());

		try {
			test_nh_->setNode(this);
			Configure();
			executor_thread_handle_ = std::thread([this]() {
				while (!shutdown_called_.load()) {
					GetExecutorPtr()->spin_once(std::chrono::milliseconds(10));
				}
			});
			construction_complete_  = true;
		} catch (...) {
			MJR_ERROR("Exception thrown during MujocoEnvTestWrapper construction! Cleaning up executor...");
			// Stop executor and join thread BEFORE removing node to avoid races.
			// Must set shutdown_called_ first: the executor thread's poll loop only
			// exits on that flag, not on cancel() alone. executor_thread_handle_ is
			// only joinable here if the thread was created above before the throw.
			shutdown_called_.store(true);
			GetExecutorPtr()->cancel();
			if (executor_thread_handle_.joinable()) {
				executor_thread_handle_.join();
			}
			GetExecutorPtr()->remove_node(this->get_node_base_interface());
			throw;
		}
	}
	MujocoEnvTestWrapper(testing::TestNodeHandle *test_nh) : MujocoEnvTestWrapper("", test_nh) {}

	~MujocoEnvTestWrapper() override
	{
		try {
			// Only perform cleanup if construction completed successfully
			// If construction failed, base class destructor will handle cleanup
			if (construction_complete_) {
				shutdown();
				if (test_nh_ != nullptr) {
					test_nh_->clearNode();
				}
			}
		} catch (const std::exception &e) {
			MJR_ERROR_STREAM("Exception during shutdown in destructor: " << e.what());
		} catch (...) {
			MJR_ERROR("Unknown exception during shutdown in destructor");
		}
	}

	testing::TestNodeHandle *test_nh_{ nullptr };
#endif
	std::atomic_bool shutdown_called_{ false };
	std::atomic_bool construction_complete_{ false };
	mjModel *getModelPtr() { return model_.get(); }
	mjData *getDataPtr() { return data_.get(); }
	MujocoEnvMutex *getMutexPtr() { return &physics_thread_mutex_; }

#if MJR_ROS_VERSION == ROS_1
	dynamic_reconfigure::Server<mujoco_ros::SimParamsConfig> *GetParamServer() { return ros_api_->GetParamServerPtr(); }
#else // MJR_ROS_VERSION == ROS_2
	void *GetParamServer() { return nullptr; }
#endif

	int getPendingSteps() { return num_steps_until_exit_; }

	void setEvalMode(bool eval_mode) { settings_.eval_mode = eval_mode; }
	void setAdminHash(const std::string &hash) { mju::strcpy_arr(settings_.admin_hash, hash.c_str()); }

	std::string getFilename()
	{
		std::lock_guard<MujocoEnvMutex> lock(physics_thread_mutex_);
		return std::string(filename_);
	}
	int isPhysicsRunning() { return is_physics_running_; }
	int isEventRunning() { return is_event_running_; }
	int isRenderingRunning() { return is_rendering_running_; }

	CameraPublicationTransport *getCameraPublicationTransport() { return &camera_publication_transport_; }

	template <typename Plugin, typename Func>
	decltype(auto) WithBackendPlugin(const std::string &name, const std::string &type, Func &&func)
	{
		return WithPluginAccess([&](const ScopedPluginAccess &access) -> decltype(auto) {
			auto *plugin = static_cast<Plugin *>(access.Adapter(name, type)->BackendObject());
			if (plugin == nullptr) {
				throw std::runtime_error("plugin backend object is missing");
			}
			return std::invoke(std::forward<Func>(func), plugin);
		});
	}

	int GetNumCBReadyPlugins() const { return static_cast<int>(middleware_core_->ReadyPluginCount()); }
	void NotifyGeomChange() { NotifyGeomChanged(0); }

	bool step(int num_steps = 1, bool blocking = true) { return MujocoEnv::Step(num_steps, blocking); }
	bool togglePaused(bool paused, const std::string &admin_hash = std::string(), bool blocking = false)
	{
		return TogglePaused(paused, admin_hash, blocking);
	}
	/// Pause and wait until physics finishes any in-flight free-run step.
	bool pauseBlocking(const std::string &admin_hash = std::string())
	{
		return TogglePaused(true, admin_hash, /*blocking=*/true);
	}
	bool isRunning() const { return GetControlSnapshot().running; }
	int pendingManualSteps() const { return GetControlSnapshot().pending_steps; }
	bool isResetRequested() const { return GetControlSnapshot().reset_requested; }
	bool isShutdownRequested() const { return GetControlSnapshot().shutdown_requested; }
	int loadRequest() const { return GetControlSnapshot().load_request; }
	void requestReset() { RequestReset(); }
	void requestShutdown() { RequestShutdown(); }
	void requestLoad(int load_request) { RequestLoad(load_request); }
	void SetReloadObserver(std::function<void(MujocoEnv::ReloadPhase)> observer)
	{
		reload_observer_ = std::move(observer);
	}
	int GetOperationalStatus() { return MujocoEnv::GetOperationalStatus(); }
	void StartPhysicsLoop() { MujocoEnv::StartPhysicsLoop(); }
	void StartEventLoop() { MujocoEnv::StartEventLoop(); }
	void WaitForPhysicsJoin() { MujocoEnv::WaitForPhysicsJoin(); }
	void WaitForEventsJoin() { MujocoEnv::WaitForEventsJoin(); }

	void load_queued_model()
	{
		requestLoad(2);
		float seconds = 0;
		while (GetOperationalStatus() != 0 && seconds < 2) { // wait for model to be loaded or timeout
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
			seconds += 0.001;
		}
		EXPECT_LT(seconds, 2) << "Model could not be loaded in time, ran into 2 second timeout!";
	}

	void load_filename(const std::string &filename)
	{
		mju::strcpy_arr(queued_filename_, filename.c_str());
		load_queued_model();
	}

	void shutdown()
	{
		// Guard against multiple shutdown calls (prevent double-shutdown races)
		bool expected = false;
		if (!shutdown_called_.compare_exchange_strong(expected, true)) {
			return; // Already shutting down or already shut down
		}

		// Only clean up physics threads if construction completed successfully
		if (construction_complete_) {
			requestShutdown();
			MujocoEnv::WaitForPhysicsJoin();
			MujocoEnv::WaitForEventsJoin();
			middleware_core_->QuiescePlugins();
			// Drain camera/consumer aliases, then join RenderCore before the ROS executor
			// goes away. Leaving the render thread alive across executor cancel has wedged
			// the next Configure under GLFW+OSMESA (CI mujoco_env_test timeout).
			QuiesceRenderCoreForTeardown();
		}

#if MJR_ROS_VERSION == ROS_2
		// Stop the executor before TF members are destroyed (natural ~MujocoEnv order
		// destroys executor_ before tf_*). Do not eagerly reset TF here — that path
		// regressed ROS1/DISABLE cells while the original hang was executor-vs-TF and
		// RenderCore lifetime, not manual tf_*.reset().
		if (GetExecutorPtr() != nullptr) {
			GetExecutorPtr()->cancel();
		}
		if (executor_thread_handle_.joinable()) {
			executor_thread_handle_.join();
		}
		if (construction_complete_ && GetExecutorPtr() != nullptr) {
			GetExecutorPtr()->remove_node(this->get_node_base_interface());
		}
#endif
	}

	std::string GetHandleNamespace()
	{
#if MJR_ROS_VERSION == ROS_1
		return nh_->getNamespace();
#else // MJR_ROS_VERSION == ROS_2
		return std::string(get_namespace()) + std::string(get_name());
#endif
	}

	void StartWithXML(const std::string &xml_path, bool wait = true, float timeout_secs = 2.)
	{
		mju::strcpy_arr(queued_filename_, xml_path.c_str());
		uint load_count_before;
		{
			std::lock_guard<MujocoEnvMutex> lock(physics_thread_mutex_);
			load_count_before = sim_state_.load_count;
		}
		requestLoad(2);
		MujocoEnv::StartPhysicsLoop();
		MujocoEnv::StartEventLoop();

		if (not wait)
			return;

		// Wait for model to be loaded
		float seconds = 0;
		while (seconds < timeout_secs) {
			if (GetOperationalStatus() == 0) {
				std::lock_guard<MujocoEnvMutex> lock(physics_thread_mutex_);
				const bool load_count_increased = sim_state_.load_count > load_count_before;
				if (load_count_increased && sim_state_.model_valid && std::string(filename_) == xml_path) {
					break;
				}
			}
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
			seconds += 0.001;
		}
	}

#if MJR_ROS_VERSION == ROS_2
	std::thread executor_thread_handle_;
#endif

protected:
	void OnReloadPhase(MujocoEnv::ReloadPhase phase) override
	{
		if (reload_observer_) {
			reload_observer_(phase);
		}
	}

private:
	std::function<void(MujocoEnv::ReloadPhase)> reload_observer_;
};

class BaseEnvFixture : public ::testing::Test
{
protected:
	std::unique_ptr<testing::TestNodeHandle> nh;
	std::unique_ptr<MujocoEnvTestWrapper> env_ptr = nullptr;

	void SetUp() override
	{
		nh = std::make_unique<testing::TestNodeHandle>("~");
		nh->setParam("unpause", true);
		nh->setParam("no_render", true);
		nh->setParam("headless", true);
		nh->setParam("render_offscreen", true);
		// ROS 2 constructs the server node with use_sim_time false. Setting it true here
		// toggles rclcpp's TimeSource on the spinning executor and deadlocks.
#if MJR_ROS_VERSION == ROS_1
		nh->setParam("use_sim_time", true);
#endif
	}

	void TearDown() override
	{
		if (env_ptr != nullptr) {
			env_ptr->shutdown();
			// Destroy before the next test constructs a new env. unique_ptr
			// assignment constructs the new object first, so skipping reset()
			// leaves two MujocoEnvs (GLFW offscreen + ROS nodes) alive together.
			env_ptr.reset();
		}
#if MJR_ROS_VERSION == ROS_1
		// clean up all parameters
		ros::param::del(nh->getNamespace());
#else // MJR_ROS_VERSION == ROS_2
		nh->clearNode(); // Clear node reference
#endif
	}
};

class PendulumEnvFixture : public ::testing::Test
{
protected:
	std::unique_ptr<testing::TestNodeHandle> nh;
	std::unique_ptr<MujocoEnvTestWrapper> env_ptr = nullptr;

	void SetUp() override
	{
		nh = std::make_unique<testing::TestNodeHandle>("~");
		nh->setParam("unpause", false);
		nh->setParam("no_render", true);
#if MJR_ROS_VERSION == ROS_1
		nh->setParam("use_sim_time", true);
#endif
		nh->setParam("sim_steps", -1);

		env_ptr = std::make_unique<MujocoEnvTestWrapper>("", nh.get());

		std::string xml_path = testing::get_test_model_path("pendulum_world.xml");
		env_ptr->StartWithXML(xml_path);

		float seconds = 0;
		while (env_ptr->GetOperationalStatus() != 0 && seconds < 2) { // wait for model to be loaded or timeout
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
			seconds += 0.001;
		}
		ASSERT_EQ(env_ptr->getFilename(), xml_path) << "Model was not loaded correctly!";

		// Make sure forward has been run at least once
		{
			std::lock_guard<MujocoEnvMutex> lock(*env_ptr->getMutexPtr());
			mj_forward(env_ptr->getModelPtr(), env_ptr->getDataPtr());
		}
	}

	void TearDown() override
	{
		if (env_ptr != nullptr) {
			env_ptr->shutdown();
			env_ptr.reset();
		}
#if MJR_ROS_VERSION == ROS_1
		// clean up all parameters
		ros::param::del(nh->getNamespace());
#else // MJR_ROS_VERSION == ROS_2
		nh->clearNode(); // Clear node reference
#endif
	}
};

class EqualityEnvFixture : public ::testing::Test
{
protected:
	std::shared_ptr<testing::TestNodeHandle> nh;
	std::unique_ptr<MujocoEnvTestWrapper> env_ptr;
	mjModel *m;
	mjData *d;

	void SetUp() override
	{
		nh = std::make_shared<testing::TestNodeHandle>("~");
		nh->setParam("unpause", false);
		nh->setParam("no_render", true);
#if MJR_ROS_VERSION == ROS_1
		nh->setParam("use_sim_time", true);
#endif
		nh->setParam("sim_steps", -1);

		// verify expected parameter array sizes
		EXPECT_EQ(mjNEQDATA, 12) << "This version expects the maximum equality constraint parameters to be 12";
		EXPECT_EQ(mjNIMP, 5) << "This version expects the number of solimp parameters to be 5";
		EXPECT_EQ(mjNREF, 2) << "This version expects the number of solref parameters to be 2";

		// verify enum consistency
		EXPECT_EQ(mjEQ_CONNECT, EqualityConstraintType::CONNECT) << "Mismatch between connect constraint types";
		EXPECT_EQ(mjEQ_WELD, EqualityConstraintType::WELD) << "Mismatch between weld constraint types";
		EXPECT_EQ(mjEQ_JOINT, EqualityConstraintType::JOINT) << "Mismatch between joint constraint types";
		EXPECT_EQ(mjEQ_TENDON, EqualityConstraintType::TENDON) << "Mismatch between tendon constraint types";

		env_ptr = std::make_unique<MujocoEnvTestWrapper>("", nh.get());

		std::string xml_path = testing::get_test_model_path("equality_world.xml");
		env_ptr->StartWithXML(xml_path);

		float seconds = 0;
		while (env_ptr->GetOperationalStatus() != 0 && seconds < 2) { // wait for model to be loaded or timeout
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
			seconds += 0.001;
		}
		EXPECT_EQ(env_ptr->getFilename(), xml_path) << "Model was not loaded correctly!";
		m = env_ptr->getModelPtr();
		d = env_ptr->getDataPtr();

		EXPECT_FALSE(env_ptr->GetControlSnapshot().running) << "Simulation should be paused!";
		EXPECT_NEAR(d->time, 0, 1e-6) << "Simulation time should be 0.0!";
		EXPECT_TRUE(testing::wait_for_service(env_ptr->GetHandleNamespace() + "/set_eq_constraint_parameters"))
		    << "Set eq constraints service should be available!";
	}

	void TearDown() override
	{
		if (env_ptr != nullptr) {
			env_ptr->shutdown();
			env_ptr.reset();
		}
	}
};
