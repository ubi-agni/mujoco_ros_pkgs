#pragma once

#include <mujoco_ros/middleware/detail/i_control_backend.hpp>
#include <mujoco_ros/middleware/i_config_source.hpp>
#include <mujoco_ros/middleware/i_time_publisher.hpp>

#include <functional>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace mujoco_ros::middleware::test_support {

class FakeConfigSource : public IConfigSource
{
public:
	std::optional<bool> GetBool(const std::string &) const override { return std::nullopt; }
	std::optional<int> GetInt(const std::string &) const override { return std::nullopt; }
	std::optional<double> GetDouble(const std::string &) const override { return std::nullopt; }
	std::optional<std::string> GetString(const std::string &) const override { return std::nullopt; }
	std::optional<std::vector<std::string>> GetStringList(const std::string &) const override { return std::nullopt; }
};

class FakeTimePublisher : public ITimePublisher
{
public:
	void PublishSimTime(mjtNum sim_time) override
	{
		last = sim_time;
		++count;
	}
	mjtNum last = -1.0;
	int count   = 0;
};

class FakeControlBackend : public IControlBackend
{
public:
	void ControlWithPhysicsLock(const std::function<void()> &func) override { func(); }
	std::uint64_t ControlAdmissionEpoch() const override { return admission_epoch; }
	SimulationControlSnapshot ControlSnapshot() const override
	{
		SimulationControlSnapshot snapshot;
		snapshot.model_lifecycle = lifecycle;
		snapshot.running         = running;
		return snapshot;
	}
	mjOption *ControlModelOption() override { return has_model ? &option : nullptr; }
	bool ControlHasModel() const override { return has_model; }
	void ControlNotifySettingsChanged() override { ++settings_changed; }
	bool ControlVerifyAdminHash(const std::string &hash) override { return hash == admin_hash; }
	void ControlSetPaused(bool paused, bool) override { running = !paused; }
	void ControlSetAdminHash(const std::string &hash) override { admin_hash = hash; }
	std::string ControlAdminHash() const override { return admin_hash; }
	bool ControlEvalMode() const override { return eval_mode; }
	bool ControlOnPhysicsThread() const override { return false; }
	bool ControlWaitPhysicsQuiescent() override { return true; }
	bool ControlAdmitManualSteps(int num_steps, ManualStepToken *) override
	{
		admitted_steps += num_steps;
		return admit_steps;
	}
	ManualStepSnapshot ControlManualStepSnapshot(ManualStepToken) const override { return {}; }
	ManualStepSnapshot ControlWaitManualStepUpdate(ManualStepToken, int) const override { return {}; }
	bool ControlCancelManualSteps(ManualStepToken) override { return false; }
	void ControlAcknowledgeManualStep(ManualStepToken) override {}
	void ControlRequestReset() override
	{
		if (reject_reset_reload) {
			throw std::logic_error("Reset is not supported by this host");
		}
		++reset_requests;
	}
	void ControlRequestReload() override
	{
		if (reject_reset_reload) {
			throw std::logic_error("Reload is not supported by this host");
		}
		++reload_requests;
	}
	void ControlRequestReloadWorld() override
	{
		if (reject_reset_reload) {
			throw std::logic_error("Reload world is not supported by this host");
		}
		++reload_world_requests;
	}
	void ControlRequestShutdown() override { ++shutdown_calls; }
	int ControlOperationalStatus() override { return 0; }
	std::size_t ControlMaxModelStringLength() const override { return 10; }
	void ControlQueueModelStringLoad(const std::string &) override {}
	bool ControlLoadResult(char *, int) override { return true; }
	void ControlCopyBackToSpec() override { ++copy_back_calls; }
	void ControlLogDebug(const std::string &) override {}
	void ControlLogWarn(const std::string &) override {}
	void ControlLogError(const std::string &message) override { errors.push_back(message); }

	ModelLifecyclePhase lifecycle = ModelLifecyclePhase::kOperational;
	bool has_model                = true;
	bool running                  = true;
	std::uint64_t admission_epoch = 0;
	int settings_changed          = 0;
	std::string admin_hash        = "secret";
	bool eval_mode                = false;
	bool admit_steps              = false;
	int admitted_steps            = 0;
	int reset_requests            = 0;
	int reload_requests           = 0;
	int reload_world_requests     = 0;
	int shutdown_calls            = 0;
	int copy_back_calls           = 0;
	// Throws std::logic_error from reset/reload, as the Studio host does.
	bool reject_reset_reload = false;
	std::vector<std::string> errors;
	mjOption option;
};

} // namespace mujoco_ros::middleware::test_support
