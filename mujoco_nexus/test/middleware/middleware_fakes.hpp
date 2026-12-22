#pragma once

#include <mujoco_nexus/middleware/detail/i_control_backend.hpp>
#include <mujoco_nexus/middleware/i_config_source.hpp>
#include <mujoco_nexus/middleware/i_time_publisher.hpp>

#include <cstdio>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace mujoco_nexus::middleware::test_support {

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
		snapshot.pending_steps   = pending_steps;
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
	bool ControlOnPhysicsThread() const override { return on_physics_thread; }
	bool ControlWaitPhysicsQuiescent() override { return true; }
	bool ControlAdmitManualSteps(int num_steps, ManualStepToken *token) override
	{
		admitted_steps += num_steps;
		if (token != nullptr) {
			*token = 1;
		}
		return admit_steps;
	}
	ManualStepSnapshot ControlManualStepSnapshot(ManualStepToken) const override { return manual_step; }
	ManualStepSnapshot ControlWaitManualStepUpdate(ManualStepToken, int) const override { return manual_step; }
	bool ControlCancelManualSteps(ManualStepToken) override
	{
		++cancel_step_calls;
		manual_step = { ManualStepTerminalStatus::kCancelled, 0 };
		return true;
	}
	void ControlAcknowledgeManualStep(ManualStepToken) override { ++acknowledge_step_calls; }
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
	void ControlRequestReloadWorldFromPath(const std::string &world_path,
	                                       const std::optional<WorldPlacement> &placement) override
	{
		if (reject_reset_reload) {
			throw std::logic_error("Reload world is not supported by this host");
		}
		reload_world_path = world_path;
		reload_world_pose = placement;
	}
	void ControlRequestShutdown() override { ++shutdown_calls; }
	int ControlOperationalStatus() override { return operational_status; }
	HostLoadInfo ControlHostLoadInfo() const override { return host_load_info; }
	std::size_t ControlMaxModelStringLength() const override { return max_model_string_length; }
	void ControlQueueModelStringLoad(const std::string &model) override
	{
		if (throw_on_model_load) {
			throw std::runtime_error("A model load is already in flight");
		}
		++model_load_calls;
		last_model_load = model;
	}
	bool ControlLoadResult(char *error, int error_sz) override
	{
		if (error != nullptr && error_sz > 0) {
			std::snprintf(error, static_cast<std::size_t>(error_sz), "%s", load_error.c_str());
		}
		return load_ok;
	}
	void ControlCopyBackToSpec() override { ++copy_back_calls; }
	std::string ControlAttachFromString(const std::string &mjcf, const std::string &parent_name) override
	{
		return RecordAttach("string", mjcf, parent_name, nullptr);
	}
	std::string ControlAttachFromPath(const std::string &path, const std::string &parent_name) override
	{
		return RecordAttach("path", path, parent_name, nullptr);
	}
	std::string ControlAttachFromSpec(mjSpec *child, const std::string &parent_name) override
	{
		return RecordAttach("spec", "", parent_name, child);
	}
	void ControlDetachBody(const std::string &body_name) override
	{
		++detach_calls;
		last_detach_body = body_name;
		if (throw_on_attach_detach) {
			throw std::runtime_error("Detach failed");
		}
	}
	void ControlSetRealTimeFactor(double factor) override
	{
		if (reject_real_time_factor) {
			throw std::invalid_argument("Real-time factor rejected by the host");
		}
		real_time_factor = factor;
	}
	double ControlRealTimeFactor() const override { return real_time_factor; }
	void ControlReadModel(const std::function<void(const mjModel &, const mjData &)> &read) override
	{
		if (model == nullptr || data == nullptr) {
			throw std::logic_error("FakeControlBackend has no live model");
		}
		read(*model, *data);
	}
	void ControlApplyDataEdits(std::function<void(mjModel *, mjData *)> apply) override
	{
		if (model == nullptr || data == nullptr) {
			throw std::logic_error("FakeControlBackend has no live model");
		}
		apply(model, data);
	}
	void ControlApplyModelEdits(std::function<void(mjModel *, mjData *)> apply) override
	{
		if (model == nullptr || data == nullptr) {
			throw std::logic_error("FakeControlBackend has no live model");
		}
		apply(model, data);
	}
	void ControlEditSpec(const std::function<void(mjSpec &)> &) override
	{
		throw std::logic_error("FakeControlBackend has no live spec");
	}
	void ControlLogDebug(const std::string &) override {}
	void ControlLogWarn(const std::string &) override {}
	void ControlLogError(const std::string &message) override { errors.push_back(message); }

	ModelLifecyclePhase lifecycle = ModelLifecyclePhase::kOperational;
	bool has_model                = true;
	bool running                  = true;
	bool on_physics_thread        = false;
	mjModel *model                = nullptr;
	mjData *data                  = nullptr;
	std::uint64_t admission_epoch = 0;
	int settings_changed          = 0;
	std::string admin_hash        = "secret";
	bool eval_mode                = false;
	bool admit_steps              = false;
	int admitted_steps            = 0;
	int reset_requests            = 0;
	int reload_requests           = 0;
	int reload_world_requests     = 0;
	std::string reload_world_path;
	std::optional<mujoco_nexus::WorldPlacement> reload_world_pose;
	int shutdown_calls  = 0;
	int copy_back_calls = 0;
	// Manual steps: what the snapshot reports, and how often a client cancelled or collected it.
	int pending_steps = 0;
	ManualStepSnapshot manual_step;
	int cancel_step_calls      = 0;
	int acknowledge_step_calls = 0;
	// Model load by string or path.
	int operational_status              = 0;
	std::size_t max_model_string_length = 10;
	int model_load_calls                = 0;
	std::string last_model_load;
	bool load_ok = true;
	std::string load_error;
	bool throw_on_model_load = false;
	HostLoadInfo host_load_info;
	// Throws std::logic_error from reset/reload, as the Studio host does.
	bool reject_reset_reload = false;
	// Throws std::invalid_argument from the real-time factor setter, as the Studio host does for a bad factor.
	bool reject_real_time_factor = false;
	double real_time_factor      = 1.0;
	// Attach/Detach: last call is recorded; the root name is returned unless throw_on_attach_detach is set.
	std::string attach_result_name = "sphere";
	bool throw_on_attach_detach    = false;
	int attach_calls               = 0;
	int detach_calls               = 0;
	std::string last_attach_kind; // "string", "path" or "spec"
	std::string last_attach_payload;
	std::string last_attach_parent;
	mjSpec *last_attach_spec = nullptr;
	std::string last_detach_body;
	std::vector<std::string> errors;
	mjOption option;

private:
	std::string RecordAttach(const std::string &kind, const std::string &payload, const std::string &parent,
	                         mjSpec *spec)
	{
		++attach_calls;
		last_attach_kind    = kind;
		last_attach_payload = payload;
		last_attach_parent  = parent;
		last_attach_spec    = spec;
		if (throw_on_attach_detach) {
			throw std::runtime_error("Attach failed");
		}
		return attach_result_name;
	}
};

} // namespace mujoco_nexus::middleware::test_support
