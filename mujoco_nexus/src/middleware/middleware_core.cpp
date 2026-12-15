#include <mujoco_nexus/middleware/middleware_core.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <tuple>
#include <optional>
#include <exception>
#include <functional>
#include <stdexcept>
#include <thread>

namespace mujoco_nexus::middleware {

namespace {

constexpr const char *kLoadingWindowMessage = "Runtime Options unavailable during Loading Window";

template <typename Array>
bool AllFinite(const Array &values)
{
	return std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); });
}

double QuatNorm(const std::array<double, 4> &q)
{
	return std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
}

const char *DofFieldName(ModelEditField field)
{
	return field == ModelEditField::kDofDamping      ? "damping" :
	       field == ModelEditField::kDofFrictionloss ? "frictionloss" :
	                                                   "field";
}

/// Empty string when valid, otherwise the first offender. Reads only; the batch is all-or-nothing.
std::string ValidateModelEditBatch(const mjModel &model, const ModelEditBatch &batch)
{
	for (const auto &e : batch.joint_edits) {
		if (EntityKindOf(e.field) != ModelEditEntityKind::kJoint) {
			return "joint '" + e.joint + "' given an actuator field";
		}
		if (!FindJointDofSpan(model, e.joint)) {
			return "unknown joint '" + e.joint + "'";
		}
		if (!IsValidDofValue(e.value)) {
			return "joint '" + e.joint + "' needs a finite, non-negative value";
		}
	}
	for (const auto &e : batch.actuator_edits) {
		if (EntityKindOf(e.field) != ModelEditEntityKind::kActuator) {
			return "actuator '" + e.actuator + "' given a joint field";
		}
		if (mj_name2id(&model, mjOBJ_ACTUATOR, e.actuator.c_str()) < 0) {
			return "unknown actuator '" + e.actuator + "'";
		}
		const std::string who        = "actuator '" + e.actuator + "'";
		const std::size_t max_values = e.field == ModelEditField::kActuatorGainprm ? mjNGAIN :
		                               e.field == ModelEditField::kActuatorBiasprm ? mjNBIAS :
		                                                                             1;
		if (e.values.empty() || e.values.size() > max_values) {
			return who + " needs 1.." + std::to_string(max_values) + " values for this field";
		}
		for (double v : e.values) {
			if (!std::isfinite(v)) {
				return who + " has a non-finite value";
			}
		}
		const double v = e.values.front();
		// Only types that need no extra compiled state (PID/DCMOTOR act state, SO3 transmission, MUSCLE lengthrange,
		// USER callbacks) can be switched at runtime.
		if (e.field == ModelEditField::kActuatorGaintype && v != mjGAIN_FIXED && v != mjGAIN_AFFINE) {
			return who + " gaintype " + std::to_string(v) + " not allowed at runtime (only FIXED or AFFINE)";
		}
		if (e.field == ModelEditField::kActuatorBiastype && v != mjBIAS_NONE && v != mjBIAS_AFFINE) {
			return who + " biastype " + std::to_string(v) + " not allowed at runtime (only NONE or AFFINE)";
		}
		if (e.field == ModelEditField::kActuatorCtrllimited && v != 0.0 && v != 1.0) {
			return who + " ctrllimited must be 0 or 1";
		}
		if (e.field == ModelEditField::kActuatorCtrllimited && v == 1.0) {
			const int act = mj_name2id(&model, mjOBJ_ACTUATOR, e.actuator.c_str());
			if (!(model.actuator_ctrlrange[2 * act] < model.actuator_ctrlrange[2 * act + 1])) {
				return who + " has no valid ctrlrange (lo < hi); enabling ctrllimited would clamp ctrl";
			}
		}
	}
	for (const auto &e : batch.body_edits) {
		const std::string who = "body '" + e.body + "'";
		const int body        = mj_name2id(&model, mjOBJ_BODY, e.body.c_str());
		// Body 0 is the world: it has no inertia of its own.
		if (body < 1) {
			return "unknown body '" + e.body + "'";
		}
		if (!e.mass && !e.com && !e.inertia && !e.inertia_quat) {
			return who + " edit sets no field";
		}
		if (e.mass && (!std::isfinite(*e.mass) || *e.mass <= 0.0)) {
			return who + " mass must be finite and positive";
		}
		if (e.com && !AllFinite(*e.com)) {
			return who + " com must be finite";
		}
		if (e.inertia && !(AllFinite(*e.inertia) &&
		                   std::all_of(e.inertia->begin(), e.inertia->end(), [](double v) { return v > 0.0; }))) {
			return who + " principal inertia must be finite and positive";
		}
		if (e.inertia) {
			// The compiler's physical-inertia check, with its mjMINVAL slack; runtime writes must not be weaker.
			const double a = (*e.inertia)[0], b = (*e.inertia)[1], c = (*e.inertia)[2];
			const double slack = 1.0 - mjMINVAL;
			if (a + b < c * slack || a + c < b * slack || b + c < a * slack) {
				return who + " principal inertia violates A + B >= C";
			}
		}
		if (e.inertia_quat && !(AllFinite(*e.inertia_quat) && QuatNorm(*e.inertia_quat) > 0.0)) {
			return who + " inertia quaternion must be finite and non-zero";
		}
		// mj_setConst aborts the process when the inertial frame of a simple body changes.
		if (model.body_simple[body] != 0 && (e.com || e.inertia_quat)) {
			return who + " is compiled as simple; its inertial frame (com/inertia quat) cannot be changed at runtime "
			             "(declare it with simple=\"false\" to allow this)";
		}
	}
	for (const auto &e : batch.geom_edits) {
		if (mj_name2id(&model, mjOBJ_GEOM, e.geom.c_str()) < 0) {
			return "unknown geom '" + e.geom + "'";
		}
		if (!e.friction) {
			return "geom '" + e.geom + "' edit sets no field";
		}
		if (!AllFinite(*e.friction) ||
		    std::any_of(e.friction->begin(), e.friction->end(), [](double v) { return v < 0.0; })) {
			return "geom '" + e.geom + "' friction must be finite and non-negative";
		}
	}
	return {};
}

/// Writes a validated batch and refreshes derived constants. Returns the number of edits written.
std::size_t WriteModelEditBatch(mjModel &model, mjData &data, const ModelEditBatch &batch)
{
	for (const auto &e : batch.joint_edits) {
		WriteDofSpan(model, e.field, *FindJointDofSpan(model, e.joint), e.value);
	}
	for (const auto &e : batch.actuator_edits) {
		const int act  = mj_name2id(&model, mjOBJ_ACTUATOR, e.actuator.c_str());
		const double v = e.values.front();
		switch (e.field) {
			case ModelEditField::kActuatorGaintype:
				model.actuator_gaintype[act] = static_cast<int>(v);
				break;
			case ModelEditField::kActuatorBiastype:
				model.actuator_biastype[act] = static_cast<int>(v);
				break;
			case ModelEditField::kActuatorCtrllimited:
				model.actuator_ctrllimited[act] = static_cast<mjtByte>(v);
				break;
			case ModelEditField::kActuatorGainprm:
				std::copy(e.values.begin(), e.values.end(), model.actuator_gainprm + act * mjNGAIN);
				break;
			case ModelEditField::kActuatorBiasprm:
				std::copy(e.values.begin(), e.values.end(), model.actuator_biasprm + act * mjNBIAS);
				break;
			default:
				break;
		}
	}
	for (const auto &e : batch.body_edits) {
		const int b = mj_name2id(&model, mjOBJ_BODY, e.body.c_str());
		if (e.mass) {
			model.body_mass[b] = *e.mass;
		}
		if (e.com) {
			std::copy(e.com->begin(), e.com->end(), model.body_ipos + 3 * b);
		}
		if (e.inertia) {
			std::copy(e.inertia->begin(), e.inertia->end(), model.body_inertia + 3 * b);
		}
		if (e.inertia_quat) {
			const double n = QuatNorm(*e.inertia_quat);
			for (int i = 0; i < 4; ++i) {
				model.body_iquat[4 * b + i] = (*e.inertia_quat)[i] / n;
			}
		}
	}
	for (const auto &e : batch.geom_edits) {
		const int g = mj_name2id(&model, mjOBJ_GEOM, e.geom.c_str());
		std::copy(e.friction->begin(), e.friction->end(), model.geom_friction + 3 * g);
	}
	const std::size_t edit_count =
	    batch.joint_edits.size() + batch.actuator_edits.size() + batch.body_edits.size() + batch.geom_edits.size();
	// Friction is not an input of any derived constant.
	if (batch.geom_edits.size() == edit_count) {
		return edit_count;
	}
	// mj_setConst resets data.qpos to qpos0 and nests its own mark/freeStack, so back qpos up off the arena and
	// restore it; running on the live data also wakes sleeping trees.
	std::vector<mjtNum> qpos(static_cast<std::size_t>(model.nq));
	mju_copy(qpos.data(), data.qpos, model.nq);
	mj_setConst(&model, &data);
	mju_copy(data.qpos, qpos.data(), model.nq);
	return edit_count;
}

} // namespace

MiddlewareCore::MiddlewareCore(IConfigSource &config_source, ITimePublisher &time_publisher)
    : config_source_(&config_source), time_publisher_(&time_publisher)
{
}

MiddlewareCore::MiddlewareCore(IConfigSource &config_source, ITimePublisher &time_publisher,
                               IControlBackend &control_backend)
    : config_source_(&config_source), time_publisher_(&time_publisher), control_backend_(&control_backend)
{
}

MiddlewareCore::MiddlewareCore(IControlBackend &control_backend) : control_backend_(&control_backend) {}

MiddlewareCore::~MiddlewareCore()
{
	InvalidatePluginHandles();
}

ModelEditBatchId MiddlewareCore::SubmitModelEditBatch(const ModelEditBatch &batch)
{
	// The field is a ModelEditField for joints/actuators; for bodies it is the BodyInertialEdit member index
	// (mass, com, inertia, inertia_quat) and for geoms 0.
	using Key          = std::tuple<ModelEditEntityKind, std::string, int>;
	const auto keys_of = [](const ModelEditBatch &b) {
		std::vector<Key> keys;
		for (const auto &e : b.joint_edits) {
			keys.emplace_back(ModelEditEntityKind::kJoint, e.joint, static_cast<int>(e.field));
		}
		for (const auto &e : b.actuator_edits) {
			keys.emplace_back(ModelEditEntityKind::kActuator, e.actuator, static_cast<int>(e.field));
		}
		for (const auto &e : b.body_edits) {
			const bool present[] = { e.mass.has_value(), e.com.has_value(), e.inertia.has_value(),
				                      e.inertia_quat.has_value() };
			for (int field = 0; field < 4; ++field) {
				if (present[field]) {
					keys.emplace_back(ModelEditEntityKind::kBody, e.body, field);
				}
			}
		}
		for (const auto &e : b.geom_edits) {
			keys.emplace_back(ModelEditEntityKind::kGeom, e.geom, 0);
		}
		return keys;
	};
	const auto key_text = [](const Key &k) {
		static const char *const kKindNames[] = { "joint '", "actuator '", "body '", "geom '" };
		return std::string(kKindNames[static_cast<int>(std::get<0>(k))]) + std::get<1>(k) + "' field " +
		       std::to_string(std::get<2>(k));
	};

	const auto keys = keys_of(batch);
	std::string reject;
	if (keys.empty()) {
		reject = "model edit batch is empty";
	}
	for (std::size_t i = 0; reject.empty() && i < keys.size(); ++i) {
		for (std::size_t j = 0; j < i; ++j) {
			if (keys[i] == keys[j]) {
				reject = "model edit batch repeats " + key_text(keys[i]);
				break;
			}
		}
	}

	std::lock_guard<std::mutex> lock(model_edit_mutex_);
	const ModelEditBatchId id = next_model_edit_id_++;
	// A claimed key has exactly one writer; a batch on it would be a silent second one.
	for (const auto &claim : dof_claims_) {
		if (!reject.empty()) {
			break;
		}
		const Key claimed{ ModelEditEntityKind::kJoint, claim.joint, static_cast<int>(claim.field) };
		if (std::find(keys.begin(), keys.end(), claimed) != keys.end()) {
			reject = key_text(claimed) + " is claimed by a plugin";
		}
	}
	for (const auto &pending : pending_model_edits_) {
		if (!reject.empty()) {
			break;
		}
		for (const auto &pending_key : keys_of(pending.batch)) {
			if (std::find(keys.begin(), keys.end(), pending_key) != keys.end()) {
				reject = key_text(pending_key) + " already has a pending model edit";
				break;
			}
		}
	}
	if (!reject.empty()) {
		model_edit_status_[id] = ModelEditBatchResult{ false, reject, keys.size() };
		return id;
	}
	model_edit_status_[id] = std::nullopt;
	pending_model_edits_.push_back({ id, batch });
	return id;
}

std::optional<ModelEditBatchResult> MiddlewareCore::PollModelEditBatch(ModelEditBatchId id)
{
	std::lock_guard<std::mutex> lock(model_edit_mutex_);
	auto it = model_edit_status_.find(id);
	if (it == model_edit_status_.end()) {
		throw std::invalid_argument("unknown model edit batch id " + std::to_string(id));
	}
	if (!it->second.has_value()) {
		return std::nullopt;
	}
	auto result = std::move(*it->second);
	model_edit_status_.erase(it);
	return result;
}

std::vector<CompletedModelEditBatch> MiddlewareCore::ApplyPendingModelEdits(mjModel &model, mjData &data)
{
	std::vector<CompletedModelEditBatch> completed;
	// Batches stay queued (and keep their overlap keys) until completed, so a concurrent submit still sees them.
	std::vector<PendingModelEdit> work;
	{
		std::lock_guard<std::mutex> lock(model_edit_mutex_);
		work = pending_model_edits_;
	}
	for (const auto &item : work) {
		ModelEditBatchResult result;
		result.reason = ValidateModelEditBatch(model, item.batch);
		result.ok     = result.reason.empty();
		if (result.ok) {
			result.edit_count = WriteModelEditBatch(model, data, item.batch);
		}
		std::lock_guard<std::mutex> lock(model_edit_mutex_);
		completed.push_back({ item.id, result });
		model_edit_status_[item.id] = std::move(result);
		pending_model_edits_.erase(std::remove_if(pending_model_edits_.begin(), pending_model_edits_.end(),
		                                          [&](const PendingModelEdit &p) { return p.id == item.id; }),
		                           pending_model_edits_.end());
	}
	return completed;
}

void MiddlewareCore::ClearPendingModelEdits(const std::string &reason)
{
	std::lock_guard<std::mutex> lock(model_edit_mutex_);
	for (const auto &pending : pending_model_edits_) {
		model_edit_status_[pending.id] = ModelEditBatchResult{ false, reason, 0 };
	}
	pending_model_edits_.clear();
}

void MiddlewareCore::OpenDofWriteWindow(mjModel &model, ModelGeneration generation, DofWriteWindowKind kind)
{
	if (kind == DofWriteWindowKind::kClosed) {
		throw std::invalid_argument("a DOF write window must be opened as Load or LastStage");
	}
	if (write_window_kind_ != DofWriteWindowKind::kClosed) {
		throw std::logic_error("a DOF write window is already open");
	}
	write_model_       = &model;
	write_generation_  = generation;
	write_window_kind_ = kind;
	write_thread_      = std::this_thread::get_id();
}

void MiddlewareCore::CloseDofWriteWindow()
{
	write_window_kind_ = DofWriteWindowKind::kClosed;
	write_model_       = nullptr;
	write_thread_      = std::thread::id();
}

DofParamHandle MiddlewareCore::ClaimDofParam(const std::string &joint, ModelEditField field)
{
	if (write_window_kind_ != DofWriteWindowKind::kLoad) {
		throw std::logic_error("DOF params can only be claimed from plugin Load");
	}
	if (write_thread_ != std::this_thread::get_id()) {
		throw std::logic_error("DOF params can only be claimed on the physics thread");
	}
	if (field != ModelEditField::kDofDamping && field != ModelEditField::kDofFrictionloss) {
		throw std::invalid_argument("only joint damping and frictionloss can be claimed");
	}
	const auto span = FindJointDofSpan(*write_model_, joint);
	if (!span) {
		throw std::invalid_argument("cannot claim DOF param of unknown joint '" + joint + "'");
	}

	std::lock_guard<std::mutex> lock(model_edit_mutex_);
	for (const auto &claim : dof_claims_) {
		if (claim.joint == joint && claim.field == field) {
			throw std::logic_error("joint '" + joint + "' " + DofFieldName(field) + " is already claimed");
		}
	}
	for (const auto &pending : pending_model_edits_) {
		for (const auto &edit : pending.batch.joint_edits) {
			if (edit.joint == joint && edit.field == field) {
				throw std::logic_error("joint '" + joint + "' " + DofFieldName(field) +
				                       " already has a pending model edit");
			}
		}
	}

	DofParamHandle handle;
	handle.generation_ = write_generation_;
	handle.field_      = field;
	handle.span_       = *span;
	handle.slot_       = static_cast<std::uint32_t>(dof_claims_.size());
	handle.claim_id_   = next_claim_id_++;
	dof_claims_.push_back({ joint, field, write_generation_, handle.claim_id_, write_model_, *span,
	                        ReadDofSpan(*write_model_, field, *span) });
	return handle;
}

void MiddlewareCore::SetDofParam(DofParamHandle handle, double value)
{
	// Hot path: no lock and no allocation unless it throws. Claims only change on the physics thread, like this.
	if (write_window_kind_ == DofWriteWindowKind::kClosed) {
		throw std::logic_error("DOF params can only be set in the Load or LastStage write window");
	}
	if (write_thread_ != std::this_thread::get_id()) {
		throw std::logic_error("DOF params can only be set on the physics thread");
	}
	if (handle.generation_ != write_generation_) {
		throw std::logic_error("DOF param handle belongs to another model generation");
	}
	if (handle.slot_ >= dof_claims_.size() || dof_claims_[handle.slot_].claim_id != handle.claim_id_ ||
	    dof_claims_[handle.slot_].model != write_model_) {
		throw std::logic_error("DOF param handle is not claimed");
	}
	if (!IsValidDofValue(value)) {
		throw std::invalid_argument("DOF param needs a finite, non-negative value");
	}
	// Same helper as the batch path. The next mj_step reads it: Load -> step 1, LastStage -> the following step.
	// Unlike a batch this does not mark the model edited: the plugin re-seeds it every Load/LastStage, and a copy-back
	// of a value rewritten at 1 kHz would bake it into the spec (and run on every recompile).
	WriteDofSpan(*write_model_, handle.field_, handle.span_, value);
}

void MiddlewareCore::ClearDofClaims()
{
	// Release puts claim-time values back, but only into the model the open write window holds. A closed window means
	// the host may already have freed the model (reload, recompile, shutdown): it is replaced and never touched.
	if (write_model_ != nullptr) {
		for (const auto &claim : dof_claims_) {
			if (claim.model == write_model_ && claim.generation == write_generation_) {
				RestoreDofSpan(*write_model_, claim.field, claim.span, claim.restore);
			}
		}
	}
	std::lock_guard<std::mutex> lock(model_edit_mutex_);
	dof_claims_.clear();
}

void MiddlewareCore::AttachPorts(IConfigSource &config_source, ITimePublisher &time_publisher)
{
	config_source_  = &config_source;
	time_publisher_ = &time_publisher;
}

IConfigSource &MiddlewareCore::config_source() const
{
	if (config_source_ == nullptr) {
		throw std::logic_error("MiddlewareCore: no config source attached");
	}
	return *config_source_;
}

ITimePublisher &MiddlewareCore::time_publisher() const
{
	if (time_publisher_ == nullptr) {
		throw std::logic_error("MiddlewareCore: no time publisher attached");
	}
	return *time_publisher_;
}

IControlBackend &MiddlewareCore::Backend() const
{
	if (control_backend_ == nullptr) {
		throw std::logic_error("MiddlewareCore: no control backend attached");
	}
	return *control_backend_;
}

SimulationControlSnapshot MiddlewareCore::GetControlSnapshot() const
{
	return Backend().ControlSnapshot();
}

SimulationInfo MiddlewareCore::GetSimulationInfo() const
{
	auto &backend       = Backend();
	const auto snapshot = backend.ControlSnapshot();
	const auto host     = backend.ControlHostLoadInfo();
	SimulationInfo info;
	info.model_path          = host.model_path;
	info.model_valid         = snapshot.model_lifecycle == ModelLifecyclePhase::kOperational;
	info.load_count          = host.load_count;
	info.loading_state       = backend.ControlOperationalStatus();
	info.loading_description = OperationalStatusDescription(info.loading_state);
	info.paused              = !snapshot.running;
	info.pending_sim_steps   = snapshot.pending_steps;
	info.rt_measured         = static_cast<float>(host.measured_real_time_factor);
	info.rt_setting          = static_cast<float>(backend.ControlRealTimeFactor());
	return info;
}

int MiddlewareCore::OperationalStatus() const
{
	return Backend().ControlOperationalStatus();
}

bool MiddlewareCore::VerifyAdminHash(const std::string &admin_hash) const
{
	return Backend().ControlVerifyAdminHash(admin_hash);
}

bool MiddlewareCore::TogglePaused(bool paused, const std::string &admin_hash, bool blocking)
{
	auto &backend = Backend();
	backend.ControlLogDebug("Trying to toggle pause");
	if (paused && !backend.ControlVerifyAdminHash(admin_hash)) {
		backend.ControlLogError("Unauthorized pause request detected. Ignoring request");
		return false;
	}
	backend.ControlSetPaused(paused, true);
	if (!blocking || !paused) {
		return true;
	}
	if (backend.ControlOnPhysicsThread()) {
		backend.ControlLogWarn("Cannot block for pause on the physics thread");
		return false;
	}
	if (!backend.ControlWaitPhysicsQuiescent()) {
		backend.ControlLogError("Timed out waiting for physics to acknowledge pause");
		return false;
	}
	return true;
}

void MiddlewareCore::SetPaused(bool paused, bool notify_settings_changed)
{
	Backend().ControlSetPaused(paused, notify_settings_changed);
}

void MiddlewareCore::SetAdminHash(const std::string &admin_hash)
{
	Backend().ControlSetAdminHash(admin_hash);
}

std::string MiddlewareCore::admin_hash() const
{
	return Backend().ControlAdminHash();
}

bool MiddlewareCore::eval_mode() const
{
	return Backend().ControlEvalMode();
}

bool MiddlewareCore::Step(int num_steps, bool blocking)
{
	auto &backend       = Backend();
	const auto snapshot = backend.ControlSnapshot();
	if (snapshot.shutdown_requested) {
		backend.ControlLogWarn("Step requested after shutdown has been requested. Ignoring step request.");
		return false;
	}
	if (!backend.ControlHasModel()) {
		backend.ControlLogError("No model loaded. Cannot step");
		return false;
	}
	if (snapshot.running) {
		backend.ControlLogWarn("Simulation is already running. Ignoring request");
		return false;
	}
	if (num_steps <= 0) {
		backend.ControlLogWarn("Number of steps must be positive. Ignoring request");
		return false;
	}
	if (blocking && backend.ControlOnPhysicsThread()) {
		backend.ControlLogWarn("Simulation is running in the same thread. Cannot block! Ignoring request");
		return false;
	}
	backend.ControlLogDebug("Handling request of stepping " + std::to_string(num_steps) + " steps");
	if (!RequestManualSteps(num_steps)) {
		return false;
	}
	if (blocking) {
		backend.ControlLogDebug("\t blocking until steps are done");
		while (backend.ControlSnapshot().pending_steps > 0) {
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
		}
	}
	return true;
}

bool MiddlewareCore::RequestManualSteps(int num_steps)
{
	return Backend().ControlAdmitManualSteps(num_steps, nullptr);
}

ManualStepRequest MiddlewareCore::RequestManualStepsWithToken(int num_steps)
{
	ManualStepToken token = 0;
	if (!Backend().ControlAdmitManualSteps(num_steps, &token)) {
		return ManualStepRequest{};
	}
	return ManualStepRequest{ true, token };
}

ManualStepSnapshot MiddlewareCore::GetManualStepSnapshot(ManualStepToken token) const
{
	return Backend().ControlManualStepSnapshot(token);
}

ManualStepSnapshot MiddlewareCore::WaitForManualStepUpdate(ManualStepToken token, int observed_pending_steps) const
{
	return Backend().ControlWaitManualStepUpdate(token, observed_pending_steps);
}

bool MiddlewareCore::CancelManualSteps(ManualStepToken token)
{
	return Backend().ControlCancelManualSteps(token);
}

void MiddlewareCore::AcknowledgeManualStep(ManualStepToken token)
{
	Backend().ControlAcknowledgeManualStep(token);
}

bool MiddlewareCore::RequestReset()
{
	auto &backend = Backend();
	try {
		backend.ControlRequestReset();
	} catch (const std::exception &e) {
		backend.ControlLogError(std::string("Reset request rejected: ") + e.what());
		return false;
	}
	return true;
}

bool MiddlewareCore::RequestReload()
{
	auto &backend = Backend();
	try {
		backend.ControlRequestReload();
	} catch (const std::exception &e) {
		backend.ControlLogError(std::string("Reload request rejected: ") + e.what());
		return false;
	}
	return true;
}

bool MiddlewareCore::RequestReloadWorld()
{
	auto &backend = Backend();
	try {
		backend.ControlRequestReloadWorld();
	} catch (const std::exception &e) {
		backend.ControlLogError(std::string("Reload world request rejected: ") + e.what());
		return false;
	}
	return true;
}

bool MiddlewareCore::RequestReloadWorldFromPath(const std::string &world_path,
                                                const std::optional<WorldPlacement> &placement)
{
	auto &backend = Backend();
	if (world_path.empty()) {
		if (placement.has_value()) {
			backend.ControlLogError("Reload world request rejected: a placement needs a world path to apply to");
			return false;
		}
		return RequestReloadWorld();
	}
	try {
		backend.ControlRequestReloadWorldFromPath(world_path, placement);
	} catch (const std::exception &e) {
		backend.ControlLogError(std::string("Reload world request rejected: ") + e.what());
		return false;
	}
	return true;
}

bool MiddlewareCore::RequestShutdown(const std::string &admin_hash)
{
	auto &backend = Backend();
	backend.ControlLogDebug("Trying to request shutdown");
	if (!backend.ControlVerifyAdminHash(admin_hash)) {
		backend.ControlLogError("Unauthorized shutdown request detected. Ignoring request");
		return false;
	}
	backend.ControlRequestShutdown();
	return true;
}

void MiddlewareCore::SetRealTimeFactor(double factor)
{
	Backend().ControlSetRealTimeFactor(factor);
}

double MiddlewareCore::RealTimeFactor() const
{
	return Backend().ControlRealTimeFactor();
}

void MiddlewareCore::Reset()
{
	auto &backend = Backend();
	backend.ControlLogDebug("Reset requested");
	backend.ControlRequestReset();
	while (backend.ControlOperationalStatus() > 0) {
		std::this_thread::sleep_for(std::chrono::milliseconds(5));
	}
}

bool MiddlewareCore::LoadModelFromString(const std::string &model, char *load_error, int error_sz)
{
	auto &backend = Backend();
	backend.ControlLogDebug("Loading model from string requested");
	if (model.size() > backend.ControlMaxModelStringLength()) {
		backend.ControlLogError(
		    "Model string is too long. Max length: " + std::to_string(backend.ControlMaxModelStringLength()) + " (got " +
		    std::to_string(model.size()) + ")");
		return false;
	}
	backend.ControlLogDebug("Issuing model load");
	backend.ControlQueueModelStringLoad(model);
	while (backend.ControlOperationalStatus() > 0) {
		std::this_thread::sleep_for(std::chrono::milliseconds(5));
	}
	return backend.ControlLoadResult(load_error, error_sz);
}

namespace {

/// Refuses before any host mutation. Throws so an Attach/Detach caller never mistakes a refusal for success.
void RequireAdminHash(IControlBackend &backend, const std::string &admin_hash, const char *request)
{
	if (backend.ControlVerifyAdminHash(admin_hash)) {
		return;
	}
	const std::string message = std::string("Unauthorized ") + request + " request detected. Ignoring request";
	backend.ControlLogError(message);
	throw std::runtime_error(message);
}

} // namespace

std::string MiddlewareCore::AttachFromString(const std::string &mjcf, const std::string &parent_name,
                                             const std::string &admin_hash)
{
	auto &backend = Backend();
	RequireAdminHash(backend, admin_hash, "attach");
	return backend.ControlAttachFromString(mjcf, parent_name);
}

std::string MiddlewareCore::AttachFromPath(const std::string &path, const std::string &parent_name,
                                           const std::string &admin_hash)
{
	auto &backend = Backend();
	RequireAdminHash(backend, admin_hash, "attach");
	return backend.ControlAttachFromPath(path, parent_name);
}

std::string MiddlewareCore::AttachFromSpec(mjSpec *child, const std::string &parent_name, const std::string &admin_hash)
{
	auto &backend = Backend();
	RequireAdminHash(backend, admin_hash, "attach");
	return backend.ControlAttachFromSpec(child, parent_name);
}

void MiddlewareCore::DetachBody(const std::string &body_name, const std::string &admin_hash)
{
	auto &backend = Backend();
	RequireAdminHash(backend, admin_hash, "detach");
	backend.ControlDetachBody(body_name);
}

namespace {

// Long enough for a paused host to run its next update; Studio skips updates entirely while e.g. a file dialog is open.
constexpr auto kModelEditTimeout = std::chrono::seconds(5);

/// The legacy lookup: a body by name, else the parent body of a geom of that name. Throws std::invalid_argument.
int ResolveBody(const mjModel &model, const std::string &name)
{
	if (name.empty()) {
		throw std::invalid_argument("body name is empty");
	}
	const int body = mj_name2id(&model, mjOBJ_BODY, name.c_str());
	if (body >= 0) {
		return body;
	}
	const int geom = mj_name2id(&model, mjOBJ_GEOM, name.c_str());
	if (geom < 0) {
		throw std::invalid_argument("'" + name + "' is neither a body nor a geom of the model");
	}
	return model.geom_bodyid[geom];
}

struct FreeJointAddress
{
	int qpos = 0;
	int dof  = 0;
};

/// Pose, twist and reset are free-joint writes: the body must have exactly one joint and it must be free.
FreeJointAddress RequireFreeJoint(const mjModel &model, int body, const std::string &who)
{
	const int count = model.body_jntnum[body];
	if (count == 0) {
		throw std::invalid_argument(who + " has no joints; pose, twist and reset_qpos need a free joint");
	}
	if (count > 1) {
		throw std::invalid_argument(who + " has " + std::to_string(count) +
		                            " joints; pose, twist and reset_qpos are only supported with a single free joint");
	}
	const int joint = model.body_jntadr[body];
	if (model.jnt_type[joint] != mjJNT_FREE) {
		throw std::invalid_argument(who + " has no free joint; pose, twist and reset_qpos do not support other types");
	}
	return { model.jnt_qposadr[joint], model.jnt_dofadr[joint] };
}

/// Name an edit batch can address a body by.
std::string BodyEditName(const mjModel &model, int body, const std::string &who)
{
	const char *name = mj_id2name(&model, mjOBJ_BODY, body);
	if (name == nullptr || *name == '\0') {
		throw std::invalid_argument(who + " belongs to an unnamed body; model edits are keyed by name");
	}
	return name;
}

/// Throws std::invalid_argument naming the first offender of `batch`, so a request is refused before any stage runs.
void RequireValidBatch(const mjModel &model, const ModelEditBatch &batch)
{
	const std::string reason = ValidateModelEditBatch(model, batch);
	if (!reason.empty()) {
		throw std::invalid_argument(reason);
	}
}

struct BodyPlan
{
	ModelEditBatch batch;
	bool writes_data = false;
};

BodyPlan PlanBodyState(const mjModel &model, const BodyStateEdit &edit)
{
	const std::string who = "body '" + edit.body + "'";
	if (!edit.pose && !edit.twist && !edit.mass && !edit.reset_qpos) {
		throw std::invalid_argument(who + " request sets no field");
	}
	const int body = ResolveBody(model, edit.body);
	BodyPlan plan;
	if (edit.pose || edit.twist || edit.reset_qpos) {
		RequireFreeJoint(model, body, who);
		if (edit.pose) {
			const auto &pose = *edit.pose;
			const std::array<double, 4> quat{ pose[3], pose[4], pose[5], pose[6] };
			if (!AllFinite(pose) || QuatNorm(quat) < mjMINVAL) {
				throw std::invalid_argument(who + " pose must be finite with a non-zero quaternion");
			}
		}
		if (edit.twist && !AllFinite(*edit.twist)) {
			throw std::invalid_argument(who + " twist must be finite");
		}
		plan.writes_data = true;
	}
	if (edit.mass) {
		plan.batch.body_edits.push_back(
		    { BodyEditName(model, body, who), edit.mass, std::nullopt, std::nullopt, std::nullopt });
		RequireValidBatch(model, plan.batch);
	}
	return plan;
}

/// Writes the free-joint pose, twist and reset of an already planned request. Checks again first: a write cannot be
/// undone, and the model may have changed since the plan.
void WriteBodyData(const mjModel &model, mjData &data, const BodyStateEdit &edit)
{
	const std::string who        = "body '" + edit.body + "'";
	const FreeJointAddress joint = RequireFreeJoint(model, ResolveBody(model, edit.body), who);
	mjtNum *qpos                 = data.qpos + joint.qpos;
	mjtNum *qvel                 = data.qvel + joint.dof;
	if (edit.reset_qpos) {
		mju_copy(qpos, model.qpos0 + joint.qpos, 7);
		if (!edit.twist) {
			mju_zero(qvel, 6);
		}
	} else if (edit.pose) {
		mju_copy(qpos, edit.pose->data(), 7);
		mju_normalize4(qpos + 3);
	}
	if (edit.twist) {
		mju_copy(qvel, edit.twist->data(), 6);
	}
}

/// Submits `batch` and waits for the physics thread to apply it. Throws std::runtime_error when it is rejected, or
/// when no update ran in time (the batch may still be applied then).
void ApplyBatchAndWait(MiddlewareCore &core, const ModelEditBatch &batch)
{
	const ModelEditBatchId id = core.SubmitModelEditBatch(batch);
	const auto deadline       = std::chrono::steady_clock::now() + kModelEditTimeout;
	for (;;) {
		if (const auto result = core.PollModelEditBatch(id)) {
			if (!result->ok) {
				throw std::runtime_error("model edit rejected: " + result->reason);
			}
			return;
		}
		if (std::chrono::steady_clock::now() > deadline) {
			throw std::runtime_error("Timed out waiting for the physics thread to apply the model edit; it may still be "
			                         "applied");
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}
}

bool IsPrimitiveGeomType(int type)
{
	return type == mjGEOM_PLANE || type == mjGEOM_SPHERE || type == mjGEOM_CAPSULE || type == mjGEOM_ELLIPSOID ||
	       type == mjGEOM_CYLINDER || type == mjGEOM_BOX;
}

struct GeomPlan
{
	ModelEditBatch batch;
	/// Empty when the request changes no type or size.
	std::function<void(mjSpec &)> spec_edit;
};

GeomPlan PlanGeomProperties(const mjModel &model, const GeomPropertiesEdit &edit)
{
	const std::string who = "geom '" + edit.geom + "'";
	if (!edit.body_mass && !edit.friction && !edit.type && !edit.size) {
		throw std::invalid_argument(who + " request sets no field");
	}
	const int geom = edit.geom.empty() ? -1 : mj_name2id(&model, mjOBJ_GEOM, edit.geom.c_str());
	if (geom < 0) {
		throw std::invalid_argument("unknown geom '" + edit.geom + "'");
	}
	const int current_type = model.geom_type[geom];
	// An unchanged type is no request for a recompile, whatever it is.
	const bool changes_type = edit.type && *edit.type != current_type;
	if (changes_type) {
		if (!IsPrimitiveGeomType(*edit.type)) {
			throw std::invalid_argument(who + " type " + std::to_string(*edit.type) +
			                            " is not one of plane, sphere, capsule, ellipsoid, cylinder, box");
		}
		if (!IsPrimitiveGeomType(current_type)) {
			throw std::invalid_argument(who + " takes its shape from an asset (mesh, heightfield or sdf); its type cannot "
			                                  "change");
		}
	}
	const int final_type = changes_type ? *edit.type : current_type;
	bool changes_size    = false;
	if (edit.size) {
		if (!AllFinite(*edit.size) ||
		    std::any_of(edit.size->begin(), edit.size->end(), [](double v) { return v < 0.0; })) {
			throw std::invalid_argument(who + " size must be finite and non-negative");
		}
		if (!IsPrimitiveGeomType(final_type)) {
			throw std::invalid_argument(who +
			                            " takes its size from an asset (mesh, heightfield or sdf); it cannot be set");
		}
		for (int i = 0; i < 3; ++i) {
			changes_size = changes_size || (*edit.size)[static_cast<std::size_t>(i)] != model.geom_size[3 * geom + i];
		}
	}

	GeomPlan plan;
	if (edit.body_mass) {
		plan.batch.body_edits.push_back({ BodyEditName(model, model.geom_bodyid[geom], who), edit.body_mass, std::nullopt,
		                                  std::nullopt, std::nullopt });
	}
	if (edit.friction) {
		plan.batch.geom_edits.push_back({ edit.geom, edit.friction });
	}
	if (!plan.batch.body_edits.empty() || !plan.batch.geom_edits.empty()) {
		RequireValidBatch(model, plan.batch);
	}
	if (changes_type || changes_size) {
		std::optional<int> type;
		if (changes_type) {
			type = *edit.type;
		}
		std::optional<std::array<double, 3>> size;
		if (changes_size) {
			size = edit.size;
		}
		plan.spec_edit = [name = edit.geom, type, size](mjSpec &spec) {
			mjsElement *element = mjs_findElement(&spec, mjOBJ_GEOM, name.c_str());
			if (element == nullptr) {
				throw std::runtime_error("geom '" + name + "' does not exist in the spec");
			}
			mjsGeom *geom = mjs_asGeom(element);
			// The compiler derives the size (and pose) of a fromto geom, so a size written here would silently not apply.
			if (size && !std::isnan(geom->fromto[0])) {
				throw std::runtime_error("geom '" + name + "' is defined by fromto; its size cannot be set");
			}
			if (type) {
				geom->type = static_cast<mjtGeom>(*type);
			}
			if (size) {
				std::copy(size->begin(), size->end(), geom->size);
			}
		};
	}
	return plan;
}

/// A setter waits for the physics thread, which would be this one.
void RequireOffPhysicsThread(IControlBackend &backend, const char *request)
{
	if (backend.ControlOnPhysicsThread()) {
		throw std::logic_error(std::string(request) + " cannot run inside a physics callback: it waits for the physics "
		                                              "thread");
	}
}

} // namespace

void MiddlewareCore::SetBodyState(const BodyStateEdit &edit, const std::string &admin_hash)
{
	auto &backend = Backend();
	RequireAdminHash(backend, admin_hash, "body state");
	RequireOffPhysicsThread(backend, "A body state edit");
	BodyPlan plan;
	backend.ControlReadModel([&](const mjModel &model, const mjData &) { plan = PlanBodyState(model, edit); });
	if (edit.reset_qpos && edit.pose) {
		backend.ControlLogWarn("set_pose and reset_qpos were both passed. reset_qpos will overwrite the custom pose!");
	}
	// A body request has no spec stage: mass is a batch edit, and the data writes come last.
	if (!plan.batch.body_edits.empty()) {
		ApplyBatchAndWait(*this, plan.batch);
	}
	if (plan.writes_data) {
		backend.ControlApplyDataEdits([&](mjModel *model, mjData *data) {
			WriteBodyData(*model, *data, edit);
			// Derived poses must follow the write: a paused host steps nothing that would refresh them.
			mj_forward(model, data);
		});
	}
}

BodyState MiddlewareCore::GetBodyState(const std::string &name, const std::string &admin_hash)
{
	auto &backend = Backend();
	RequireAdminHash(backend, admin_hash, "body state");
	BodyState state;
	backend.ControlReadModel([&](const mjModel &model, const mjData &data) {
		const int body       = ResolveBody(model, name);
		const char *resolved = mj_id2name(&model, mjOBJ_BODY, body);
		state.name           = resolved != nullptr ? resolved : "";
		state.mass           = model.body_mass[body];
		// A single free joint reports its own coordinates; any other body its Cartesian state.
		if (model.body_jntnum[body] == 1 && model.jnt_type[model.body_jntadr[body]] == mjJNT_FREE) {
			const int joint = model.body_jntadr[body];
			std::copy_n(data.qpos + model.jnt_qposadr[joint], 7, state.pose.begin());
			std::copy_n(data.qvel + model.jnt_dofadr[joint], 6, state.twist.begin());
		} else {
			std::copy_n(data.xpos + 3 * body, 3, state.pose.begin());
			std::copy_n(data.xquat + 4 * body, 4, state.pose.begin() + 3);
			std::copy_n(data.cvel + 6 * body, 6, state.twist.begin());
		}
	});
	return state;
}

void MiddlewareCore::SetGeomProperties(const GeomPropertiesEdit &edit, const std::string &admin_hash)
{
	auto &backend = Backend();
	RequireAdminHash(backend, admin_hash, "geom properties");
	RequireOffPhysicsThread(backend, "A geom properties edit");
	GeomPlan plan;
	backend.ControlReadModel([&](const mjModel &model, const mjData &) { plan = PlanGeomProperties(model, edit); });
	// Spec first: the recompile replaces the model, and the batch then lands on the new one.
	if (plan.spec_edit) {
		backend.ControlEditSpec(plan.spec_edit);
	}
	if (!plan.batch.body_edits.empty() || !plan.batch.geom_edits.empty()) {
		try {
			ApplyBatchAndWait(*this, plan.batch);
		} catch (const std::exception &e) {
			if (plan.spec_edit) {
				throw std::runtime_error(std::string("geom type/size was applied, but the following model edit failed: ") +
				                         e.what());
			}
			throw;
		}
	}
}

GeomProperties MiddlewareCore::GetGeomProperties(const std::string &geom_name, const std::string &admin_hash)
{
	auto &backend = Backend();
	RequireAdminHash(backend, admin_hash, "geom properties");
	GeomProperties properties;
	backend.ControlReadModel([&](const mjModel &model, const mjData &) {
		const int geom = geom_name.empty() ? -1 : mj_name2id(&model, mjOBJ_GEOM, geom_name.c_str());
		if (geom < 0) {
			throw std::invalid_argument("unknown geom '" + geom_name + "'");
		}
		properties.body_mass = model.body_mass[model.geom_bodyid[geom]];
		properties.type      = model.geom_type[geom];
		std::copy_n(model.geom_friction + 3 * geom, 3, properties.friction.begin());
		std::copy_n(model.geom_size + 3 * geom, 3, properties.size.begin());
	});
	return properties;
}

namespace {

enum class EqKind
{
	kWeld,
	kConnect,
	kJoint,
	kTendon
};

EqKind RequireSupportedEqType(int type, const std::string &who)
{
	switch (type) {
		case mjEQ_WELD:
			return EqKind::kWeld;
		case mjEQ_CONNECT:
			return EqKind::kConnect;
		case mjEQ_JOINT:
			return EqKind::kJoint;
		case mjEQ_TENDON:
			return EqKind::kTendon;
		default:
			throw std::invalid_argument(who + " has type " + std::to_string(type) +
			                            ", which is not one of weld, connect, joint, tendon");
	}
}

/// Type of the objects a constraint's elements name.
mjtObj EqElementType(const mjModel &model, int eq, EqKind kind)
{
	switch (kind) {
		case EqKind::kJoint:
			return mjOBJ_JOINT;
		case EqKind::kTendon:
			return mjOBJ_TENDON;
		default:
			return static_cast<mjtObj>(model.eq_objtype[eq]) == mjOBJ_SITE ? mjOBJ_SITE : mjOBJ_XBODY;
	}
}

int ResolveEq(const mjModel &model, const std::string &name)
{
	const int eq = name.empty() ? -1 : mj_name2id(&model, mjOBJ_EQUALITY, name.c_str());
	if (eq < 0) {
		throw std::invalid_argument("unknown equality constraint '" + name + "'");
	}
	return eq;
}

std::string EqElementName(const mjModel &model, int eq, int index, EqKind kind)
{
	const int id       = index == 0 ? model.eq_obj1id[eq] : model.eq_obj2id[eq];
	const char *result = mj_id2name(&model, EqElementType(model, eq, kind), id);
	return result != nullptr ? result : "";
}

struct EqPlan
{
	/// Empty when no element changes.
	std::function<void(mjSpec &)> spec_edit;
	bool writes_values = false;
};

EqPlan PlanEqConstraint(const mjModel &model, const EqConstraintEdit &edit)
{
	const std::string who = "equality constraint '" + edit.name + "'";
	const int eq          = ResolveEq(model, edit.name);
	const EqKind kind     = RequireSupportedEqType(model.eq_type[eq], who);
	if (edit.type != model.eq_type[eq]) {
		throw std::invalid_argument(who + " is of type " + std::to_string(model.eq_type[eq]) + ", not " +
		                            std::to_string(edit.type));
	}
	if (!edit.active && !edit.solver_params && !edit.element1 && !edit.element2 && !edit.torquescale && !edit.anchor &&
	    !edit.relpose && !edit.polycoef) {
		throw std::invalid_argument(who + " request sets no field");
	}
	const bool weld = kind == EqKind::kWeld;
	if (edit.torquescale && !weld) {
		throw std::invalid_argument(who + " has no torquescale; only weld constraints do");
	}
	if (edit.relpose && !weld) {
		throw std::invalid_argument(who + " has no relpose; only weld constraints do");
	}
	if (edit.anchor && !weld && kind != EqKind::kConnect) {
		throw std::invalid_argument(who + " has no anchor; only weld and connect constraints do");
	}
	if (edit.polycoef && kind != EqKind::kJoint && kind != EqKind::kTendon) {
		throw std::invalid_argument(who + " has no polycoef; only joint and tendon constraints do");
	}
	if ((edit.solver_params && !AllFinite(*edit.solver_params)) || (edit.anchor && !AllFinite(*edit.anchor)) ||
	    (edit.polycoef && !AllFinite(*edit.polycoef)) || (edit.torquescale && !std::isfinite(*edit.torquescale))) {
		throw std::invalid_argument(who + " values must be finite");
	}
	if (edit.relpose) {
		const std::array<double, 4> quat{ (*edit.relpose)[3], (*edit.relpose)[4], (*edit.relpose)[5],
			                               (*edit.relpose)[6] };
		if (!AllFinite(*edit.relpose) || QuatNorm(quat) < mjMINVAL) {
			throw std::invalid_argument(who + " relpose must be finite with a non-zero quaternion");
		}
	}

	const mjtObj element_type = EqElementType(model, eq, kind);
	std::array<std::optional<std::string>, 2> renames;
	const std::array<const std::optional<std::string> *, 2> requested{ &edit.element1, &edit.element2 };
	for (int i = 0; i < 2; ++i) {
		const auto &name = *requested[static_cast<std::size_t>(i)];
		if (!name) {
			continue;
		}
		if (name->empty() || mj_name2id(&model, element_type, name->c_str()) < 0) {
			throw std::invalid_argument(who + " element" + std::to_string(i + 1) + " '" + *name + "' is not a " +
			                            mju_type2Str(element_type) + " of the model");
		}
		if (*name != EqElementName(model, eq, i, kind)) {
			renames[static_cast<std::size_t>(i)] = *name;
		}
	}

	EqPlan plan;
	plan.writes_values =
	    edit.active || edit.solver_params || edit.torquescale || edit.anchor || edit.relpose || edit.polycoef;
	if (renames[0] || renames[1]) {
		plan.spec_edit = [name = edit.name, renames](mjSpec &spec) {
			mjsElement *element = mjs_findElement(&spec, mjOBJ_EQUALITY, name.c_str());
			if (element == nullptr) {
				throw std::runtime_error("equality constraint '" + name + "' does not exist in the spec");
			}
			mjsEquality *equality = mjs_asEquality(element);
			if (renames[0]) {
				mjs_setString(equality->name1, renames[0]->c_str());
			}
			if (renames[1]) {
				mjs_setString(equality->name2, renames[1]->c_str());
			}
		};
	}
	return plan;
}

/// Writes the values of an already planned request. Checks again first: a write cannot be undone, and the model may
/// have changed since the plan.
void WriteEqValues(mjModel &model, mjData &data, const EqConstraintEdit &edit)
{
	const int eq      = ResolveEq(model, edit.name);
	const EqKind kind = RequireSupportedEqType(model.eq_type[eq], "equality constraint '" + edit.name + "'");
	if (edit.type != model.eq_type[eq]) {
		throw std::invalid_argument("equality constraint '" + edit.name + "' changed its type since the request");
	}
	mjtNum *values = model.eq_data + eq * mjNEQDATA;
	if (edit.anchor) {
		mju_copy(values, edit.anchor->data(), 3);
	}
	if (edit.polycoef) {
		mju_copy(values, edit.polycoef->data(), 5);
	}
	if (edit.relpose) {
		mju_copy(values + 3, edit.relpose->data(), 7);
		// A weld compiled without a relpose is flagged in the last slot and re-derived by mj_setConst; an explicit one
		// must not be overwritten by it.
		values[mjNEQDATA - 1] = 0;
	}
	if (edit.torquescale && kind == EqKind::kWeld) {
		values[10] = *edit.torquescale;
	}
	if (edit.solver_params) {
		mju_copy(model.eq_solimp + eq * mjNIMP, edit.solver_params->data(), mjNIMP);
		mju_copy(model.eq_solref + eq * mjNREF, edit.solver_params->data() + mjNIMP, mjNREF);
	}
	if (edit.active) {
		data.eq_active[eq] = *edit.active ? 1 : 0;
	}
}

} // namespace

void MiddlewareCore::SetEqConstraint(const EqConstraintEdit &edit, const std::string &admin_hash)
{
	auto &backend = Backend();
	RequireAdminHash(backend, admin_hash, "equality constraint");
	RequireOffPhysicsThread(backend, "An equality constraint edit");
	EqPlan plan;
	backend.ControlReadModel([&](const mjModel &model, const mjData &) { plan = PlanEqConstraint(model, edit); });
	// Spec first: the recompile replaces the model, and the values then land on the new one.
	if (plan.spec_edit) {
		backend.ControlEditSpec(plan.spec_edit);
	}
	if (plan.writes_values) {
		try {
			backend.ControlApplyModelEdits([&](mjModel *model, mjData *data) { WriteEqValues(*model, *data, edit); });
		} catch (const std::exception &e) {
			if (plan.spec_edit) {
				throw std::runtime_error(
				    std::string("equality elements were applied, but the following value edit failed: ") + e.what());
			}
			throw;
		}
	}
}

EqConstraint MiddlewareCore::GetEqConstraint(const std::string &name, const std::string &admin_hash)
{
	auto &backend = Backend();
	RequireAdminHash(backend, admin_hash, "equality constraint");
	EqConstraint result;
	backend.ControlReadModel([&](const mjModel &model, const mjData &data) {
		const int eq         = ResolveEq(model, name);
		const EqKind kind    = RequireSupportedEqType(model.eq_type[eq], "equality constraint '" + name + "'");
		const mjtNum *values = model.eq_data + eq * mjNEQDATA;
		result.type          = model.eq_type[eq];
		result.active        = data.eq_active[eq] != 0;
		std::copy_n(model.eq_solimp + eq * mjNIMP, mjNIMP, result.solver_params.begin());
		std::copy_n(model.eq_solref + eq * mjNREF, mjNREF, result.solver_params.begin() + mjNIMP);
		result.element1 = EqElementName(model, eq, 0, kind);
		result.element2 = EqElementName(model, eq, 1, kind);
		if (kind == EqKind::kWeld || kind == EqKind::kConnect) {
			std::copy_n(values, 3, result.anchor.begin());
		}
		if (kind == EqKind::kWeld) {
			std::copy_n(values + 3, 7, result.relpose.begin());
			result.torquescale = values[10];
		}
		if (kind == EqKind::kJoint || kind == EqKind::kTendon) {
			std::copy_n(values, 5, result.polycoef.begin());
		}
	});
	return result;
}

namespace {

// Value counts by joint type; qpos and dof differ for free and ball joints.
int JointValueCount(int joint_type, bool velocity)
{
	switch (joint_type) {
		case mjJNT_FREE:
			return velocity ? 6 : 7;
		case mjJNT_BALL:
			return velocity ? 3 : 4;
		default:
			return 1;
	}
}

void CheckJointValues(const mjModel &model, const std::map<std::string, std::vector<double>> &values, bool velocity)
{
	const char *kind = velocity ? "velocity" : "position";
	for (const auto &[name, axis_values] : values) {
		const int joint = mj_name2id(&model, mjOBJ_JOINT, name.c_str());
		if (joint < 0) {
			throw std::invalid_argument("initial joint " + std::string(kind) + ": unknown joint '" + name + "'");
		}
		const int expected = JointValueCount(model.jnt_type[joint], velocity);
		if (static_cast<int>(axis_values.size()) != expected) {
			throw std::invalid_argument("initial joint " + std::string(kind) + " for '" + name + "' needs exactly " +
			                            std::to_string(expected) + " values, got " + std::to_string(axis_values.size()));
		}
		for (const double value : axis_values) {
			if (!std::isfinite(value)) {
				throw std::invalid_argument("initial joint " + std::string(kind) + " for '" + name +
				                            "' has a non-finite value");
			}
		}
	}
}

} // namespace

void MiddlewareCore::LoadInitialJointStates(const InitialJointStates &states)
{
	auto &backend = Backend();
	RequireOffPhysicsThread(backend, "Loading initial joint states");
	backend.ControlReadModel([&](const mjModel &model, const mjData &) {
		CheckJointValues(model, states.positions, false);
		CheckJointValues(model, states.velocities, true);
	});
	backend.ControlApplyDataEdits([&](mjModel *model, mjData *data) {
		// The model may have been replaced between the check and the write; fail loud instead of indexing blindly.
		CheckJointValues(*model, states.positions, false);
		CheckJointValues(*model, states.velocities, true);
		for (const auto &[name, axis_values] : states.positions) {
			const int joint = mj_name2id(model, mjOBJ_JOINT, name.c_str());
			for (std::size_t axis = 0; axis < axis_values.size(); ++axis) {
				data->qpos[model->jnt_qposadr[joint] + axis]        = axis_values[axis];
				data->qvel[model->jnt_dofadr[joint] + axis]         = 0.0;
				data->qfrc_applied[model->jnt_dofadr[joint] + axis] = 0.0;
			}
		}
		for (const auto &[name, axis_values] : states.velocities) {
			const int joint = mj_name2id(model, mjOBJ_JOINT, name.c_str());
			for (std::size_t axis = 0; axis < axis_values.size(); ++axis) {
				data->qvel[model->jnt_dofadr[joint] + axis]         = axis_values[axis];
				data->qfrc_applied[model->jnt_dofadr[joint] + axis] = 0.0;
			}
		}
		mj_forward(model, data);
	});
}

RuntimeOptionsTransactionResult MiddlewareCore::GetRuntimeOptions()
{
	auto &backend              = Backend();
	const auto admission_epoch = backend.ControlAdmissionEpoch();
	std::optional<RuntimeOptionsTransactionResult> result;
	backend.ControlWithPhysicsLock([&]() {
		const auto lifecycle = backend.ControlSnapshot().model_lifecycle;
		mjOption *option     = backend.ControlModelOption();
		if (lifecycle != ModelLifecyclePhase::kOperational || option == nullptr ||
		    admission_epoch != backend.ControlAdmissionEpoch()) {
			result = RuntimeOptionsTransactionResult::Rejected({ "", kLoadingWindowMessage }, options_epoch_);
			return;
		}
		result = RuntimeOptionsTransactionResult::Applied(ReadRuntimeOptions(*option), options_epoch_);
	});
	return *result;
}

RuntimeOptionsTransactionResult MiddlewareCore::ApplyRuntimeOptions(const std::vector<RuntimeOptionInput> &input)
{
	auto &backend              = Backend();
	const auto admission_epoch = backend.ControlAdmissionEpoch();
	std::optional<RuntimeOptionsTransactionResult> result;
	backend.ControlWithPhysicsLock([&]() {
		const auto lifecycle = backend.ControlSnapshot().model_lifecycle;
		mjOption *option     = backend.ControlModelOption();
		if (lifecycle != ModelLifecyclePhase::kOperational || option == nullptr ||
		    admission_epoch != backend.ControlAdmissionEpoch()) {
			result = RuntimeOptionsTransactionResult::Rejected({ "", kLoadingWindowMessage }, options_epoch_);
			return;
		}
		const auto parsed = ParseRuntimeOptionsPatch(input);
		if (!parsed.ok()) {
			result = RuntimeOptionsTransactionResult::Rejected(*parsed.error, options_epoch_);
			return;
		}
		const auto candidate = MergeRuntimeOptions(ReadRuntimeOptions(*option), *parsed.patch);
		const auto valid     = ValidateRuntimeOptions(candidate);
		if (!valid.ok()) {
			result = RuntimeOptionsTransactionResult::Rejected(*valid.error, options_epoch_);
			return;
		}
		mjOption candidate_option = *option;
		WriteRuntimeOptions(candidate, candidate_option);
		*option                       = candidate_option;
		last_applied_runtime_options_ = candidate;
		backend.ControlNotifySettingsChanged();
		options_epoch_ = OptionsEpoch(options_epoch_.value() + 1);
		result         = RuntimeOptionsTransactionResult::Applied(candidate, options_epoch_);
	});
	return *result;
}

OptionsEpoch MiddlewareCore::AdvanceOptionsEpoch()
{
	options_epoch_ = OptionsEpoch(options_epoch_.value() + 1);
	return options_epoch_;
}

void MiddlewareCore::SetPendingRuntimeOptionsPatch(const RuntimeOptionsPatch &patch)
{
	pending_runtime_options_     = patch;
	has_pending_runtime_options_ = true;
}

void MiddlewareCore::ClearPendingRuntimeOptions()
{
	pending_runtime_options_     = {};
	has_pending_runtime_options_ = false;
}

std::optional<RuntimeOptionsError> MiddlewareCore::ApplyPendingRuntimeOptions(mjOption &option)
{
	if (!has_pending_runtime_options_) {
		return std::nullopt;
	}
	const auto patch = pending_runtime_options_;
	ClearPendingRuntimeOptions();
	const auto candidate = MergeRuntimeOptions(ReadRuntimeOptions(option), patch);
	const auto valid     = ValidateRuntimeOptions(candidate);
	if (!valid.ok()) {
		return valid.error;
	}
	mjOption candidate_option = option;
	WriteRuntimeOptions(candidate, candidate_option);
	option                        = candidate_option;
	last_applied_runtime_options_ = candidate;
	AdvanceOptionsEpoch();
	return std::nullopt;
}

std::optional<RuntimeOptionsError> MiddlewareCore::ReapplyLastRuntimeOptions(mjOption &option)
{
	if (!last_applied_runtime_options_) {
		return std::nullopt;
	}
	const auto valid = ValidateRuntimeOptions(*last_applied_runtime_options_);
	if (!valid.ok()) {
		return valid.error;
	}
	WriteRuntimeOptions(*last_applied_runtime_options_, option);
	AdvanceOptionsEpoch();
	return std::nullopt;
}

PluginHost &MiddlewareCore::RequirePluginHost() const
{
	if (!plugin_host_) {
		throw std::runtime_error("Plugin Host is not initialized");
	}
	return *plugin_host_;
}

void MiddlewareCore::SetDescriptionSnapshot(std::shared_ptr<const DescriptionSnapshot> snapshot)
{
	description_ = std::move(snapshot);
}

std::shared_ptr<const DescriptionSnapshot> MiddlewareCore::description() const
{
	return description_;
}

void MiddlewareCore::AttachPluginFactory(IPluginAdapterFactory &factory)
{
	if (plugin_host_) {
		plugin_host_->QuiesceAndDestroy();
	}
	plugin_factory_ = &factory;
	plugin_host_    = std::make_unique<PluginHost>(
       factory, [weak = std::weak_ptr<int>(log_lifetime_), &backend = Backend()](const std::string &msg) {
          if (!weak.expired()) {
             backend.ControlLogDebug(msg);
          }
       });
}

PluginLoadReport MiddlewareCore::RebindPlugins(const mjModel *model, mjData *data, ModelGeneration model_generation)
{
	if (!plugin_host_) {
		throw std::logic_error("MiddlewareCore: no plugin factory attached");
	}
	// The new plugins claim afresh; a claim never outlives the Plugin Generation that made it.
	ClearDofClaims();
	// LoadGeneration quiesces the previous Plugin Generation first; the factory then rebuilds plugins by name.
	plugin_model_generation_.store(model_generation.value());
	const auto next = plugin_generation_.fetch_add(1) + 1;
	PluginLoadReport report;
	try {
		report = plugin_host_->LoadGeneration(model, data, model_generation, PluginGeneration(next));
	} catch (...) {
		ClearDofClaims();
		throw;
	}
	// Claims are not attributed to a plugin, and a failed Load may have claimed before it failed. Dropping every claim
	// of a generation with a failure frees the keys for batches; surviving plugins then fail loudly on their next `set`.
	if (!report.failures.empty()) {
		ClearDofClaims();
	}
	geom_pairs_ = report.geom_pairs;
	return report;
}

void MiddlewareCore::PrepareRecompile()
{
	Backend().ControlCopyBackToSpec();
}

MiddlewareCore::AfterRecompileResult MiddlewareCore::AfterRecompile(mjModel *model, mjData *data,
                                                                    ModelGeneration model_generation)
{
	if (model == nullptr) {
		throw std::logic_error("MiddlewareCore: AfterRecompile needs the recompiled model");
	}
	AfterRecompileResult result;
	result.plugins = RebindPlugins(model, data, model_generation);
	// A pending startup patch is one-shot and becomes the last-applied state; otherwise the last-applied state
	// is re-applied on every recompile.
	result.options_error =
	    has_pending_runtime_options_ ? ApplyPendingRuntimeOptions(model->opt) : ReapplyLastRuntimeOptions(model->opt);
	return result;
}

void MiddlewareCore::QuiescePlugins()
{
	// Claims belong to the plugins being destroyed; leaving them would block batches on those keys for good.
	ClearDofClaims();
	if (plugin_host_) {
		plugin_host_->QuiesceAndDestroy();
	}
	geom_pairs_ = GeomPairBinding{};
}

void MiddlewareCore::InvalidatePluginHandles()
{
	if (!plugin_handle_access_) {
		return;
	}
	plugin_handle_access_->CloseAndWait();
}

void MiddlewareCore::DispatchControl(ModelGeneration generation, const mjModel *model, mjData *data)
{
	RequirePluginHost().DispatchControl(generation, model, data);
}

void MiddlewareCore::DispatchPassive(ModelGeneration generation, const mjModel *model, mjData *data)
{
	RequirePluginHost().DispatchPassive(generation, model, data);
}

void MiddlewareCore::DispatchRender(ModelGeneration generation, const mjModel *model, mjData *data, mjvScene *scene)
{
	RequirePluginHost().DispatchRender(generation, model, data, scene);
}

void MiddlewareCore::DispatchLastStage(ModelGeneration generation, const mjModel *model, mjData *data)
{
	RequirePluginHost().DispatchLastStage(generation, model, data);
}

void MiddlewareCore::ResetPlugins(ModelGeneration generation)
{
	RequirePluginHost().Reset(generation);
}

void MiddlewareCore::NotifyPluginGeometryChanged(ModelGeneration generation, const mjModel *model, mjData *data,
                                                 int geom_id)
{
	RequirePluginHost().NotifyGeometryChanged(generation, model, data, geom_id);
}

std::vector<PluginStat> MiddlewareCore::PluginStatistics() const
{
	std::vector<PluginStat> stats;
	Backend().ControlWithPhysicsLock([&]() { stats = RequirePluginHost().Statistics(); });
	return stats;
}

std::size_t MiddlewareCore::ReadyPluginCount() const
{
	return plugin_host_ ? plugin_host_->ReadyCount() : 0;
}

ModelGeneration MiddlewareCore::ActivePluginModelGeneration() const
{
	return RequirePluginHost().ActiveModelGeneration();
}

std::vector<PluginLoadFailure> MiddlewareCore::PluginDiagnostics() const
{
	return plugin_host_ ? plugin_host_->Diagnostics() : std::vector<PluginLoadFailure>{};
}

std::vector<PluginHandle> MiddlewareCore::GetPluginHandles() const
{
	return WithPluginAccess([this](const ScopedPluginAccess &access) {
		std::vector<PluginHandle> handles;
		for (const auto &stat : access.Statistics()) {
			handles.push_back(PluginHandle(const_cast<MiddlewareCore *>(this), plugin_handle_access_, access.Model(),
			                               access.Generation(), stat.name, stat.type));
		}
		return handles;
	});
}

} // namespace mujoco_nexus::middleware

namespace mujoco_nexus {

void DofParamWriter::set(DofParamHandle handle, double value)
{
	core_.SetDofParam(handle, value);
}

} // namespace mujoco_nexus
