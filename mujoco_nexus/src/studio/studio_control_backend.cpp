#include <mujoco_nexus/studio/studio_control_backend.hpp>

#include <mujoco/mujoco.h>
#include <studio/sim/model_holder.h>
#include <studio/sim/sim_control.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <future>
#include <limits>
#include <memory>
#include <stdexcept>
#include <system_error>
#include <thread>
#include <utility>

namespace mujoco_nexus::studio {

namespace {

using PauseState = mujoco::studio::StepControl::PauseState;

constexpr char kLogPrefix[] = "[mujoco_ros studio]";

// Unbound is reported as 0, the same value that selects it.
double ToRealTimeFactor(float speed_percent)
{
	return std::isinf(speed_percent) ? 0.0 : speed_percent / 100.0;
}

// Long enough for an in-flight physics update to finish; Studio skips physics updates entirely while e.g. a file
// dialog is open, so waits must be bounded.
constexpr auto kPhysicsTimeout = std::chrono::seconds(2);
// Installing a model is longer than a physics update: it loads the model and rebuilds Studio's scene.
constexpr auto kModelSwapTimeout = std::chrono::seconds(60);

thread_local bool in_physics_callback = false;

// Upper bound on the text of one model load request, an MJCF string or a path.
constexpr std::size_t kMaxModelStringLength = std::size_t{ 1 } << 20;

// A path when it names a model file by extension or an existing regular file, otherwise MJCF text. A missing file
// that ends in a model extension is still a path, so it fails as a missing file instead of as unparseable text.
bool IsModelPath(const std::string &model)
{
	for (const char *extension : { ".xml", ".mjb", ".mjz" }) {
		const std::string suffix(extension);
		if (model.size() > suffix.size() && model.compare(model.size() - suffix.size(), suffix.size(), suffix) == 0) {
			return true;
		}
	}
	std::error_code ignored;
	return std::filesystem::is_regular_file(model, ignored);
}

// Loads `source` with the loader Studio uses, so a model Studio would refuse is known before it drops the running one.
// Returns why it does not load, empty when it does.
std::string CheckModelLoads(const mujoco::studio::SimControl::ModelSource &source)
{
	try {
		const auto holder =
		    source.xml.empty() ?
		        mujoco::studio::ModelHolder::FromFile(source.path) :
		        mujoco::studio::ModelHolder::FromBuffer(
		            { reinterpret_cast<const std::byte *>(source.xml.data()), source.xml.size() }, "text/xml", "");
		return holder->ok() ? std::string() : std::string(holder->error());
	} catch (const std::exception &e) {
		return e.what();
	}
}

using SpecPtr = std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)>;

// Element types whose names must stay unique across the parent and an attached child. MuJoCo reports a repeat only at
// compile time, as an anonymous "repeated name"; naming it up front says which element clashes.
constexpr mjtObj kNamespacedTypes[] = { mjOBJ_BODY,   mjOBJ_JOINT, mjOBJ_GEOM,     mjOBJ_SITE,
	                                     mjOBJ_CAMERA, mjOBJ_LIGHT, mjOBJ_ACTUATOR, mjOBJ_SENSOR,
	                                     mjOBJ_TENDON, mjOBJ_MESH,  mjOBJ_MATERIAL, mjOBJ_TEXTURE };

// The child's top-level body, which is what an attach returns. Throws unless there is exactly one, named.
std::string AttachRootName(const mjSpec &child)
{
	mjsBody *world = mjs_findBody(&child, "world");
	if (world == nullptr) {
		throw std::runtime_error("Attach: the MJCF has no worldbody");
	}
	std::string root;
	int count = 0;
	for (mjsElement *e = mjs_firstChild(world, mjOBJ_BODY, 0); e != nullptr; e = mjs_nextChild(world, e, 0)) {
		++count;
		root = mjs_getString(mjs_getName(e));
	}
	if (count != 1 || root.empty()) {
		throw std::runtime_error("Attach: the MJCF worldbody must hold exactly one named top-level body, found " +
		                         std::to_string(count) + (count == 1 ? " without a name" : ""));
	}
	return root;
}

// Parent by body name first (`world` and `worldbody` are the world body), else by frame name. An empty name resolves
// to nothing: a caller that left the parent out must not get the object at the world origin.
mjsElement *ResolveAttachParent(mjSpec *spec, const std::string &name)
{
	if (name.empty()) {
		return nullptr;
	}
	const std::string body_name = name == "worldbody" ? "world" : name;
	if (mjsBody *body = mjs_findBody(spec, body_name.c_str())) {
		return body->element;
	}
	if (mjsFrame *frame = mjs_findFrame(spec, name.c_str())) {
		return frame->element;
	}
	return nullptr;
}

} // namespace

struct StudioControlBackend::AttachRequest
{
	// Parsed on the calling thread; from the moment the physics thread takes the request, only that thread touches it.
	SpecPtr child{ nullptr, &mj_deleteSpec };
	std::string parent_name;
	std::string root_name;
	// A Detach has no child: it deletes the body of this name, whose subtree goes with it.
	bool detach = false;
	std::string detach_body;
	// A spec edit has no child either: it changes the staged copy of the live spec in place.
	std::function<void(mjSpec &)> edit;
	// Empty when installed, otherwise why the prior model was kept.
	std::promise<std::string> outcome;
};

struct StudioControlBackend::WorldSwap
{
	std::vector<std::byte> mjb;
	// Digest of the compose inputs this model is built from; becomes the session's once the swap is installed.
	std::string inputs_hash;
	// The session to switch to once installed, when the request chose another world or placement.
	std::optional<WorldReloadSession> replacement;
	// Empty when installed, otherwise why the prior model was kept.
	std::promise<std::string> outcome;
	// Whoever flips it first decides: the physics thread installs the swap, or the timed-out caller cancels it.
	std::atomic<bool> claimed{ false };
};

StudioControlBackend::StudioControlBackend(bool eval_mode, std::function<void(const std::string &)> log_debug)
    : eval_mode_(eval_mode), log_debug_(std::move(log_debug))
{
}

StudioControlBackend::PhysicsScope::PhysicsScope() : previous_(in_physics_callback)
{
	in_physics_callback = true;
}

StudioControlBackend::PhysicsScope::~PhysicsScope()
{
	in_physics_callback = previous_;
}

void StudioControlBackend::AttachSimControl(mujoco::studio::SimControl &port)
{
	port_.store(&port);
}

void StudioControlBackend::OnModelLoaded()
{
	model_.store(nullptr);
	data_.store(nullptr);
	model_edited_ = false;
	++admission_epoch_;
	control_state_.SetLifecyclePhase(ModelLifecyclePhase::kLoading);
	control_state_.CancelPendingSteps();
	single_step_outstanding_ = false;
}

void StudioControlBackend::OnModelBound(mjModel *model, mjData *data)
{
	model_.store(model);
	data_.store(data);
	++model_generation_;
	control_state_.PublishOperationalIdle();
	// The model of a load Studio installed is operational now, so the caller may use it.
	if (load_awaiting_bind_.exchange(false)) {
		load_in_flight_.store(false);
	}
}

void StudioControlBackend::OnModelEdited()
{
	model_edited_ = true;
}

void StudioControlBackend::SetRecompileSpec(mjSpec *spec)
{
	recompile_spec_ = spec;
}

void StudioControlBackend::ControlCopyBackToSpec()
{
	if (!model_edited_) {
		return;
	}
	mjModel *model = model_.load();
	if (model == nullptr || recompile_spec_ == nullptr) {
		const std::string message = "Cannot copy edited model state into the spec: no model or spec to recompile";
		ControlLogError(message);
		throw std::runtime_error(message);
	}
	if (mj_copyBack(recompile_spec_, model) != 1) {
		const std::string message = std::string("mj_copyBack failed; recompiling would discard live model edits: ") +
		                            mjs_getError(recompile_spec_);
		ControlLogError(message);
		throw std::runtime_error(message);
	}
	// The spec now carries the edits, so later recompiles need no copy until the next edit.
	model_edited_ = false;
}

void StudioControlBackend::Drain()
{
	mujoco::studio::SimControl *port = port_.load();
	if (port == nullptr) {
		return;
	}
	std::deque<Request> requests;
	{
		std::lock_guard<std::mutex> lock(queue_mutex_);
		requests.swap(queue_);
	}
	for (auto &request : requests) {
		request(*port);
	}
	real_time_factor_.store(ToRealTimeFactor(port->GetSpeed()));
	// Studio reports nothing until a window is measured; 0 means none yet, not zero speed.
	measured_real_time_factor_.store(std::max(0.0, static_cast<double>(port->GetSpeedMeasured()) / 100.0));

	// Only port-side changes (GUI, history scrub, divergence) are mirrored, so a pause requested through the Core
	// but not yet drained is not overwritten by the stale port state.
	const bool paused = port->GetPauseState() == PauseState::kNormalPaused;
	if (port_paused_ != paused) {
		port_paused_ = paused;
		control_state_.SetPaused(paused);
	}
	if (paused && !single_step_outstanding_ && control_state_.HasPendingSteps()) {
		port->RequestSingleStep();
		single_step_outstanding_ = true;
	}
}

void StudioControlBackend::OnStepCompleted()
{
	if (single_step_outstanding_) {
		single_step_outstanding_ = false;
		control_state_.RecordCompletedStep();
	}
}

void StudioControlBackend::Close()
{
	// Drop the SimControl pointer before the App that owns it is destroyed.
	port_.store(nullptr);
	std::deque<Request> abandoned;
	{
		std::lock_guard<std::mutex> lock(queue_mutex_);
		closed_ = true;
		abandoned.swap(queue_);
	}
	// Destroying unrun requests makes their waiters throw std::future_error (broken promise).
	abandoned.clear();
	// A Reload world caller never waits for a Studio that has stopped.
	std::vector<std::shared_ptr<WorldSwap>> swaps;
	{
		std::lock_guard<std::mutex> lock(world_reload_mutex_);
		swaps.push_back(std::move(pending_world_swap_));
		swaps.push_back(std::move(in_flight_world_swap_));
		pending_world_swap_.reset();
		in_flight_world_swap_.reset();
	}
	for (auto &swap : swaps) {
		if (swap) {
			swap->outcome.set_value("the Studio host shut down");
		}
	}
	std::vector<std::shared_ptr<AttachRequest>> attaches;
	{
		std::lock_guard<std::mutex> lock(attach_mutex_);
		for (auto &pending : pending_attaches_) {
			attaches.push_back(std::move(pending));
		}
		attaches.push_back(std::move(in_flight_attach_));
		pending_attaches_.clear();
		in_flight_attach_.reset();
		in_flight_attach_plugin_failures_.clear();
	}
	for (auto &attach : attaches) {
		if (attach) {
			attach->outcome.set_value("the Studio host shut down");
		}
	}
	model_.store(nullptr);
	// A load caller never waits for a Studio that has stopped.
	FinishLoad(false, "the Studio host shut down");
	control_state_.RequestShutdown();
}

std::future<void> StudioControlBackend::Submit(std::function<void(mujoco::studio::SimControl &)> apply)
{
	Request request(std::move(apply));
	auto done = request.get_future();
	std::lock_guard<std::mutex> lock(queue_mutex_);
	if (closed_) {
		throw std::logic_error("Studio host has shut down");
	}
	queue_.push_back(std::move(request));
	return done;
}

void StudioControlBackend::ControlWithPhysicsLock(const std::function<void()> &func)
{
	if (in_physics_callback) {
		func();
		return;
	}
	// Whoever flips `claimed` first decides: the physics thread runs func, or the timed-out caller abandons it.
	// func may capture the caller's stack, so it must never run after the caller has returned.
	auto claimed = std::make_shared<std::atomic<bool>>(false);
	auto done    = Submit([claimed, &func](mujoco::studio::SimControl &) {
      if (!claimed->exchange(true)) {
         func();
      }
   });
	if (done.wait_for(kPhysicsTimeout) != std::future_status::ready && !claimed->exchange(true)) {
		throw std::runtime_error("Timed out waiting for the Studio physics thread");
	}
	done.get();
}

void StudioControlBackend::SetRealTimeFactor(double rt_factor)
{
	// 0 selects unbound (as fast as possible); anything else is an exact multiple of real time.
	if (!(rt_factor >= 0.0) || std::isinf(rt_factor)) {
		throw std::invalid_argument("Real-time factor must be >= 0 (0 = unbound), got " + std::to_string(rt_factor));
	}
	auto claimed = std::make_shared<std::atomic<bool>>(false);
	auto done    = Submit([this, claimed, rt_factor](mujoco::studio::SimControl &port) {
      if (claimed->exchange(true)) {
         return;
      }
      // Studio floors the speed; a caller must never run at a factor it did not ask for.
      const float previous = port.GetSpeed();
      port.SetExactSpeed(rt_factor == 0.0 ? std::numeric_limits<float>::infinity() :
		                                         static_cast<float>(rt_factor * 100.0));
      const double applied = ToRealTimeFactor(port.GetSpeed());
      if (rt_factor != 0.0 && std::abs(applied - rt_factor) > 1e-4 * rt_factor) {
         port.SetExactSpeed(previous);
         throw std::invalid_argument("Real-time factor " + std::to_string(rt_factor) +
			                               " is below the Studio minimum of " + std::to_string(applied));
      }
      real_time_factor_.store(applied);
   });
	if (done.wait_for(kPhysicsTimeout) != std::future_status::ready && !claimed->exchange(true)) {
		throw std::runtime_error("Timed out waiting for the Studio physics thread to apply the real-time factor");
	}
	done.get();
}

double StudioControlBackend::RealTimeFactor() const
{
	return real_time_factor_.load();
}

std::uint64_t StudioControlBackend::ControlAdmissionEpoch() const
{
	return admission_epoch_.load();
}

SimulationControlSnapshot StudioControlBackend::ControlSnapshot() const
{
	return control_state_.Snapshot();
}

mjOption *StudioControlBackend::ControlModelOption()
{
	mjModel *model = model_.load();
	return model != nullptr ? &model->opt : nullptr;
}

const mjModel *StudioControlBackend::ControlBorrowModel() const
{
	return model_.load();
}

mjData *StudioControlBackend::ControlBorrowData() const
{
	return data_.load();
}

void StudioControlBackend::ControlHoldPhysics(const std::function<void()> &body)
{
	if (in_physics_callback) {
		throw std::logic_error("Holding physics cannot start inside a physics callback: it would wait for itself");
	}
	// The queue runs on the physics thread inside its update, before the step, so a body that stays there stops
	// stepping. Only the start is bounded: the caller abandons a request that never starts.
	ControlWithPhysicsLock(body);
}

void StudioControlBackend::ControlEditLive(const std::function<void(mjModel *, mjData *)> &body, bool edits_model)
{
	if (!in_physics_callback) {
		throw std::logic_error("Live model edits run on the physics thread only");
	}
	mjModel *model = model_.load();
	mjData *data   = data_.load();
	if (model == nullptr || data == nullptr) {
		throw std::runtime_error("Studio has no bound model right now (loading or empty)");
	}
	body(model, data);
	if (edits_model) {
		model_edited_ = true;
	}
}

void StudioControlBackend::ControlApplyDataEdits(std::function<void(mjModel *, mjData *)> apply)
{
	if (in_physics_callback) {
		throw std::logic_error("Applying data edits cannot start inside a physics callback: use ControlEditLive");
	}
	ControlWithPhysicsLock([&] { ControlEditLive(apply, false); });
}

void StudioControlBackend::ControlApplyModelEdits(std::function<void(mjModel *, mjData *)> apply)
{
	if (in_physics_callback) {
		throw std::logic_error("Applying model edits cannot start inside a physics callback: use ControlEditLive");
	}
	ControlWithPhysicsLock([&] { ControlEditLive(apply, true); });
}

std::uint64_t StudioControlBackend::ControlModelGeneration() const
{
	return model_generation_.load();
}

bool StudioControlBackend::ControlHasModel() const
{
	return model_.load() != nullptr;
}

void StudioControlBackend::ControlNotifySettingsChanged()
{
	// The Studio GUI reads model options and pause state live every frame.
}

bool StudioControlBackend::ControlVerifyAdminHash(const std::string &hash)
{
	if (!eval_mode_) {
		return true;
	}
	std::lock_guard<std::mutex> lock(admin_hash_mutex_);
	return hash == admin_hash_;
}

void StudioControlBackend::ControlSetPaused(bool paused, bool /*notify_settings_changed*/)
{
	control_state_.SetPaused(paused);
	Submit([this, paused](mujoco::studio::SimControl &port) {
		port.SetPauseState(paused ? PauseState::kNormalPaused : PauseState::kUnpaused);
		port_paused_ = paused;
		control_state_.SetPaused(paused);
	});
}

void StudioControlBackend::ControlSetAdminHash(const std::string &hash)
{
	std::lock_guard<std::mutex> lock(admin_hash_mutex_);
	admin_hash_ = hash;
}

std::string StudioControlBackend::ControlAdminHash() const
{
	std::lock_guard<std::mutex> lock(admin_hash_mutex_);
	return admin_hash_;
}

bool StudioControlBackend::ControlEvalMode() const
{
	return eval_mode_;
}

bool StudioControlBackend::ControlOnPhysicsThread() const
{
	return in_physics_callback;
}

bool StudioControlBackend::ControlWaitPhysicsQuiescent()
{
	// Requests drain in order, so once this one ran, every earlier pause has reached StepControl and Studio will
	// not start another step.
	return Submit([](mujoco::studio::SimControl &) {}).wait_for(kPhysicsTimeout) == std::future_status::ready;
}

bool StudioControlBackend::ControlAdmitManualSteps(int num_steps, ManualStepToken *token)
{
	const auto epoch = admission_epoch_.load();
	if (!ControlHasModel()) {
		ControlLogError("No model loaded. Cannot admit manual steps");
		return false;
	}
	if (!control_state_.RequestSteps(num_steps, token)) {
		return false;
	}
	// A model replacement between the check and the request must not carry steps over to the new model.
	if (epoch != admission_epoch_.load()) {
		control_state_.CancelPendingSteps(token != nullptr ? *token : 0);
		ControlLogWarn("Model changed while admitting manual steps. Ignoring request");
		return false;
	}
	return true;
}

ManualStepSnapshot StudioControlBackend::ControlManualStepSnapshot(ManualStepToken token) const
{
	return control_state_.GetManualStepSnapshot(token);
}

ManualStepSnapshot StudioControlBackend::ControlWaitManualStepUpdate(ManualStepToken token, int observed) const
{
	return control_state_.WaitForManualStepUpdate(token, observed);
}

bool StudioControlBackend::ControlCancelManualSteps(ManualStepToken token)
{
	// A single step already handed to Studio still runs; it is no longer counted.
	return control_state_.CancelPendingSteps(token);
}

void StudioControlBackend::ControlAcknowledgeManualStep(ManualStepToken token)
{
	control_state_.AcknowledgeManualStep(token);
}

// Resets to the selected keyframe or the model defaults, as Studio's Reset does, on the physics thread. Returns once
// it ran.
void StudioControlBackend::ControlRequestReset()
{
	if (in_physics_callback) {
		throw std::logic_error("Reset cannot run inside a physics callback: it waits for the physics thread");
	}
	if (port_.load() == nullptr) {
		throw std::logic_error("Reset needs a running Studio host");
	}
	auto claimed = std::make_shared<std::atomic<bool>>(false);
	auto done    = Submit([claimed](mujoco::studio::SimControl &port) {
      if (!claimed->exchange(true)) {
         port.RequestReset();
      }
   });
	if (done.wait_for(kPhysicsTimeout) != std::future_status::ready && !claimed->exchange(true)) {
		throw std::runtime_error("Timed out waiting for the Studio physics thread to reset");
	}
	done.get();
}

// Reloads the model file Studio loaded, keeping nothing of the running state (a stock reload). Returns once the new
// model is bound; throws std::runtime_error when the file no longer loads (Studio then holds an empty model).
void StudioControlBackend::ControlRequestReload()
{
	if (in_physics_callback) {
		throw std::logic_error("Reload cannot run inside a physics callback: it waits for the physics thread");
	}
	if (port_.load() == nullptr) {
		throw std::logic_error("Reload needs a running Studio host");
	}
	const std::uint64_t generation_before = model_generation_.load();
	auto outcome                          = std::make_shared<std::promise<std::string>>();
	auto result                           = outcome->get_future();
	// Whoever flips `claimed` first decides: Studio starts the reload, or the timed-out caller abandons it, so an
	// abandoned reload never runs late.
	auto claimed = std::make_shared<std::atomic<bool>>(false);
	auto queued  = Submit([claimed, outcome](mujoco::studio::SimControl &port) {
      if (!claimed->exchange(true)) {
         port.RequestReload([outcome](std::string error) { outcome->set_value(std::move(error)); });
      }
   });
	if (queued.wait_for(kPhysicsTimeout) != std::future_status::ready && !claimed->exchange(true)) {
		throw std::runtime_error("Timed out waiting for the Studio physics thread to start the reload; nothing was "
		                         "reloaded");
	}
	queued.get();
	if (result.wait_for(kModelSwapTimeout) != std::future_status::ready) {
		throw std::runtime_error("Timed out waiting for Studio to reload the model; the reload may still complete");
	}
	std::string error;
	try {
		error = result.get();
	} catch (const std::future_error &) {
		throw std::runtime_error("Reload abandoned: the Studio host shut down");
	}
	if (!error.empty()) {
		throw std::runtime_error("Reload failed: " + error);
	}
	// post_model_loaded has run; the model is usable once the next update has rebound the plugins.
	const auto deadline = std::chrono::steady_clock::now() + kPhysicsTimeout;
	while (model_generation_.load() == generation_before) {
		if (std::chrono::steady_clock::now() > deadline) {
			throw std::runtime_error("Timed out waiting for Studio to bind the reloaded model");
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(2));
	}
}

void StudioControlBackend::SetWorldReloadSession(WorldReloadSession session)
{
	ControlLogDebug("Lazy Spec: session compose inputs hash=" + session.composed_inputs_hash + ", robot cache '" +
	                session.robot_cache_path + "', world '" + session.world_path + "'");
	std::lock_guard<std::mutex> lock(world_reload_mutex_);
	world_reload_session_ = std::move(session);
}

bool StudioControlBackend::HasWorldReloadSession() const
{
	std::lock_guard<std::mutex> lock(world_reload_mutex_);
	return world_reload_session_.has_value();
}

mjSpec *StudioControlBackend::ComposeLiveSpec(std::string &error)
{
	std::function<std::string()> hash_inputs;
	std::function<mjSpec *()> compose_spec;
	std::string expected_hash;
	{
		std::lock_guard<std::mutex> lock(world_reload_mutex_);
		if (world_reload_session_.has_value()) {
			hash_inputs   = world_reload_session_->hash_compose_inputs;
			compose_spec  = world_reload_session_->compose_spec;
			expected_hash = world_reload_session_->composed_inputs_hash;
		}
	}
	if (!hash_inputs || !compose_spec) {
		// Not an error: a model without a session simply has no spec to give.
		ControlLogDebug("Lazy Spec: no description bundle session, nothing to rebuild the spec from");
		return nullptr;
	}
	try {
		const std::string current_hash = hash_inputs();
		ControlLogDebug("Lazy Spec: compose inputs hash=" + current_hash + ", hash at load=" + expected_hash);
		if (current_hash != expected_hash) {
			error = "The robot cache or world file changed since the model was loaded, so a spec rebuilt from them would "
			        "not describe it. Reload world or reload the model first.";
			ControlLogDebug("Lazy Spec: hash mismatch, no spec attached");
			return nullptr;
		}
		const auto start = std::chrono::steady_clock::now();
		mjSpec *spec     = compose_spec();
		ControlLogDebug(
		    "Lazy Spec: rebuilt in " +
		    std::to_string(
		        std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start).count()) +
		    " ms");
		return spec;
	} catch (const std::exception &e) {
		error = std::string("Could not rebuild the spec: ") + e.what();
		ControlLogDebug("Lazy Spec: " + error);
		return nullptr;
	}
}

void StudioControlBackend::ControlRequestReloadWorld()
{
	if (in_physics_callback) {
		throw std::logic_error("Reload world cannot run inside a physics callback: it waits for the physics thread");
	}
	std::function<std::string()> compose_world;
	std::function<std::string()> hash_inputs;
	bool has_session = false;
	{
		std::lock_guard<std::mutex> lock(world_reload_mutex_);
		has_session = world_reload_session_.has_value();
		if (has_session) {
			compose_world = world_reload_session_->compose_world;
			hash_inputs   = world_reload_session_->hash_compose_inputs;
		}
	}
	if (!has_session) {
		// A model loaded from a plain file has no world to recompose; the stock reload is the nearest equivalent.
		ControlLogWarn("Reload world: no description bundle session, doing a stock reload of the model file instead");
		ControlRequestReload();
		return;
	}
	RunWorldReload(compose_world, hash_inputs, std::nullopt);
}

void StudioControlBackend::ControlRequestReloadWorldFromPath(const std::string &world_path,
                                                             const std::optional<WorldPlacement> &placement)
{
	if (in_physics_callback) {
		throw std::logic_error("Reload world cannot run inside a physics callback: it waits for the physics thread");
	}
	std::error_code ignored;
	if (!std::filesystem::is_regular_file(world_path, ignored)) {
		throw std::invalid_argument("Reload world needs the path of an existing world file, got '" + world_path +
		                            "' (MJCF text is not accepted)");
	}
	std::optional<WorldPlacement> normalized = placement;
	if (normalized.has_value()) {
		double norm_sq = 0;
		for (const mjtNum v : normalized->pos) {
			if (!std::isfinite(v)) {
				throw std::invalid_argument("Reload world placement position must be finite");
			}
		}
		for (const mjtNum v : normalized->quat) {
			if (!std::isfinite(v)) {
				throw std::invalid_argument("Reload world placement orientation must be finite");
			}
			norm_sq += v * v;
		}
		if (norm_sq < 1e-12) {
			throw std::invalid_argument("Reload world placement orientation is a zero quaternion");
		}
		const double inverse_norm = 1.0 / std::sqrt(norm_sq);
		for (mjtNum &v : normalized->quat) {
			v *= inverse_norm;
		}
	}

	std::function<WorldReloadSession(const std::string &, const std::optional<WorldPlacement> &)> for_world;
	{
		std::lock_guard<std::mutex> lock(world_reload_mutex_);
		if (world_reload_session_.has_value()) {
			for_world = world_reload_session_->for_world;
		}
	}
	if (!for_world) {
		throw std::logic_error("Reload world to another world needs a description bundle session that can compose its "
		                       "robot into a different world; this host has none");
	}
	// Builds the session the host switches to on success; the stored one stays untouched until then.
	WorldReloadSession next = for_world(world_path, normalized);
	auto compose_world      = next.compose_world;
	auto hash_inputs        = next.hash_compose_inputs;
	RunWorldReload(compose_world, hash_inputs, std::move(next));
}

void StudioControlBackend::RunWorldReload(const std::function<std::string()> &compose_world,
                                          const std::function<std::string()> &hash_inputs,
                                          std::optional<WorldReloadSession> replacement)
{
	{
		std::lock_guard<std::mutex> lock(queue_mutex_);
		if (closed_) {
			throw std::logic_error("Studio host has shut down");
		}
	}

	// Hashed before composing: an edit in between leaves a stale digest, which later fails loud instead of matching.
	const std::string inputs_hash = hash_inputs ? hash_inputs() : std::string();
	// Heavy (world parse, robot attach, compile): never on Studio's physics thread.
	const std::string composed = compose_world();
	const struct RemoveComposed
	{
		const std::string &path;
		~RemoveComposed() { std::remove(path.c_str()); }
	} remove_composed{ composed };

	auto swap         = std::make_shared<WorldSwap>();
	swap->inputs_hash = inputs_hash;
	swap->replacement = std::move(replacement);
	{
		std::ifstream in(composed, std::ios::binary | std::ios::ate);
		const std::streamoff size = in ? static_cast<std::streamoff>(in.tellg()) : 0;
		swap->mjb.resize(static_cast<std::size_t>(size > 0 ? size : 0));
		in.seekg(0);
		if (swap->mjb.empty() || !in.read(reinterpret_cast<char *>(swap->mjb.data()), size)) {
			throw std::runtime_error("Reload world: cannot read the composed model '" + composed + "'");
		}
	}
	auto outcome = swap->outcome.get_future();

	std::shared_ptr<WorldSwap> superseded;
	{
		std::lock_guard<std::mutex> queue_lock(queue_mutex_);
		if (closed_) {
			throw std::logic_error("Studio host has shut down");
		}
		std::lock_guard<std::mutex> lock(world_reload_mutex_);
		superseded          = std::move(pending_world_swap_);
		pending_world_swap_ = swap;
	}
	if (superseded) {
		superseded->outcome.set_value("a newer Reload world request replaced this one before Studio installed it");
	}

	if (outcome.wait_for(kModelSwapTimeout) != std::future_status::ready && !swap->claimed.exchange(true)) {
		{
			std::lock_guard<std::mutex> lock(world_reload_mutex_);
			if (pending_world_swap_ == swap) {
				pending_world_swap_.reset();
			}
		}
		throw std::runtime_error("Timed out waiting for the Studio physics thread to install the reloaded world; the "
		                         "prior model is kept and the swap is cancelled");
	}
	const std::string error = outcome.get();
	if (!error.empty()) {
		throw std::runtime_error("Reload world refused, prior model kept: " + error);
	}
}

bool StudioControlBackend::TakeWorldSwap(std::vector<std::byte> &mjb)
{
	std::lock_guard<std::mutex> lock(world_reload_mutex_);
	if (!pending_world_swap_) {
		return false;
	}
	auto swap = std::move(pending_world_swap_);
	pending_world_swap_.reset();
	if (swap->claimed.exchange(true)) {
		return false; // the caller timed out and cancelled it
	}
	mjb                   = std::move(swap->mjb);
	in_flight_world_swap_ = std::move(swap);
	return true;
}

void StudioControlBackend::FinishModelSwap(const char *error)
{
	std::shared_ptr<WorldSwap> swap;
	{
		std::lock_guard<std::mutex> lock(world_reload_mutex_);
		swap = std::move(in_flight_world_swap_);
		in_flight_world_swap_.reset();
		// The installed model replaced the one the session's digest described; the app has dropped that model's spec.
		if (swap && error == nullptr && swap->replacement.has_value()) {
			world_reload_session_                       = std::move(swap->replacement);
			world_reload_session_->composed_inputs_hash = swap->inputs_hash;
			ControlLogDebug("Reload world installed, session now composes world '" + world_reload_session_->world_path +
			                "', compose inputs hash=" + swap->inputs_hash);
		} else if (swap && error == nullptr && world_reload_session_.has_value() && !swap->inputs_hash.empty()) {
			world_reload_session_->composed_inputs_hash = swap->inputs_hash;
			ControlLogDebug("Lazy Spec: Reload world installed, compose inputs hash=" + swap->inputs_hash);
		}
	}
	if (swap) {
		// A reload world is a reload to a client counting them, though it never passes Studio's own model load.
		if (error == nullptr) {
			load_count_.fetch_add(1);
		}
		swap->outcome.set_value(error != nullptr ? std::string(error) : std::string());
	}

	std::shared_ptr<AttachRequest> attach;
	std::string plugin_failures;
	{
		std::lock_guard<std::mutex> lock(attach_mutex_);
		attach = std::move(in_flight_attach_);
		in_flight_attach_.reset();
		plugin_failures = std::move(in_flight_attach_plugin_failures_);
		in_flight_attach_plugin_failures_.clear();
	}
	if (attach) {
		// Released here, on the physics thread: the caller must never be the last to hold a spec Studio compiled from.
		attach->child.reset();
		if (error != nullptr) {
			attach->outcome.set_value(std::string(error));
		} else if (!plugin_failures.empty()) {
			attach->outcome.set_value(std::move(plugin_failures));
		} else {
			attach->outcome.set_value(std::string());
		}
	}
}

bool StudioControlBackend::HasInFlightAttach()
{
	std::lock_guard<std::mutex> lock(attach_mutex_);
	return in_flight_attach_ != nullptr;
}

void StudioControlBackend::RecordInFlightAttachPluginFailures(std::string message)
{
	std::lock_guard<std::mutex> lock(attach_mutex_);
	in_flight_attach_plugin_failures_ = std::move(message);
}

void StudioControlBackend::ControlRequestShutdown()
{
	control_state_.RequestShutdown();
}

int StudioControlBackend::ControlOperationalStatus()
{
	return load_in_flight_.load() ? 1 : 0;
}

void StudioControlBackend::OnModelInstalled(const std::string &path)
{
	{
		std::lock_guard<std::mutex> lock(model_path_mutex_);
		model_path_ = path;
	}
	load_count_.fetch_add(1);
}

HostLoadInfo StudioControlBackend::ControlHostLoadInfo() const
{
	HostLoadInfo info;
	{
		std::lock_guard<std::mutex> lock(model_path_mutex_);
		info.model_path = model_path_;
	}
	info.load_count                = load_count_.load();
	info.measured_real_time_factor = measured_real_time_factor_.load();
	return info;
}

std::size_t StudioControlBackend::ControlMaxModelStringLength() const
{
	return kMaxModelStringLength;
}

void StudioControlBackend::FinishLoad(bool ok, std::string error)
{
	if (!load_in_flight_.load()) {
		return;
	}
	{
		std::lock_guard<std::mutex> lock(load_result_mutex_);
		load_ok_    = ok;
		load_error_ = std::move(error);
	}
	load_awaiting_bind_.store(false);
	load_in_flight_.store(false);
}

void StudioControlBackend::ControlQueueModelStringLoad(const std::string &model)
{
	if (in_physics_callback) {
		throw std::logic_error("A model load cannot start inside a physics callback: it waits for the physics thread");
	}
	if (port_.load() == nullptr) {
		throw std::logic_error("A model load needs a running Studio host");
	}
	bool idle = false;
	if (!load_in_flight_.compare_exchange_strong(idle, true)) {
		throw std::runtime_error("A model load is already in flight");
	}
	{
		std::lock_guard<std::mutex> lock(load_result_mutex_);
		load_ok_    = false;
		load_error_ = "the model load is still in flight";
	}
	load_awaiting_bind_.store(false);

	mujoco::studio::SimControl::ModelSource source;
	std::string error;
	if (model.empty()) {
		error = "an empty model is a reload request, not a model load";
	} else {
		(IsModelPath(model) ? source.path : source.xml) = model;
		error                                           = CheckModelLoads(source);
	}
	if (!error.empty()) {
		ControlLogError("Model load refused, prior model kept: " + error);
		FinishLoad(false, std::move(error));
		return;
	}
	try {
		// Not awaited: the status reports progress, and Studio only runs the request in its next update.
		Submit([this, source = std::move(source)](mujoco::studio::SimControl &port) mutable {
			port.RequestLoad(std::move(source), [this](std::string result) { OnLoadDone(std::move(result)); });
		});
	} catch (const std::exception &e) {
		FinishLoad(false, e.what());
		throw;
	}
}

void StudioControlBackend::OnLoadDone(std::string error)
{
	if (!load_in_flight_.load()) {
		return;
	}
	if (!error.empty()) {
		ControlLogError("Model load failed: " + error);
	} else {
		// A full-model load replaces the world and robot the session composed, so a later empty Reload world must not
		// rebuild them; with no session it falls back to a stock reload of the model just loaded.
		std::lock_guard<std::mutex> lock(world_reload_mutex_);
		if (world_reload_session_.has_value()) {
			ControlLogDebug("Model load installed, ending the world reload session it replaced");
			world_reload_session_.reset();
		}
	}
	// Studio installs a new model either way (the loaded one, or its empty model after a failure), so the load ends at
	// the next OnModelBound and not before.
	{
		std::lock_guard<std::mutex> lock(load_result_mutex_);
		load_ok_    = error.empty();
		load_error_ = std::move(error);
	}
	load_awaiting_bind_.store(true);
}

bool StudioControlBackend::ControlLoadResult(char *load_error, int error_sz)
{
	std::lock_guard<std::mutex> lock(load_result_mutex_);
	const bool in_flight = load_in_flight_.load();
	if (load_error != nullptr && error_sz > 0) {
		std::snprintf(load_error, static_cast<std::size_t>(error_sz), "%s", load_error_.c_str());
	}
	return !in_flight && load_ok_;
}

std::string StudioControlBackend::AttachChild(SpecPtr child, const std::string &parent_name)
{
	if (parent_name.empty()) {
		const std::string message = "Attach needs a non-empty parent name: a body, a frame, or \"world\"";
		ControlLogError(message);
		throw std::runtime_error(message);
	}
	auto request         = std::make_shared<AttachRequest>();
	request->root_name   = AttachRootName(*child);
	request->parent_name = parent_name;
	request->child       = std::move(child);
	RunAttach(request);
	return request->root_name;
}

std::string StudioControlBackend::ControlAttachFromString(const std::string &mjcf, const std::string &parent_name)
{
	if (in_physics_callback) {
		throw std::logic_error("Attach cannot run inside a physics callback: it waits for the physics thread");
	}
	char parse_error[1000] = "";
	SpecPtr child(mj_parseXMLString(mjcf.c_str(), nullptr, parse_error, sizeof(parse_error)), &mj_deleteSpec);
	if (!child) {
		const std::string message = std::string("Attach: the MJCF does not parse: ") + parse_error;
		ControlLogError(message);
		throw std::runtime_error(message);
	}
	return AttachChild(std::move(child), parent_name);
}

// A relative `path` is relative to the process's working directory. Assets the file names (meshes, textures) are
// read from the file's own directory, honouring its compiler meshdir/texturedir, and no mjVFS is involved. A missing
// file fails here; a missing asset fails when Studio compiles the staged spec. Either way the prior model is kept.
std::string StudioControlBackend::ControlAttachFromPath(const std::string &path, const std::string &parent_name)
{
	if (in_physics_callback) {
		throw std::logic_error("Attach cannot run inside a physics callback: it waits for the physics thread");
	}
	char parse_error[1000] = "";
	SpecPtr child(mj_parseXML(path.c_str(), nullptr, parse_error, sizeof(parse_error)), &mj_deleteSpec);
	if (!child) {
		const std::string message = "Attach: cannot load '" + path + "': " + parse_error;
		ControlLogError(message);
		throw std::runtime_error(message);
	}
	return AttachChild(std::move(child), parent_name);
}

// Studio attaches and later releases a copy, so the caller keeps owning `child` and may free it as soon as this
// returns; a refused attach leaves it untouched.
std::string StudioControlBackend::ControlAttachFromSpec(mjSpec *child, const std::string &parent_name)
{
	if (in_physics_callback) {
		throw std::logic_error("Attach cannot run inside a physics callback: it waits for the physics thread");
	}
	if (child == nullptr) {
		const std::string message = "Attach: the child spec is null";
		ControlLogError(message);
		throw std::runtime_error(message);
	}
	SpecPtr copy(mj_copySpec(child), &mj_deleteSpec);
	if (!copy) {
		const std::string message = std::string("Attach: cannot copy the child spec: ") + mjs_getError(child);
		ControlLogError(message);
		throw std::runtime_error(message);
	}
	return AttachChild(std::move(copy), parent_name);
}

void StudioControlBackend::RunAttach(const std::shared_ptr<AttachRequest> &request)
{
	auto outcome = request->outcome.get_future();
	{
		std::lock_guard<std::mutex> queue_lock(queue_mutex_);
		if (closed_) {
			throw std::logic_error("Studio host has shut down");
		}
		std::lock_guard<std::mutex> lock(attach_mutex_);
		pending_attaches_.push_back(request);
	}
	if (outcome.wait_for(kModelSwapTimeout) != std::future_status::ready) {
		{
			std::lock_guard<std::mutex> lock(attach_mutex_);
			const auto waiting = std::find(pending_attaches_.begin(), pending_attaches_.end(), request);
			if (waiting != pending_attaches_.end()) {
				pending_attaches_.erase(waiting);
				throw std::runtime_error(std::string("Timed out waiting for the Studio physics thread to ") +
				                         (request->detach ? "detach" :
				                          request->edit   ? "edit the spec" :
				                                            "attach") +
				                         "; the prior model is kept and the request is cancelled");
			}
		}
		// The physics thread already took it, so the decision is imminent and the child must stay alive until then.
	}
	const std::string error = outcome.get();
	if (!error.empty()) {
		const char *op = request->detach ? "Detach" : request->edit ? "Spec edit" : "Attach";
		// Plugin Load failures after a successful swap keep the installed model; compile/stage refusals keep prior.
		if (error.rfind("plugin load failed after model swap", 0) == 0) {
			throw std::runtime_error(std::string(op) + ": " + error);
		}
		throw std::runtime_error(std::string(op) + " refused, prior model kept: " + error);
	}
}

bool StudioControlBackend::TakeAttachRequest()
{
	std::lock_guard<std::mutex> lock(attach_mutex_);
	if (pending_attaches_.empty()) {
		return false;
	}
	in_flight_attach_ = std::move(pending_attaches_.front());
	pending_attaches_.pop_front();
	return true;
}

namespace {

/// Physics lock held: writes the live active flag of every named equality constraint into `stage`.
void CarryEqualityActive(const mjModel *model, const mjData *data, mjSpec &stage)
{
	// The swap maps joints and actuators by name, but the recompile restarts constraints at their spec value, which
	// would silently re-enable one that was switched off at runtime.
	if (model == nullptr || data == nullptr) {
		return;
	}
	for (mjsElement *element = mjs_firstElement(&stage, mjOBJ_EQUALITY); element != nullptr;
	     element             = mjs_nextElement(&stage, element)) {
		const mjString *name = mjs_getName(element);
		const char *text     = name != nullptr ? mjs_getString(name) : nullptr;
		if (text == nullptr || *text == '\0') {
			continue;
		}
		const int eq = mj_name2id(model, mjOBJ_EQUALITY, text);
		if (eq >= 0) {
			mjs_asEquality(element)->active = data->eq_active[eq];
		}
	}
}

} // namespace

mjSpec *StudioControlBackend::StageSpecChange(mjSpec *live_spec, std::vector<std::string> &removed_bodies)
{
	if (!in_flight_attach_) {
		throw std::logic_error("StageSpecChange needs a request taken by TakeAttachRequest");
	}
	const AttachRequest &request = *in_flight_attach_;
	SpecPtr stage(mj_copySpec(live_spec), &mj_deleteSpec);
	if (!stage) {
		throw std::runtime_error(std::string("cannot copy the live spec to stage the attach: ") +
		                         mjs_getError(live_spec));
	}
	CarryEqualityActive(model_.load(), data_.load(), *stage);
	if (request.edit) {
		// The edit throws before it changes anything, so the untouched stage is deleted normally.
		request.edit(*stage);
		return stage.release();
	}
	if (request.detach) {
		const std::string &name = request.detach_body;
		// The world body is not a body of the robot or its objects: deleting it would empty the model.
		mjsBody *body = name.empty() || name == "world" ? nullptr : mjs_findBody(stage.get(), name.c_str());
		if (body == nullptr) {
			throw std::runtime_error("body '" + name + "' does not exist in the model");
		}
		if (mjs_delete(stage.get(), body->element) != 0) {
			const std::string why = mjs_getError(stage.get());
			// Same stance as a rejected attach: the stage may be half-modified, so leak it.
			stage.release();
			throw std::runtime_error("MuJoCo rejected the removal of body '" + name + "': " + why);
		}
		removed_bodies.push_back(name);
		return stage.release();
	}
	mjsElement *parent = ResolveAttachParent(stage.get(), request.parent_name);
	if (parent == nullptr) {
		throw std::runtime_error("parent '" + request.parent_name + "' is neither a body nor a frame of the model");
	}
	for (const mjtObj type : kNamespacedTypes) {
		for (mjsElement *e = mjs_firstElement(request.child.get(), type); e != nullptr;
		     e             = mjs_nextElement(request.child.get(), e)) {
			const std::string name = mjs_getString(mjs_getName(e));
			// Every spec has a world body; the child's is not attached by name.
			if (name.empty() || (type == mjOBJ_BODY && name == "world")) {
				continue;
			}
			if (mjs_findElement(stage.get(), type, name.c_str()) != nullptr) {
				throw std::runtime_error("name '" + name + "' of the attached MJCF is already used in the model");
			}
		}
	}
	if (mjs_attach(parent, request.child->element, "", "") == nullptr) {
		const std::string why = mjs_getError(stage.get());
		// A rejected attach can leave the stage half-modified, and deleting such a spec is not safe: leak it.
		stage.release();
		throw std::runtime_error("MuJoCo rejected the attachment: " + why);
	}
	return stage.release();
}

void StudioControlBackend::ControlDetachBody(const std::string &body_name)
{
	if (in_physics_callback) {
		throw std::logic_error("Detach cannot run inside a physics callback: it waits for the physics thread");
	}
	auto request         = std::make_shared<AttachRequest>();
	request->detach      = true;
	request->detach_body = body_name;
	RunAttach(request);
}

void StudioControlBackend::ControlEditSpec(const std::function<void(mjSpec &)> &edit)
{
	if (in_physics_callback) {
		throw std::logic_error("A spec edit cannot run inside a physics callback: it waits for the physics thread");
	}
	if (!edit) {
		throw std::invalid_argument("A spec edit needs an edit function");
	}
	auto request  = std::make_shared<AttachRequest>();
	request->edit = edit;
	RunAttach(request);
}

void StudioControlBackend::ControlReadModel(const std::function<void(const mjModel &, const mjData &)> &read)
{
	ControlWithPhysicsLock([&]() {
		const mjModel *model = model_.load();
		const mjData *data   = data_.load();
		if (model == nullptr || data == nullptr) {
			throw std::runtime_error("Studio has no bound model right now (loading or empty)");
		}
		read(*model, *data);
	});
}

void StudioControlBackend::ControlSetRealTimeFactor(double factor)
{
	if (in_physics_callback) {
		throw std::logic_error("The real-time factor cannot be set inside a physics callback: it waits for the "
		                       "physics thread");
	}
	SetRealTimeFactor(factor);
}

double StudioControlBackend::ControlRealTimeFactor() const
{
	return RealTimeFactor();
}

void StudioControlBackend::ControlLogDebug(const std::string &message)
{
	if (log_debug_) {
		log_debug_(message);
	}
}

void StudioControlBackend::ControlLogWarn(const std::string &message)
{
	std::fprintf(stderr, "%s WARN: %s\n", kLogPrefix, message.c_str());
}

void StudioControlBackend::ControlLogError(const std::string &message)
{
	std::fprintf(stderr, "%s ERROR: %s\n", kLogPrefix, message.c_str());
}

} // namespace mujoco_nexus::studio
