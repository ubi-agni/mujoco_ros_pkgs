#include <mujoco_nexus/studio/control_api_service.hpp>

#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/plugin_control_api.hpp>
#include <mujoco_nexus/world_placement.hpp>

#include <algorithm>
#include <cmath>
#include <exception>
#include <filesystem>
#include <limits>
#include <locale>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <utility>

namespace mujoco_nexus::studio {

namespace {

// Eval mode makes the admin hash a gate on every request that changes the simulation.
bool Authorized(middleware::MiddlewareCore &core, const std::string &admin_hash)
{
	return !core.eval_mode() || core.VerifyAdminHash(admin_hash);
}

ServiceOutcome Refused(std::string message)
{
	ServiceOutcome outcome;
	outcome.message = std::move(message);
	return outcome;
}

ServiceOutcome InvalidArgument(std::string message)
{
	auto outcome   = Refused(std::move(message));
	outcome.reason = ServiceOutcome::Reason::kInvalidArgument;
	return outcome;
}

ServiceOutcome Applied()
{
	ServiceOutcome outcome;
	outcome.success = true;
	return outcome;
}

ServiceOutcome UnauthorizedOutcome(const char *request)
{
	auto outcome   = Refused(std::string("Unauthorized ") + request + " request: wrong admin_hash");
	outcome.reason = ServiceOutcome::Reason::kUnauthorized;
	return outcome;
}

// Services whose request has no admin_hash field cannot pass the eval mode gate, so eval mode refuses them rather
// than letting any client through.
ServiceOutcome NoHashRefusal(const char *request)
{
	auto outcome   = Refused(std::string("The ") + request +
	                         " request is refused in eval mode: it carries no admin_hash to authorize it");
	outcome.reason = ServiceOutcome::Reason::kUnauthorized;
	return outcome;
}

template <typename Array>
bool AllFinite(const Array &values)
{
	return std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); });
}

// The Core errors a request can raise are all std::exception; anything else is a bug and must propagate.
template <typename Fn>
ServiceOutcome Guarded(Fn &&fn)
{
	try {
		return fn();
	} catch (const std::invalid_argument &e) {
		auto outcome   = Refused(e.what());
		outcome.reason = ServiceOutcome::Reason::kInvalidArgument;
		return outcome;
	} catch (const std::exception &e) {
		return Refused(e.what());
	}
}

// The message of a failed result built from an exception.
template <typename Result>
Result FailedWith(const std::exception &e)
{
	Result result;
	result.success = false;
	result.message = e.what();
	return result;
}

bool ValidPose(const Pose &pose, std::string &why)
{
	const Quaternion &q = pose.orientation;
	if (!AllFinite(pose.position) || !q.AllFinite() || !(q.Norm() > 0.0)) {
		why = "the pose must be finite with a non-zero orientation";
		return false;
	}
	return true;
}

// MuJoCo orders a quaternion w x y z; this is the only place that knows it.
std::array<double, 4> ToMujocoQuat(const Quaternion &q)
{
	return { q.w(), q.x(), q.y(), q.z() };
}

Quaternion FromMujocoQuat(const double *wxyz)
{
	return Quaternion::FromWXYZ(wxyz[0], wxyz[1], wxyz[2], wxyz[3]);
}

std::array<double, 7> ToMujocoPose(const Pose &pose)
{
	const auto quat = ToMujocoQuat(pose.orientation);
	return { pose.position[0], pose.position[1], pose.position[2], quat[0], quat[1], quat[2], quat[3] };
}

Pose FromMujocoPose(const double *pose)
{
	Pose result;
	result.position    = { pose[0], pose[1], pose[2] };
	result.orientation = FromMujocoQuat(pose + 3);
	return result;
}

bool IsWorldFrame(const std::string &frame)
{
	return frame.empty() || frame == "world";
}

constexpr std::size_t kLoadErrorLength = 1024;

} // namespace

ServiceOutcome HandleSetPause(middleware::MiddlewareCore &core, bool paused, const std::string &admin_hash)
{
	return Guarded([&] {
		// Only pausing is gated, as everywhere else: unpausing a host an authorized client paused is not an escape.
		if (paused && !Authorized(core, admin_hash)) {
			return UnauthorizedOutcome("pause");
		}
		return core.TogglePaused(paused, admin_hash) ? Applied() : Refused("The pause request was refused by the host");
	});
}

ServiceOutcome HandleReset(middleware::MiddlewareCore &core)
{
	return Guarded([&] {
		if (!Authorized(core, "")) {
			return NoHashRefusal("reset");
		}
		return core.RequestReset() ? Applied() : Refused("The reset request was refused by the host; see the host log");
	});
}

ServiceOutcome HandleShutdown(middleware::MiddlewareCore &core)
{
	return Guarded([&] {
		if (!Authorized(core, "")) {
			return NoHashRefusal("shutdown");
		}
		return core.RequestShutdown("") ? Applied() : Refused("The shutdown request was refused by the host");
	});
}

ServiceOutcome HandleReset(middleware::MiddlewareCore &core, const std::string &admin_hash)
{
	return Guarded([&] {
		if (!Authorized(core, admin_hash)) {
			return UnauthorizedOutcome("reset");
		}
		return core.RequestReset() ? Applied() : Refused("The reset request was refused by the host; see the host log");
	});
}

ServiceOutcome HandleShutdown(middleware::MiddlewareCore &core, const std::string &admin_hash)
{
	return Guarded([&] {
		if (!Authorized(core, admin_hash)) {
			return UnauthorizedOutcome("shutdown");
		}
		return core.RequestShutdown(admin_hash) ? Applied() : Refused("The shutdown request was refused by the host");
	});
}

ServiceOutcome HandleReload(middleware::MiddlewareCore &core, const std::string &model, const std::string &admin_hash)
{
	return Guarded([&] {
		if (!Authorized(core, admin_hash)) {
			return UnauthorizedOutcome("reload");
		}
		if (model.empty()) {
			return core.RequestReload() ? Applied() :
			                              Refused("The reload request was refused by the host; see the host log");
		}
		char error[kLoadErrorLength] = { 0 };
		if (core.LoadModelFromString(model, error, static_cast<int>(sizeof(error)))) {
			return Applied();
		}
		return Refused(error[0] != '\0' ? std::string(error) : "The model was not loaded; see the host log");
	});
}

ServiceOutcome HandleReloadWorld(middleware::MiddlewareCore &core, const std::string &model,
                                 const std::string &admin_hash, bool set_pose, const Pose &pose)
{
	return Guarded([&] {
		if (!Authorized(core, admin_hash)) {
			return UnauthorizedOutcome("reload_world");
		}
		if (model.empty()) {
			if (set_pose) {
				return Refused("set_pose needs a world path: an empty model rebuilds the session's world unchanged");
			}
			return core.RequestReloadWorld() ?
			           Applied() :
			           Refused("The reload_world request was refused by the host; see the host log");
		}
		// The session rebuilds from the world file again and again, so MJCF text has no stable source to rebuild from.
		std::error_code ignored;
		if (!std::filesystem::is_regular_file(model, ignored)) {
			return Refused("reload_world takes the path of an existing world file, not MJCF text or a missing file");
		}
		std::optional<WorldPlacement> placement;
		if (set_pose) {
			std::string why;
			if (!ValidPose(pose, why)) {
				return Refused("reload_world: " + why);
			}
			const auto quat = ToMujocoQuat(pose.orientation);
			placement       = WorldPlacement{ { pose.position[0], pose.position[1], pose.position[2] },
				                               { quat[0], quat[1], quat[2], quat[3] } };
		}
		return core.RequestReloadWorldFromPath(model, placement) ?
		           Applied() :
		           Refused("The reload_world request was refused by the host; see the host log");
	});
}

ServiceOutcome HandleSetRealTimeFactor(middleware::MiddlewareCore &core, double factor, const std::string &admin_hash)
{
	return Guarded([&] {
		// PluginControlApi leaves the hash to the adapter that exposes the request remotely: this is that adapter.
		if (!Authorized(core, admin_hash)) {
			return UnauthorizedOutcome("real-time factor");
		}
		PluginControlApi api(core);
		api.SetRealTimeFactor(factor);
		return Applied();
	});
}

ServiceOutcome HandleLoadInitialJointStates(middleware::MiddlewareCore &core, const InitialJointStates &states)
{
	return Guarded([&] {
		if (!Authorized(core, "")) {
			return NoHashRefusal("load_initial_joint_states");
		}
		core.LoadInitialJointStates(states);
		return Applied();
	});
}

ServiceOutcome HandleSetGravity(middleware::MiddlewareCore &core, const std::array<double, 3> &gravity,
                                const std::string &admin_hash)
{
	return Guarded([&] {
		if (!Authorized(core, admin_hash)) {
			return UnauthorizedOutcome("gravity");
		}
		if (!AllFinite(gravity)) {
			return InvalidArgument("gravity must be finite");
		}
		std::ostringstream value;
		value.imbue(std::locale::classic());
		value.precision(17);
		value << gravity[0] << ' ' << gravity[1] << ' ' << gravity[2];
		const auto result = core.ApplyRuntimeOptions({ { "gravity", value.str() } });
		if (!result.ok()) {
			// A named field is an argument the Runtime Options refused; no field is a host failure.
			return result.error->field.empty() ? Refused(result.error->message) :
			                                     InvalidArgument(result.error->field + ": " + result.error->message);
		}
		return Applied();
	});
}

GravityResult HandleGetGravity(middleware::MiddlewareCore &core, const std::string &admin_hash)
{
	try {
		GravityResult result;
		if (!Authorized(core, admin_hash)) {
			static_cast<ServiceOutcome &>(result) = UnauthorizedOutcome("gravity");
			return result;
		}
		const auto options = core.GetRuntimeOptions();
		if (!options.ok()) {
			result.message = options.error->message;
			return result;
		}
		result.success = true;
		result.gravity = options.effective->gravity;
		return result;
	} catch (const std::exception &e) {
		return FailedWith<GravityResult>(e);
	}
}

ServiceOutcome HandleSetBodyState(middleware::MiddlewareCore &core, const BodyStateRequest &request,
                                  const std::string &admin_hash)
{
	return Guarded([&] {
		// Only the world frame: a transform from another frame needs a transform tree the Studio host does not have, and
		// silently reading the pose as a world pose would move the body somewhere else.
		if (request.set_pose && !IsWorldFrame(request.pose_frame)) {
			return Refused("The pose is given in frame '" + request.pose_frame +
			               "', which the Studio host cannot transform; give it in 'world'");
		}
		if (request.set_twist && !IsWorldFrame(request.twist_frame)) {
			return Refused("The twist is given in frame '" + request.twist_frame +
			               "', which the Studio host cannot transform; give it in 'world'");
		}
		BodyStateEdit edit;
		edit.body = request.name;
		if (request.set_pose) {
			edit.pose = ToMujocoPose(request.pose);
		}
		if (request.set_twist) {
			edit.twist = request.twist;
		}
		if (request.set_mass) {
			edit.mass = request.mass;
		}
		edit.reset_qpos = request.reset_qpos;
		core.SetBodyState(edit, admin_hash);
		return Applied();
	});
}

BodyStateResult HandleGetBodyState(middleware::MiddlewareCore &core, const std::string &name,
                                   const std::string &admin_hash)
{
	try {
		const auto state = core.GetBodyState(name, admin_hash);
		BodyStateResult result;
		result.success = true;
		result.name    = state.name;
		result.pose    = FromMujocoPose(state.pose.data());
		result.twist   = state.twist;
		result.mass    = state.mass;
		return result;
	} catch (const std::exception &e) {
		return FailedWith<BodyStateResult>(e);
	}
}

ServiceOutcome HandleSetGeomProperties(middleware::MiddlewareCore &core, const GeomPropertiesRequest &request,
                                       const std::string &admin_hash)
{
	return Guarded([&] {
		GeomPropertiesEdit edit;
		edit.geom = request.name;
		if (request.set_type) {
			edit.type = request.type;
		}
		if (request.set_mass) {
			edit.body_mass = request.body_mass;
		}
		if (request.set_friction) {
			edit.friction = request.friction;
		}
		if (request.set_size) {
			edit.size = request.size;
		}
		core.SetGeomProperties(edit, admin_hash);
		return Applied();
	});
}

GeomPropertiesResult HandleGetGeomProperties(middleware::MiddlewareCore &core, const std::string &geom_name,
                                             const std::string &admin_hash)
{
	try {
		const auto properties = core.GetGeomProperties(geom_name, admin_hash);
		GeomPropertiesResult result;
		result.success   = true;
		result.name      = geom_name;
		result.type      = properties.type;
		result.body_mass = properties.body_mass;
		result.friction  = properties.friction;
		result.size      = properties.size;
		return result;
	} catch (const std::exception &e) {
		return FailedWith<GeomPropertiesResult>(e);
	}
}

namespace {

constexpr int kEqWeld    = 1;
constexpr int kEqConnect = 0;
constexpr int kEqJoint   = 2;
constexpr int kEqTendon  = 3;

// The legacy services reported a batch as one answer: which part failed, and whether anything went through.
ServiceOutcome BatchOutcome(const std::string &failures, std::size_t attempted, std::size_t failed, const char *verb,
                            const char *past)
{
	if (attempted == 0) {
		return Refused("No constraints provided in request");
	}
	if (failed == 0) {
		return Applied();
	}
	return Refused(failures + (failed == attempted ? std::string("Could not ") + verb + " any constraints" :
	                                                 std::string("Not all constraints could be ") + past));
}

} // namespace

ServiceOutcome HandleSetEqConstraints(middleware::MiddlewareCore &core, const std::vector<EqParameters> &parameters,
                                      const std::string &admin_hash)
{
	std::string failures;
	std::size_t failed = 0;
	for (const auto &p : parameters) {
		try {
			EqConstraintEdit edit;
			edit.name          = p.name;
			edit.type          = p.type;
			edit.active        = p.active;
			edit.solver_params = p.solver;
			if (!p.element1.empty()) {
				edit.element1 = p.element1;
			}
			if (!p.element2.empty()) {
				edit.element2 = p.element2;
			}
			// A field the type has no use for is refused by the Core, so only the type's own fields are sent: the message
			// carries all of them, whatever the type.
			if (p.type == kEqWeld) {
				edit.torquescale = p.torquescale;
				edit.anchor      = p.anchor;
				edit.relpose     = ToMujocoPose(p.relpose);
			} else if (p.type == kEqConnect) {
				edit.anchor = p.anchor;
			} else if (p.type == kEqJoint || p.type == kEqTendon) {
				if (p.polycoef.empty() || p.polycoef.size() > 5) {
					throw std::invalid_argument("polycoef needs 1 to 5 coefficients, got " +
					                            std::to_string(p.polycoef.size()));
				}
				std::array<double, 5> coefficients{};
				std::copy(p.polycoef.begin(), p.polycoef.end(), coefficients.begin());
				edit.polycoef = coefficients;
			}
			core.SetEqConstraint(edit, admin_hash);
		} catch (const std::exception &e) {
			++failed;
			failures += "'" + p.name + "': " + e.what() + "\n";
		}
	}
	return BatchOutcome(failures, parameters.size(), failed, "set", "set");
}

EqConstraintsResult HandleGetEqConstraints(middleware::MiddlewareCore &core, const std::vector<std::string> &names,
                                           const std::string &admin_hash)
{
	EqConstraintsResult result;
	std::string failures;
	std::size_t failed = 0;
	for (const auto &name : names) {
		try {
			const auto eq = core.GetEqConstraint(name, admin_hash);
			EqParameters p;
			p.name        = name;
			p.type        = eq.type;
			p.active      = eq.active;
			p.solver      = eq.solver_params;
			p.element1    = eq.element1;
			p.element2    = eq.element2;
			p.torquescale = eq.torquescale;
			p.anchor      = eq.anchor;
			p.relpose     = FromMujocoPose(eq.relpose.data());
			p.polycoef.assign(eq.polycoef.begin(), eq.polycoef.end());
			result.parameters.push_back(std::move(p));
		} catch (const std::exception &e) {
			++failed;
			failures += "'" + name + "': " + e.what() + "\n";
		}
	}
	// A read of nothing is no failure to report: the answer is simply empty.
	if (names.empty()) {
		result.success = true;
		return result;
	}
	static_cast<ServiceOutcome &>(result) = BatchOutcome(failures, names.size(), failed, "fetch", "fetched");
	return result;
}

SimInfoResult HandleGetSimInfo(middleware::MiddlewareCore &core)
{
	try {
		SimInfoResult result;
		result.success = true;
		result.info    = core.GetSimulationInfo();
		return result;
	} catch (const std::exception &e) {
		return FailedWith<SimInfoResult>(e);
	}
}

LoadingStateResult HandleGetLoadingState(middleware::MiddlewareCore &core)
{
	try {
		LoadingStateResult result;
		result.success     = true;
		result.value       = core.OperationalStatus();
		result.description = OperationalStatusDescription(result.value);
		return result;
	} catch (const std::exception &e) {
		return FailedWith<LoadingStateResult>(e);
	}
}

PluginStatsResult HandleGetPluginStats(middleware::MiddlewareCore &core)
{
	try {
		PluginStatsResult result;
		result.success = true;
		result.stats   = core.PluginStatistics();
		return result;
	} catch (const std::exception &e) {
		return FailedWith<PluginStatsResult>(e);
	}
}

namespace {

constexpr auto kStepPollInterval = std::chrono::milliseconds(2);

StepResult StepFailure(StepResult::Status status, std::string message, unsigned steps_left)
{
	StepResult result;
	result.status     = status;
	result.message    = std::move(message);
	result.steps_left = steps_left;
	return result;
}

} // namespace

StepResult HandleStep(middleware::MiddlewareCore &core, unsigned num_steps,
                      const std::function<bool()> &cancel_requested, const std::function<void(unsigned)> &feedback)
{
	try {
		const auto request = core.RequestManualStepsWithToken(
		    static_cast<int>(std::min<unsigned>(num_steps, static_cast<unsigned>(std::numeric_limits<int>::max()))));
		if (!request.accepted) {
			// A cancel that wins the race against admission is a cancel, not a refusal by the host.
			if (cancel_requested()) {
				return StepFailure(StepResult::Status::kCancelled, "Manual step request cancelled before it started", 0);
			}
			return StepFailure(StepResult::Status::kRejected,
			                   "Manual step request rejected: no active model or an incompatible control request is "
			                   "pending",
			                   0);
		}
		// Polled rather than waited on: a client's cancel and a host shutdown must not wait for a step that is not
		// coming.
		unsigned last_reported = std::numeric_limits<unsigned>::max();
		unsigned pending       = num_steps;
		for (;;) {
			const auto snapshot = core.GetManualStepSnapshot(request.token);
			if (snapshot.status != ManualStepTerminalStatus::kPending) {
				const bool completed = snapshot.status == ManualStepTerminalStatus::kCompleted;
				const unsigned left  = completed ? 0u : pending;
				feedback(left);
				core.AcknowledgeManualStep(request.token);
				if (completed) {
					StepResult result;
					result.success = true;
					result.status  = StepResult::Status::kSucceeded;
					return result;
				}
				return StepFailure(StepResult::Status::kCancelled, "The manual steps were cancelled before they finished",
				                   left);
			}
			pending = static_cast<unsigned>(std::max(snapshot.pending_steps, 0));
			if (pending != last_reported) {
				feedback(pending);
				last_reported = pending;
			}
			if (cancel_requested()) {
				core.CancelManualSteps(request.token);
				continue;
			}
			std::this_thread::sleep_for(kStepPollInterval);
		}
	} catch (const std::exception &e) {
		return StepFailure(StepResult::Status::kRejected, e.what(), 0);
	}
}

bool ControlApiGate::Enter()
{
	std::lock_guard<std::mutex> lock(mutex_);
	if (closed_) {
		return false;
	}
	++in_flight_;
	return true;
}

void ControlApiGate::Leave()
{
	std::lock_guard<std::mutex> lock(mutex_);
	if (--in_flight_ == 0) {
		drained_.notify_all();
	}
}

bool ControlApiGate::Close(std::chrono::milliseconds timeout)
{
	std::unique_lock<std::mutex> lock(mutex_);
	closed_ = true;
	return drained_.wait_for(lock, timeout, [this] { return in_flight_ == 0; });
}

} // namespace mujoco_nexus::studio
