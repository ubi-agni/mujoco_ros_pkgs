#pragma once

#include <mujoco_nexus/model_edit_batch.hpp>
#include <mujoco_nexus/plugin_adapter.hpp>
#include <mujoco_nexus/simulation_info.hpp>

#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <string>
#include <type_traits>
#include <vector>

namespace mujoco_nexus::middleware {
class MiddlewareCore;
} // namespace mujoco_nexus::middleware

namespace mujoco_nexus::studio {

/// Flavor-neutral bodies of the simulation control services and the step action on the Studio host. Each wraps one Core
/// seam and nothing else: it carries no apply path of its own. Any refusal (bad admin hash, unsupported request,
/// host failure) comes back as success=false with the reason, so a caller never mistakes it for an applied edit.
/// Orientations are named-field quaternions; the Core takes MuJoCo's (w x y z), and the conversion is made here, so a
/// flavor never orders quaternion components itself.
struct ServiceOutcome
{
	/// Why a request failed, for a surface that maps refusals to its own error types (ROS and DDS only report
	/// `message`). Never set on success.
	enum class Reason
	{
		/// A refusal the host explains in `message`.
		kRefused,
		/// The admin hash did not authorize the request.
		kUnauthorized,
		/// An argument the request cannot honor (a Core std::invalid_argument).
		kInvalidArgument,
		/// The ControlApiGate was closed: the host is shutting down.
		kHostClosed,
	};
	bool success = false;
	std::string message;
	Reason reason = Reason::kRefused;
};

/// A rotation as four coefficients, the identity by default. Components are stored x y z w and are never normalized
/// here: a caller that needs a unit quaternion normalizes it, and the Control API refuses a zero one. The factories
/// name the order they take, so no caller has to remember it.
class Quaternion
{
public:
	Quaternion() = default;

	static Quaternion FromXYZW(double x, double y, double z, double w)
	{
		Quaternion q;
		q.coeffs_ = { x, y, z, w };
		return q;
	}
	static Quaternion FromWXYZ(double w, double x, double y, double z) { return FromXYZW(x, y, z, w); }

	double x() const noexcept { return coeffs_[0]; }
	double y() const noexcept { return coeffs_[1]; }
	double z() const noexcept { return coeffs_[2]; }
	double w() const noexcept { return coeffs_[3]; }
	double &x() noexcept { return coeffs_[0]; }
	double &y() noexcept { return coeffs_[1]; }
	double &z() noexcept { return coeffs_[2]; }
	double &w() noexcept { return coeffs_[3]; }

	bool AllFinite() const noexcept
	{
		return std::isfinite(coeffs_[0]) && std::isfinite(coeffs_[1]) && std::isfinite(coeffs_[2]) &&
		       std::isfinite(coeffs_[3]);
	}
	double Norm() const noexcept
	{
		return std::sqrt(coeffs_[0] * coeffs_[0] + coeffs_[1] * coeffs_[1] + coeffs_[2] * coeffs_[2] +
		                 coeffs_[3] * coeffs_[3]);
	}

private:
	std::array<double, 4> coeffs_{ 0.0, 0.0, 0.0, 1.0 }; // x y z w
};

struct Pose
{
	std::array<double, 3> position{};
	Quaternion orientation;
};

ServiceOutcome HandleSetPause(middleware::MiddlewareCore &core, bool paused, const std::string &admin_hash);
/// Reset and reload carry no admin hash on every legacy service shape, so the empty one is checked: eval mode
/// refuses them.
ServiceOutcome HandleReset(middleware::MiddlewareCore &core);
ServiceOutcome HandleShutdown(middleware::MiddlewareCore &core);
/// For request shapes that do carry an admin hash: the same gate as every other mutating request, so eval mode
/// accepts the right hash.
ServiceOutcome HandleReset(middleware::MiddlewareCore &core, const std::string &admin_hash);
ServiceOutcome HandleShutdown(middleware::MiddlewareCore &core, const std::string &admin_hash);
/// Empty `model` reloads what is loaded; otherwise `model` is MJCF text or a model path, loaded as a new model.
ServiceOutcome HandleReload(middleware::MiddlewareCore &core, const std::string &model, const std::string &admin_hash);
/// Empty `model` rebuilds the session's world; otherwise `model` is a world file path (not MJCF text) the session
/// switches to. `pose`, when `set_pose`, places the robot in world coordinates instead of at the world's spawn frame.
ServiceOutcome HandleReloadWorld(middleware::MiddlewareCore &core, const std::string &model,
                                 const std::string &admin_hash, bool set_pose, const Pose &pose);
/// 0 = unbound, otherwise a multiple of real time. Goes through PluginControlApi, which does not check the hash.
ServiceOutcome HandleSetRealTimeFactor(middleware::MiddlewareCore &core, double factor, const std::string &admin_hash);
ServiceOutcome HandleLoadInitialJointStates(middleware::MiddlewareCore &core, const InitialJointStates &states);

struct GravityResult : ServiceOutcome
{
	std::array<double, 3> gravity{};
};
ServiceOutcome HandleSetGravity(middleware::MiddlewareCore &core, const std::array<double, 3> &gravity,
                                const std::string &admin_hash);
GravityResult HandleGetGravity(middleware::MiddlewareCore &core, const std::string &admin_hash);

struct BodyStateRequest
{
	/// A body, else a geom whose parent body is meant.
	std::string name;
	/// Frame the pose and twist are given in. Empty or "world" only: the Studio host has no transform tree.
	std::string pose_frame;
	std::string twist_frame;
	Pose pose;
	/// Linear x y z, angular x y z.
	std::array<double, 6> twist{};
	double mass = 0.0;
	bool set_pose{}, set_twist{}, set_mass{}, reset_qpos{};
};
ServiceOutcome HandleSetBodyState(middleware::MiddlewareCore &core, const BodyStateRequest &request,
                                  const std::string &admin_hash);

struct BodyStateResult : ServiceOutcome
{
	std::string name;
	Pose pose;
	std::array<double, 6> twist{};
	double mass = 0.0;
};
BodyStateResult HandleGetBodyState(middleware::MiddlewareCore &core, const std::string &name,
                                   const std::string &admin_hash);

struct GeomPropertiesRequest
{
	std::string name;
	/// mjtGeom.
	int type = 0;
	double body_mass{};
	std::array<double, 3> friction{};
	std::array<double, 3> size{};
	bool set_type{}, set_mass{}, set_friction{}, set_size{};
};
ServiceOutcome HandleSetGeomProperties(middleware::MiddlewareCore &core, const GeomPropertiesRequest &request,
                                       const std::string &admin_hash);

struct GeomPropertiesResult : ServiceOutcome
{
	std::string name;
	int type = 0;
	double body_mass{};
	std::array<double, 3> friction{};
	std::array<double, 3> size{};
};
GeomPropertiesResult HandleGetGeomProperties(middleware::MiddlewareCore &core, const std::string &geom_name,
                                             const std::string &admin_hash);

/// One equality constraint as a client sees it. `solver` is solimp (dmin dmax width midpoint power) then solref
/// (timeconst dampratio). Only the fields the constraint's type uses are applied or filled.
struct EqParameters
{
	std::string name;
	/// mjtEq: connect 0, weld 1, joint 2, tendon 3.
	int type    = 0;
	bool active = false;
	std::array<double, 7> solver{};
	/// Empty keeps the constraint's element.
	std::string element1, element2;
	double torquescale = 0.0;
	std::array<double, 3> anchor{};
	Pose relpose;
	/// 1 to 5 coefficients for joint and tendon constraints, missing ones zero; always five when read.
	std::vector<double> polycoef;
};
/// Every constraint is attempted; the outcome says whether all applied, and names each that did not.
ServiceOutcome HandleSetEqConstraints(middleware::MiddlewareCore &core, const std::vector<EqParameters> &parameters,
                                      const std::string &admin_hash);

struct EqConstraintsResult : ServiceOutcome
{
	/// The constraints that could be read, in request order.
	std::vector<EqParameters> parameters;
};
EqConstraintsResult HandleGetEqConstraints(middleware::MiddlewareCore &core, const std::vector<std::string> &names,
                                           const std::string &admin_hash);

struct SimInfoResult : ServiceOutcome
{
	SimulationInfo info;
};
SimInfoResult HandleGetSimInfo(middleware::MiddlewareCore &core);

struct LoadingStateResult : ServiceOutcome
{
	int value = 0;
	std::string description;
};
LoadingStateResult HandleGetLoadingState(middleware::MiddlewareCore &core);

struct PluginStatsResult : ServiceOutcome
{
	std::vector<PluginStat> stats;
};
PluginStatsResult HandleGetPluginStats(middleware::MiddlewareCore &core);

/// How a step request ended.
struct StepResult : ServiceOutcome
{
	enum class Status
	{
		kSucceeded,
		/// Not admitted: no model, running, shutting down, or another request pending.
		kRejected,
		/// Cancelled by the client or by the host (shutdown, reset, load) before the steps were done.
		kCancelled,
	};
	Status status       = Status::kRejected;
	unsigned steps_left = 0;
};
/// Steps a paused simulation `num_steps` times and returns when they are done. `cancel_requested` is polled while
/// waiting and cancels the steps still pending; `feedback` gets the steps left whenever the count changes.
StepResult HandleStep(middleware::MiddlewareCore &core, unsigned num_steps,
                      const std::function<bool()> &cancel_requested, const std::function<void(unsigned)> &feedback);

inline constexpr char kControlApiClosedMessage[] = "The Studio host is shutting down";

/// Lets every control surface outlive the Core it calls into: service callbacks run on a transport executor thread,
/// so one may still be blocked on the host when Studio quits. All flavors (ROS, DDS) route every `Handle*` call,
/// attach and detach included, through one gate per Core. The owner of the Core calls Close() before the Core is
/// destroyed; Close() may be called more than once. A call that arrives after Close() fails without touching the
/// Core.
class ControlApiGate
{
public:
	explicit ControlApiGate(middleware::MiddlewareCore &core) : core_(core) {}

	/// Runs `fn(core)`, whose result derives from ServiceOutcome, unless the gate is closed; then the result is a
	/// failure saying the host is shutting down.
	template <typename Fn>
	auto Run(Fn &&fn) -> std::invoke_result_t<Fn, middleware::MiddlewareCore &>
	{
		using Result = std::invoke_result_t<Fn, middleware::MiddlewareCore &>;
		static_assert(std::is_base_of_v<ServiceOutcome, Result>, "a gated call must return a ServiceOutcome");
		const Call call(*this);
		if (!call.admitted()) {
			Result closed;
			closed.success = false;
			closed.message = kControlApiClosedMessage;
			closed.reason  = ServiceOutcome::Reason::kHostClosed;
			return closed;
		}
		return fn(core_);
	}

	/// Refuses new calls, then waits until the calls already running have returned. False when `timeout` passed
	/// first: a call is then still using the Core.
	bool Close(std::chrono::milliseconds timeout);

private:
	class Call
	{
	public:
		explicit Call(ControlApiGate &gate) : gate_(gate), admitted_(gate.Enter()) {}
		~Call()
		{
			if (admitted_) {
				gate_.Leave();
			}
		}
		Call(const Call &)            = delete;
		Call &operator=(const Call &) = delete;
		bool admitted() const { return admitted_; }

	private:
		ControlApiGate &gate_;
		bool admitted_;
	};

	bool Enter();
	void Leave();

	middleware::MiddlewareCore &core_;
	std::mutex mutex_;
	std::condition_variable drained_;
	bool closed_   = false;
	int in_flight_ = 0;
};

} // namespace mujoco_nexus::studio
