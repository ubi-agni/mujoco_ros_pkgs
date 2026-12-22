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

/* Authors: David P. Leins*/

// The Python MujocoEnv attaches to a Studio-owned Simulation Server that runs on a worker thread of the
// interpreter: Studio owns model, data and stepping, Python drives the lent Middleware Core.

#include "bindings.hpp"
#include "live_views.hpp"

#include <mujoco_nexus/description_converter.hpp>
#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/runtime_options.hpp>
#include <mujoco_nexus/ros/package_resolver.hpp>
#include <mujoco_nexus/ros/sensor_hub.hpp>
#include <mujoco_nexus/ros/studio/ros_studio_server.hpp>
#include <mujoco_nexus/studio/attach_detach_service.hpp>
#include <mujoco_nexus/studio/control_api_service.hpp>

#include <pybind11/stl.h>

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <shared_mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

#if MJR_ROS_VERSION == ROS_1
#include <ros/console.h>
#include <ros/ros.h>
#else
#include <rclcpp/rclcpp.hpp>
#endif

namespace mujoco_nexus::ros::python {
namespace {

using Clock = std::chrono::steady_clock;

constexpr auto kQuitTimeout         = std::chrono::seconds(10);
constexpr auto kExecutorStopTimeout = std::chrono::seconds(5);
constexpr char kNodeName[]          = "mujoco_server";
constexpr char kNotRunning[]        = "the Studio host of this MujocoEnv is not running (shut down or quit)";

using mujoco_nexus::studio::ServiceOutcome;

/// A gated read or call that returns a value.
template <typename T>
struct Valued : ServiceOutcome
{
	T value = T();
};

/// A failed outcome as the exception Python callers get: a closed gate is "not running", an argument the host cannot
/// honor is a ValueError, every other refusal (wrong admin hash included) a RuntimeError with the host's reason.
[[noreturn]] void ThrowOutcome(const ServiceOutcome &outcome)
{
	switch (outcome.reason) {
		case ServiceOutcome::Reason::kHostClosed:
			throw std::runtime_error(kNotRunning);
		case ServiceOutcome::Reason::kInvalidArgument:
			throw py::value_error(outcome.message);
		default:
			throw std::runtime_error(outcome.message);
	}
}

std::vector<RuntimeOptionInput> RuntimeOptionInputsFromDict(const py::dict &values)
{
	std::vector<RuntimeOptionInput> input;
	input.reserve(values.size());
	for (const auto &item : values) {
		const std::string field = py::cast<std::string>(item.first);
		const py::handle value  = item.second;
		if (py::isinstance<py::bool_>(value)) {
			input.push_back({ field, py::cast<bool>(value) });
		} else if (py::isinstance<py::int_>(value)) {
			input.push_back({ field, py::cast<std::int64_t>(value) });
		} else if (py::isinstance<py::float_>(value)) {
			input.push_back({ field, py::cast<double>(value) });
		} else if (py::isinstance<py::str>(value)) {
			input.push_back({ field, py::cast<std::string>(value) });
		} else {
			throw py::type_error("Runtime Options values must be bool, int, float, or string");
		}
	}
	return input;
}

[[noreturn]] void ThrowRuntimeOptionsError(const RuntimeOptionsError &error)
{
	const std::string message = (error.field.empty() ? std::string() : error.field + ": ") + error.message;
	if (error.field.empty()) {
		throw std::runtime_error(message);
	}
	throw py::value_error(message);
}

class TempMjbFileGuard
{
public:
	explicit TempMjbFileGuard(const std::string &path) : path_(path) {}
	~TempMjbFileGuard() { std::remove(path_.c_str()); }

private:
	const std::string &path_;
};

#if MJR_ROS_VERSION == ROS_1
void EnsureRosInitialized()
{
	if (!::ros::isInitialized()) {
		::ros::M_string remappings;
		// The server reads its parameters from its private namespace, /mujoco_server.
		::ros::init(remappings, kNodeName, ::ros::init_options::NoSigintHandler);
	}
}

::ros::console::levels::Level ParseRosOneLogLevel(const std::string &level)
{
	if (level == "debug")
		return ::ros::console::levels::Debug;
	if (level == "info")
		return ::ros::console::levels::Info;
	if (level == "warn" || level == "warning")
		return ::ros::console::levels::Warn;
	if (level == "error")
		return ::ros::console::levels::Error;
	if (level == "fatal")
		return ::ros::console::levels::Fatal;
	throw std::invalid_argument("Unknown log level '" + level + "' (expected one of debug, info, warn, error, fatal)");
}

// roscpp has no argv-based --log-level, so loggers are reconfigured in place after ::ros::init().
void SetRosOneLoggerLevel(const std::string &logger_name, const std::string &level)
{
	EnsureRosInitialized();
	const std::string resolved_name = logger_name.empty() ? ROSCONSOLE_DEFAULT_NAME : logger_name;
	if (!::ros::console::set_logger_level(resolved_name, ParseRosOneLogLevel(level))) {
		throw std::runtime_error("Failed to set log level for logger '" + resolved_name + "'");
	}
	::ros::console::notifyLoggerLevelsChanged();
}
#else
std::vector<std::string> GetPythonArgv()
{
	std::vector<std::string> args;
	try {
		args = py::module_::import("sys").attr("argv").cast<std::vector<std::string>>();
	} catch (const py::error_already_set &) {
		args.clear();
	}
	if (args.empty()) {
		args.emplace_back("_mujoco_nexus_ros");
	}
	return args;
}
#endif

struct PhysicsHold;

/// env.batch_edit(): writes staged by the owner thread, invisible until the clean exit applies them together.
struct BatchEdit
{
	std::thread::id owner = std::this_thread::get_id();
	std::vector<StagedWrite> staged;
};

/// What the Studio thread shares with Python. Outlives an abandoned Studio thread.
struct HostState
{
	std::mutex mutex;
	std::condition_variable changed;
	bool ready  = false;
	bool exited = false;
	int rc      = 1;
	std::string error;
	std::atomic<bool> quit{ false };

	// The Control API gate of the ROS server, the one every surface calls the Core through; guarded by `mutex`. Set
	// before ready and kept after quit: a call through it then answers "host closed" without reaching the Core.
	std::shared_ptr<mujoco_nexus::studio::ControlApiGate> gate;

	// Exclusive while the Studio thread invalidates the handle, shared around every call through it. Covers the
	// handle and the sensor hub; Core calls go through `gate` instead.
	std::shared_mutex lease_mutex;
	mujoco_nexus::studio::StudioServerHandle *handle = nullptr;
	SensorHub *sensors                               = nullptr;

	// The one active env.lock(); guarded by hold_mutex.
	std::mutex hold_mutex;
	std::shared_ptr<PhysicsHold> hold;

	// The one active env.batch_edit(); guarded by hold_mutex.
	std::shared_ptr<BatchEdit> batch;
};

class Lease
{
public:
	explicit Lease(HostState &state) : lock_(state.lease_mutex), handle_(state.handle), sensors_(state.sensors)
	{
		if (handle_ == nullptr) {
			throw std::runtime_error(kNotRunning);
		}
	}
	mujoco_nexus::studio::StudioServerHandle &handle() const { return *handle_; }
	middleware::MiddlewareCore &core() const { return handle_->core(); }
	SensorHub &sensors() const { return *sensors_; }

private:
	std::shared_lock<std::shared_mutex> lock_;
	mujoco_nexus::studio::StudioServerHandle *handle_;
	SensorHub *sensors_;
};

/// env.lock(): Studio's physics thread parked in a loop that runs the owner's reads and writes, so every access
/// applies on the physics thread while nothing steps and no model swaps. The loop lives inside a call that a helper
/// thread makes for the duration of the `with` body, because Studio's physics lock cannot be held across Python calls
/// from the owner's own thread.
struct PhysicsHold
{
	std::mutex mutex;
	std::condition_variable changed;
	std::deque<std::packaged_task<void()>> tasks;
	bool entered  = false;
	bool released = false;
	bool finished = false;
	std::exception_ptr failure;
	std::thread helper;
	std::thread::id owner = std::this_thread::get_id();
	int depth             = 1;

	~PhysicsHold() { Release(); }

	/// Returns once the physics thread is parked; throws why it could not be (the backend's bounded wait).
	void Start(const std::shared_ptr<HostState> &state)
	{
		helper = std::thread([this, state] {
			try {
				Lease lease(*state);
				lease.handle().HoldPhysics([this] { Park(); });
			} catch (...) {
				std::lock_guard<std::mutex> lock(mutex);
				failure = std::current_exception();
			}
			{
				std::lock_guard<std::mutex> lock(mutex);
				finished = true;
				tasks.clear();
			}
			changed.notify_all();
		});
		std::unique_lock<std::mutex> lock(mutex);
		changed.wait(lock, [this] { return entered || finished; });
		if (!entered) {
			lock.unlock();
			helper.join();
			if (failure) {
				std::rethrow_exception(failure);
			}
			throw std::runtime_error("the Studio physics thread ended the hold before it started");
		}
	}

	/// Physics thread: serves tasks until released.
	void Park()
	{
		std::unique_lock<std::mutex> lock(mutex);
		entered = true;
		changed.notify_all();
		while (true) {
			changed.wait(lock, [this] { return released || !tasks.empty(); });
			if (tasks.empty()) {
				return;
			}
			auto task = std::move(tasks.front());
			tasks.pop_front();
			lock.unlock();
			task();
			lock.lock();
		}
	}

	/// Owner thread: runs `fn` on the physics thread and returns once it ran; rethrows what it threw.
	void Run(std::function<void()> fn)
	{
		std::packaged_task<void()> task(std::move(fn));
		auto done = task.get_future();
		{
			std::lock_guard<std::mutex> lock(mutex);
			if (released || finished) {
				throw std::runtime_error("the physics hold has ended (env.lock() was released or the host shut down)");
			}
			tasks.push_back(std::move(task));
		}
		changed.notify_all();
		done.get();
	}

	/// Lets the physics thread go and waits for the helper; idempotent.
	void Release()
	{
		{
			std::lock_guard<std::mutex> lock(mutex);
			released = true;
		}
		changed.notify_all();
		if (helper.joinable()) {
			helper.join();
		}
	}
};

/// The hold the calling thread owns, if any.
std::shared_ptr<PhysicsHold> OwnedHold(HostState &state)
{
	std::lock_guard<std::mutex> lock(state.hold_mutex);
	return state.hold && state.hold->owner == std::this_thread::get_id() ? state.hold : nullptr;
}

/// The batch the calling thread owns, if any.
std::shared_ptr<BatchEdit> OwnedBatch(HostState &state)
{
	std::lock_guard<std::mutex> lock(state.hold_mutex);
	return state.batch && state.batch->owner == std::this_thread::get_id() ? state.batch : nullptr;
}

/// Shutdown path: a hold would keep Studio's thread from ever quitting.
void ReleaseHold(HostState &state)
{
	std::shared_ptr<PhysicsHold> hold;
	{
		std::lock_guard<std::mutex> lock(state.hold_mutex);
		hold = std::move(state.hold);
	}
	if (hold) {
		hold->Release();
	}
}

/// `with env.lock():` — one per call, so nested blocks of one thread share the outermost hold.
struct PhysicsLock
{
	std::shared_ptr<HostState> state;

	void Enter() const
	{
		if (OwnedBatch(*state)) {
			throw std::runtime_error("env.lock() cannot start inside `with env.batch_edit():`; use one or the other");
		}
		if (const auto owned = OwnedHold(*state)) {
			std::lock_guard<std::mutex> lock(state->hold_mutex);
			++owned->depth;
			return;
		}
		auto hold = std::make_shared<PhysicsHold>();
		{
			py::gil_scoped_release release;
			hold->Start(state);
		}
		std::lock_guard<std::mutex> lock(state->hold_mutex);
		state->hold = std::move(hold);
	}

	void Exit() const
	{
		std::shared_ptr<PhysicsHold> owned;
		{
			std::lock_guard<std::mutex> lock(state->hold_mutex);
			if (!state->hold) {
				return; // the host shut down and released it
			}
			if (state->hold->owner != std::this_thread::get_id()) {
				throw std::runtime_error(
				    "env.lock() must be released by the thread that took it; physics stays held until then");
			}
			owned = state->hold;
		}
		{
			std::lock_guard<std::mutex> lock(state->hold_mutex);
			if (--owned->depth > 0) {
				return;
			}
			state->hold.reset();
		}
		py::gil_scoped_release release;
		owned->Release();
	}
};

/// `with env.batch_edit():` — stages whole-attribute env.data writes; a clean exit applies them all in one
/// physics-thread call, an exception drops them. Physics is not held meanwhile, so the simulation may step until the
/// apply.
struct BatchEditContext
{
	std::shared_ptr<HostState> state;

	void Enter() const
	{
		if (OwnedHold(*state)) {
			throw std::runtime_error(
			    "env.batch_edit() cannot start inside `with env.lock():`; writes already apply there");
		}
		std::lock_guard<std::mutex> lock(state->hold_mutex);
		if (state->batch) {
			throw std::runtime_error("env.batch_edit() is already open (batches do not nest and one thread owns it)");
		}
		state->batch = std::make_shared<BatchEdit>();
	}

	bool Exit(const py::object &exc_type) const
	{
		std::shared_ptr<BatchEdit> batch;
		{
			std::lock_guard<std::mutex> lock(state->hold_mutex);
			if (!state->batch || state->batch->owner != std::this_thread::get_id()) {
				return false; // the host shut down and dropped it
			}
			batch = std::move(state->batch);
		}
		if (!exc_type.is_none() || batch->staged.empty()) {
			return false; // dropped
		}
		py::gil_scoped_release release;
		Lease lease(*state);
		lease.handle().ApplyDataEdits([&](mjModel *m, mjData *d) {
			// Every write is checked against the live model before the first one is stored.
			std::vector<std::function<void()>> stores;
			stores.reserve(batch->staged.size());
			for (const auto &write : batch->staged) {
				stores.push_back(write(m, d));
			}
			for (const auto &store : stores) {
				store();
			}
		});
		return false;
	}
};

// By value: providers destroy their streams on reload, so Python must never hold a stream pointer.
struct SensorStreamSnapshot
{
	std::string name;
	bool is_public;
};

/// env.sensors: every access goes to the running server's SensorHub and fails once it stopped.
struct SensorsView
{
	std::shared_ptr<HostState> state;
	std::optional<SensorProviderKind> kind;

	std::vector<std::string> Names() const
	{
		Lease lease(*state);
		if (!kind) {
			return lease.sensors().Names();
		}
		return SensorHubView(lease.sensors(), *kind).Names();
	}
	SensorStreamBase *Find(const Lease &lease, const std::string &name) const
	{
		return kind ? SensorHubView(lease.sensors(), *kind).Get(name) : lease.sensors().Get(name);
	}
	SensorStreamSnapshot Get(const std::string &name) const
	{
		Lease lease(*state);
		SensorStreamBase *stream = Find(lease, name);
		if (stream == nullptr) {
			throw py::key_error("no public sensor named '" + name + "'");
		}
		return { stream->name(), stream->is_public() };
	}
	bool Contains(const std::string &name) const
	{
		Lease lease(*state);
		return Find(lease, name) != nullptr;
	}
	bool Empty() const { return Names().empty(); }
};

/// env.model / env.data / env.model.opt: each access reads the live struct of the Model Generation current at that
/// moment, so the object survives reloads. Stores are accepted only inside `with env.lock():`; reads there go through
/// the same physics hold, so they see what the stores applied and a Model Generation that cannot change.
struct LiveView
{
	std::shared_ptr<HostState> state;
	ViewKind kind;

	py::object Get(const std::string &name) const
	{
		if (kind == ViewKind::kModel && (name == "opt" || name == "stat")) {
			return py::cast(LiveView{ state, name == "opt" ? ViewKind::kOption : ViewKind::kStatistic });
		}
		const auto hold = OwnedHold(*state);
		return ReadViewField(kind, name, [this, hold](const std::function<void(const mjModel *, const mjData *)> &body) {
			Lease lease(*state);
			if (hold) {
				hold->Run([&] { lease.handle().WithBorrowedModel(body); });
			} else {
				lease.handle().WithBorrowedModel(body);
			}
		});
	}

	void Set(const std::string &name, const py::object &value) const
	{
		if (kind == ViewKind::kOption) {
			throw std::runtime_error("cannot set '" + name +
			                         "': env.model.opt is read-only; use env.apply_runtime_options({...}), which "
			                         "validates the values and keeps them across recompiles");
		}
		if (kind == ViewKind::kStatistic) {
			throw std::runtime_error("cannot set '" + name + "': env.model.stat is derived by MuJoCo and read-only");
		}
		if (const auto batch = OwnedBatch(*state)) {
			if (kind != ViewKind::kData) {
				throw std::runtime_error("cannot stage '" + name + "': batch_edit stages env.data only; use env.lock()");
			}
			StagedWrite write = StageViewWrite(kind, name, value);
			// Checked now against the live data, so a bad write fails at its own line; the apply checks again.
			{
				py::gil_scoped_release release; // the physics wait can last seconds
				Lease lease(*state);
				lease.handle().WithBorrowedModel([&](const mjModel *m, const mjData *d) { write(m, d); });
			}
			batch->staged.push_back(std::move(write));
			return;
		}
		const auto hold = OwnedHold(*state);
		if (!hold) {
			throw std::runtime_error("cannot set '" + name +
			                         "': env.model and env.data are read-only outside `with env.lock():`");
		}
		if (kind == ViewKind::kModel && (name == "opt" || name == "stat")) {
			throw std::runtime_error("cannot replace '" + name + "': env.model." + name +
			                         " is read-only (change options with env.apply_runtime_options({...}))");
		}
		WriteViewField(kind, name, value,
		               [this, hold](const std::function<void(mjModel *, mjData *)> &body, bool edits_model) {
			               Lease lease(*state);
			               hold->Run([&] { lease.handle().EditLive(body, edits_model); });
		               });
	}
};

struct SimInfo
{
	std::string model_path;
	bool model_valid      = false;
	bool paused           = true;
	int pending_sim_steps = 0;
	double rt_setting     = 1.0;
};

/// Only one Studio host per process at a time; stays set while an abandoned Studio thread may still run.
std::atomic<bool> host_alive{ false };

class StudioHost
{
public:
	StudioHost(const std::string &admin_hash, const std::string &params_file, const py::object &runtime_options,
	           const std::string &model_path, double startup_timeout)
	    : model_path_(model_path)
	{
		if (!(startup_timeout > 0)) {
			throw py::value_error("startup_timeout must be positive");
		}
		studio::RosStudioEmbedding embedding;
		if (!runtime_options.is_none()) {
			auto parsed = ParseRuntimeOptionsPatch(RuntimeOptionInputsFromDict(runtime_options.cast<py::dict>()));
			if (!parsed.ok()) {
				ThrowRuntimeOptionsError(*parsed.error);
			}
			embedding.runtime_options = *parsed.patch;
		}
		if (host_alive.exchange(true)) {
			throw std::runtime_error("only one MujocoEnv may run per process at a time; shut the other one down "
			                         "first");
		}
		try {
			StartRos(params_file);
		} catch (...) {
			host_alive.store(false);
			throw;
		}
		StartStudio(admin_hash, std::move(embedding), startup_timeout);
	}

	~StudioHost()
	{
		try {
			Shutdown();
		} catch (const std::exception &e) {
			std::fprintf(stderr, "[mujoco_ros] MujocoEnv shutdown failed: %s\n", e.what());
		}
	}

	StudioHost(const StudioHost &)            = delete;
	StudioHost &operator=(const StudioHost &) = delete;

	/// Idempotent. Throws when Studio or the ROS executor did not stop in time; the stuck thread is abandoned and
	/// no further MujocoEnv can start in this process.
	void Shutdown()
	{
		if (shut_down_) {
			return;
		}
		shut_down_ = true;
		std::string failure;
		{
			py::gil_scoped_release release;
			failure = StopStudio();
			if (failure.empty()) {
				failure = StopRos();
			} else {
				AbandonRos();
			}
		}
		if (failure.empty()) {
			host_alive.store(false);
		} else {
			throw std::runtime_error(failure);
		}
	}

	bool Step(int num_steps, bool blocking)
	{
		// A held physics thread never runs the steps, so a blocking wait would never end.
		if (blocking && HoldExists()) {
			throw std::runtime_error(OwnedHold(*state_) ?
			                             "step() cannot run inside `with env.lock():`: physics is held by this thread; "
			                             "leave the block first (or pass blocking=False)" :
			                             "step() cannot block while another thread holds physics in `env.lock()`");
		}
		// The Core's Step also has a non-blocking form, which HandleStep (a goal with feedback) does not.
		return Flag(RunGated([&](middleware::MiddlewareCore &core) { return Done(core.Step(num_steps, blocking)); }));
	}

	// Blocks until physics is quiescent after a pause, which HandleSetPause does not wait for.
	bool TogglePaused(bool paused, const std::string &admin_hash)
	{
		return Flag(RunGated(
		    [&](middleware::MiddlewareCore &core) { return Done(core.TogglePaused(paused, admin_hash, true)); }));
	}

	/// False when the admin hash does not authorize it; a factor the host cannot honor is a ValueError.
	bool SetRealTimeFactor(double rt_factor, const std::string &admin_hash)
	{
		return AppliedOrUnauthorized(RunGated([&](middleware::MiddlewareCore &core) {
			return mujoco_nexus::studio::HandleSetRealTimeFactor(core, rt_factor, admin_hash);
		}));
	}

	// Attach and Detach block until Studio installs the new model. A refused request (wrong admin hash, bad MJCF,
	// name collision, missing parent) throws std::runtime_error, which Python sees as RuntimeError.
	std::string AttachFromString(const std::string &mjcf, const std::string &parent_name, const std::string &admin_hash)
	{
		return AttachedName(RunGated([&](middleware::MiddlewareCore &core) {
			return mujoco_nexus::studio::HandleAttachModel(core, admin_hash, parent_name, mjcf, "");
		}));
	}

	std::string AttachFromPath(const std::string &path, const std::string &parent_name, const std::string &admin_hash)
	{
		return AttachedName(RunGated([&](middleware::MiddlewareCore &core) {
			return mujoco_nexus::studio::HandleAttachModel(core, admin_hash, parent_name, "", path);
		}));
	}

	/// `spec` is a mujoco.MjSpec. Studio copies it, so the caller keeps owning it; it must stay unmodified during the
	/// call. The pointer is handed to this process's libmujoco, so a spec from another MuJoCo build or a look-alike
	/// object is refused before it is dereferenced.
	std::string AttachFromSpec(const py::object &spec, const std::string &parent_name, const std::string &admin_hash)
	{
		const py::module_ pip_mujoco = py::module_::import("mujoco");
		if (!py::isinstance(spec, pip_mujoco.attr("MjSpec"))) {
			throw py::type_error("spec must be a mujoco.MjSpec");
		}
		const int pip_version = py::cast<int>(pip_mujoco.attr("mj_version")());
		if (pip_version != mj_version()) {
			throw std::runtime_error("the mujoco Python module (version " + std::to_string(pip_version) +
			                         ") differs from the MuJoCo this host is built with (version " +
			                         std::to_string(mj_version()) + "); its mjSpec cannot be attached");
		}
		auto *child = reinterpret_cast<mjSpec *>(py::cast<std::uintptr_t>(spec.attr("_address")));
		return AttachedName(RunGated([&](middleware::MiddlewareCore &core) {
			return mujoco_nexus::studio::HandleAttachSpec(core, admin_hash, parent_name, child);
		}));
	}

	void DetachBody(const std::string &body_name, const std::string &admin_hash)
	{
		Applied(RunGated([&](middleware::MiddlewareCore &core) {
			return mujoco_nexus::studio::HandleDetachBody(core, admin_hash, body_name);
		}));
	}

	// Reset, Reload and ReloadWorld block until Studio ran them; every refusal or failure throws std::runtime_error
	// (RuntimeError in Python), so a caller never mistakes it for success. Reload and ReloadWorld replace the model:
	// views taken earlier retarget to the new Model Generation.
	void Reset(const std::string &admin_hash)
	{
		Applied(RunGated(
		    [&](middleware::MiddlewareCore &core) { return mujoco_nexus::studio::HandleReset(core, admin_hash); }));
	}

	void Reload(const std::string &admin_hash)
	{
		Applied(RunGated(
		    [&](middleware::MiddlewareCore &core) { return mujoco_nexus::studio::HandleReload(core, "", admin_hash); }));
	}

	void ReloadWorld(const std::string &admin_hash)
	{
		Applied(RunGated([&](middleware::MiddlewareCore &core) {
			return mujoco_nexus::studio::HandleReloadWorld(core, "", admin_hash, false, {});
		}));
	}

	PhysicsLock Lock() const { return { state_ }; }
	BatchEditContext BatchEdit() const { return { state_ }; }
	LiveView Model() const { return { state_, ViewKind::kModel }; }
	LiveView Data() const { return { state_, ViewKind::kData }; }
	std::uint64_t ModelGeneration() const
	{
		Lease lease(*state_);
		return lease.handle().ModelGeneration();
	}

	double RealTimeFactor()
	{
		Lease lease(*state_);
		return lease.handle().RealTimeFactor();
	}

	std::array<double, 3> Gravity() { return RuntimeOptions().gravity; }

	bool SetGravity(const std::vector<double> &gravity, const std::string &admin_hash)
	{
		if (gravity.size() != 3) {
			throw py::value_error("gravity must contain exactly three values");
		}
		const std::array<double, 3> values{ gravity[0], gravity[1], gravity[2] };
		return AppliedOrUnauthorized(RunGated([&](middleware::MiddlewareCore &core) {
			return mujoco_nexus::studio::HandleSetGravity(core, values, admin_hash);
		}));
	}

	RuntimeOptionsSnapshot RuntimeOptions()
	{
		const auto result = Read<RuntimeOptionsTransactionResult>(
		    [](middleware::MiddlewareCore &core) { return core.GetRuntimeOptions(); });
		if (!result.ok()) {
			throw std::runtime_error(result.error->message);
		}
		return *result.effective;
	}

	RuntimeOptionsSnapshot ApplyRuntimeOptions(const py::dict &values)
	{
		const auto input  = RuntimeOptionInputsFromDict(values);
		const auto result = Read<RuntimeOptionsTransactionResult>(
		    [&](middleware::MiddlewareCore &core) { return core.ApplyRuntimeOptions(input); });
		if (!result.ok()) {
			ThrowRuntimeOptionsError(*result.error);
		}
		return *result.effective;
	}

	bool IsRunning() { return Snapshot().running; }

	bool ModelValid() { return Snapshot().model_lifecycle == ModelLifecyclePhase::kOperational; }

	bool EvalMode()
	{
		Lease lease(*state_);
		return lease.core().eval_mode();
	}

	SimInfo Info()
	{
		Lease lease(*state_);
		const auto snapshot = lease.core().GetControlSnapshot();
		SimInfo info;
		info.model_path        = model_path_;
		info.model_valid       = snapshot.model_lifecycle == ModelLifecyclePhase::kOperational;
		info.paused            = !snapshot.running;
		info.pending_sim_steps = snapshot.pending_steps;
		info.rt_setting        = lease.handle().RealTimeFactor();
		return info;
	}

	std::vector<PluginStat> PluginStats()
	{
		return Read<std::vector<PluginStat>>([](middleware::MiddlewareCore &core) { return core.PluginStatistics(); });
	}

	std::vector<PluginHandle> Plugins()
	{
		return Read<std::vector<PluginHandle>>([](middleware::MiddlewareCore &core) { return core.GetPluginHandles(); });
	}

	std::vector<std::string> PluginNames()
	{
		std::vector<std::string> names;
		for (const auto &stat : PluginStats()) {
			names.push_back(stat.name);
		}
		return names;
	}

	SensorsView Sensors() const { return { state_, std::nullopt }; }

	const std::string &HandleNamespace() const { return handle_namespace_; }

private:
	/// Runs `fn(core)` behind the Control API gate, with the GIL released. The gate is the same one the ROS services
	/// use, so a call that is still running when Studio quits is drained, and one that arrives later is refused.
	template <typename Fn>
	std::invoke_result_t<Fn, middleware::MiddlewareCore &> RunGated(Fn &&fn)
	{
		std::shared_ptr<mujoco_nexus::studio::ControlApiGate> gate;
		{
			std::lock_guard<std::mutex> lock(state_->mutex);
			gate = state_->gate;
		}
		if (!gate) {
			throw std::runtime_error(kNotRunning);
		}
		py::gil_scoped_release release;
		return gate->Run(std::forward<Fn>(fn));
	}

	template <typename T, typename Fn>
	T Read(Fn &&fn)
	{
		auto outcome = RunGated([&](middleware::MiddlewareCore &core) {
			Valued<T> result;
			result.success = true;
			result.value   = fn(core);
			return result;
		});
		if (!outcome.success) {
			ThrowOutcome(outcome);
		}
		return std::move(outcome.value);
	}

	static ServiceOutcome Done(bool ok)
	{
		ServiceOutcome outcome;
		outcome.success = ok;
		return outcome;
	}

	/// The Core's own verdict of a call that has no refusal text: only a closed gate throws.
	static bool Flag(const ServiceOutcome &outcome)
	{
		if (outcome.reason == ServiceOutcome::Reason::kHostClosed) {
			ThrowOutcome(outcome);
		}
		return outcome.success;
	}

	/// For an edit that never returns false: every refusal throws.
	static void Applied(const ServiceOutcome &outcome)
	{
		if (!outcome.success) {
			ThrowOutcome(outcome);
		}
	}

	/// For a request Python reports as False when the admin hash does not authorize it.
	static bool AppliedOrUnauthorized(const ServiceOutcome &outcome)
	{
		if (!outcome.success && outcome.reason == ServiceOutcome::Reason::kUnauthorized) {
			return false;
		}
		Applied(outcome);
		return true;
	}

	static std::string AttachedName(const mujoco_nexus::studio::AttachModelResult &result)
	{
		Applied(result);
		return result.attached_body_name;
	}

	bool HoldExists() const
	{
		std::lock_guard<std::mutex> lock(state_->hold_mutex);
		return state_->hold != nullptr;
	}

	SimulationControlSnapshot Snapshot()
	{
		Lease lease(*state_);
		return lease.core().GetControlSnapshot();
	}

#if MJR_ROS_VERSION == ROS_1
	void StartRos(const std::string &params_file)
	{
		if (!params_file.empty()) {
			throw std::invalid_argument("ROS 1 parameters go to the parameter server, not a parameters file");
		}
		EnsureRosInitialized();
		nh_               = std::make_unique<::ros::NodeHandle>("~");
		handle_namespace_ = nh_->getNamespace();
		spinner_          = std::make_unique<::ros::AsyncSpinner>(1);
		spinner_->start();
	}

	std::string StopRos()
	{
		if (spinner_) {
			spinner_->stop();
		}
		spinner_.reset();
		nh_.reset();
		return {};
	}

	/// The abandoned Studio thread still serves ROS through the spinner.
	void AbandonRos() { static_cast<void>(spinner_.release()); }
#else
	void StartRos(const std::string &params_file)
	{
		if (rclcpp::ok()) {
			// Plugin nodes only see the process-wide parameter overrides, which were fixed by that earlier init.
			if (!params_file.empty()) {
				throw std::runtime_error("rclcpp was initialized before this MujocoEnv, so its parameters cannot "
				                         "reach the server's plugin nodes");
			}
		} else {
			auto args = GetPythonArgv();
			if (!params_file.empty()) {
				args.insert(args.end(), { "--ros-args", "--params-file", params_file });
			}
			std::vector<const char *> argv;
			for (const auto &arg : args) {
				argv.push_back(arg.c_str());
			}
			// The embedding Python process owns SIGINT/SIGTERM.
			rclcpp::init(static_cast<int>(argv.size()), argv.data(), rclcpp::InitOptions(),
			             rclcpp::SignalHandlerOptions::None);
			owns_context_ = true;
		}
		try {
			node_ = std::make_shared<rclcpp::Node>(
			    kNodeName, rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
			handle_namespace_ = node_->get_fully_qualified_name();
			executor_         = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
			executor_->add_node(node_);
			spin_exited_ = std::make_shared<std::atomic<bool>>(false);
			spin_thread_ = std::thread([executor = executor_, exited = spin_exited_] {
				executor->spin();
				exited->store(true);
			});
		} catch (...) {
			StopRos();
			throw;
		}
	}

	std::string StopRos()
	{
		std::string failure;
		if (spin_thread_.joinable()) {
			// spin() re-arms after a cancel that raced ahead of it, so cancel until it is seen to exit.
			const auto deadline = Clock::now() + kExecutorStopTimeout;
			while (!spin_exited_->load()) {
				if (Clock::now() > deadline) {
					spin_thread_.detach();
					failure = "the ROS executor of this MujocoEnv did not stop within 5 s; its thread is abandoned";
					break;
				}
				executor_->cancel();
				std::this_thread::sleep_for(std::chrono::milliseconds(1));
			}
			if (spin_thread_.joinable()) {
				spin_thread_.join();
			}
		}
		if (!failure.empty()) {
			return failure;
		}
		if (executor_ && node_) {
			executor_->remove_node(node_);
		}
		executor_.reset();
		node_.reset();
		if (owns_context_) {
			rclcpp::shutdown();
			owns_context_ = false;
		}
		return {};
	}

	/// The abandoned Studio thread still uses the node and the executor.
	void AbandonRos()
	{
		if (spin_thread_.joinable()) {
			spin_thread_.detach();
		}
	}
#endif

	void StartStudio(const std::string &admin_hash, studio::RosStudioEmbedding embedding, double startup_timeout)
	{
		state_                   = std::make_shared<HostState>();
		auto state               = state_;
		embedding.quit_requested = [state] { return state->quit.load(); };
		embedding.on_control_api = [state](const std::shared_ptr<mujoco_nexus::studio::ControlApiGate> &gate) {
			std::lock_guard<std::mutex> lock(state->mutex);
			state->gate = gate;
		};
		embedding.on_ready = [state](mujoco_nexus::studio::StudioServerHandle &handle, SensorHub &sensors) {
			{
				std::unique_lock<std::shared_mutex> lease(state->lease_mutex);
				state->handle  = &handle;
				state->sensors = &sensors;
			}
			{
				std::lock_guard<std::mutex> lock(state->mutex);
				state->ready = true;
			}
			state->changed.notify_all();
		};
		embedding.on_quitting = [state] {
			std::unique_lock<std::shared_mutex> lease(state->lease_mutex);
			state->handle  = nullptr;
			state->sensors = nullptr;
		};

#if MJR_ROS_VERSION == ROS_1
		auto run = [nh = *nh_, admin_hash, embedding]() mutable {
			return studio::RunRosStudioServer(nh, admin_hash, &embedding);
		};
#else
		auto run = [node = node_, executor = executor_, admin_hash, embedding]() {
			return studio::RunRosStudioServer(node, executor, admin_hash, &embedding);
		};
#endif
		worker_ = std::thread([state, run]() mutable {
			int rc = 1;
			std::string error;
			try {
				rc = run();
			} catch (const std::exception &e) {
				error = e.what();
			}
			{
				std::lock_guard<std::mutex> lock(state->mutex);
				state->rc     = rc;
				state->error  = error;
				state->exited = true;
			}
			state->changed.notify_all();
		});

		std::string failure;
		{
			py::gil_scoped_release release;
			failure = AwaitOperational(startup_timeout);
			if (!failure.empty()) {
				const std::string stop_failure = StopStudio();
				std::string ros_failure;
				if (stop_failure.empty()) {
					ros_failure = StopRos();
				} else {
					AbandonRos();
				}
				if (!stop_failure.empty() || !ros_failure.empty()) {
					failure += "; " + stop_failure + ros_failure;
				} else {
					host_alive.store(false);
				}
			}
		}
		if (!failure.empty()) {
			shut_down_ = true;
			throw std::runtime_error(failure);
		}
	}

	std::string AwaitOperational(double startup_timeout)
	{
		const auto deadline =
		    Clock::now() + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(startup_timeout));
		{
			std::unique_lock<std::mutex> lock(state_->mutex);
			state_->changed.wait_until(lock, deadline, [this] { return state_->ready || state_->exited; });
			if (!state_->ready) {
				if (state_->exited) {
					return "the Studio host failed to start: " +
					       (state_->error.empty() ? "exit code " + std::to_string(state_->rc) + " (see its log)" :
					                                state_->error);
				}
				return "the Studio host did not become ready within " + std::to_string(startup_timeout) + " s";
			}
		}
		while (true) {
			{
				std::shared_lock<std::shared_mutex> lease(state_->lease_mutex);
				if (state_->handle == nullptr) {
					return "the Studio host quit during startup";
				}
				if (state_->handle->core().GetControlSnapshot().model_lifecycle == ModelLifecyclePhase::kOperational) {
					return {};
				}
			}
			if (Clock::now() > deadline) {
				return "the initial model did not become operational within " + std::to_string(startup_timeout) + " s";
			}
			std::this_thread::sleep_for(std::chrono::milliseconds(5));
		}
	}

	/// GIL released. Empty on success.
	std::string StopStudio()
	{
		if (!worker_.joinable()) {
			return {};
		}
		state_->quit.store(true);
		ReleaseHold(*state_);
		{
			std::lock_guard<std::mutex> lock(state_->hold_mutex);
			state_->batch.reset();
		}
		{
			std::unique_lock<std::mutex> lock(state_->mutex);
			if (!state_->changed.wait_for(lock, kQuitTimeout, [this] { return state_->exited; })) {
				lock.unlock();
				worker_.detach();
				return "the Studio host did not quit within 10 s; its thread is abandoned";
			}
		}
		worker_.join();
		return {};
	}

	std::string model_path_;
	std::string handle_namespace_;
	std::shared_ptr<HostState> state_;
	std::thread worker_;
	bool shut_down_ = false;
#if MJR_ROS_VERSION == ROS_1
	std::unique_ptr<::ros::NodeHandle> nh_;
	std::unique_ptr<::ros::AsyncSpinner> spinner_;
#else
	bool owns_context_ = false;
	rclcpp::Node::SharedPtr node_;
	std::shared_ptr<rclcpp::Executor> executor_;
	std::shared_ptr<std::atomic<bool>> spin_exited_;
	std::thread spin_thread_;
#endif
};

} // namespace

void InitStudioHost(py::module_ &module)
{
	module.def(
	    "load_model_from_description",
	    [](const std::string &urdf_path, const std::string &srdf_path, bool generate_actuators,
	       const std::string &attach_prefix) {
		    mujoco_nexus::MeshPrepOptions mesh_options;
		    mesh_options.package_resolver = mujoco_nexus::ros::MakeRosPackageResolver();
		    std::string tmp_path = mujoco_nexus::SaveDescriptionToTempMjb(urdf_path, srdf_path, nullptr, mesh_options,
		                                                                  generate_actuators, attach_prefix);
		    TempMjbFileGuard tmp_file_guard(tmp_path);
		    py::object mujoco_module = py::module_::import("mujoco");
		    py::object model         = mujoco_module.attr("MjModel").attr("from_binary_path")(tmp_path);
		    py::object data          = mujoco_module.attr("MjData")(model);
		    return py::make_tuple(model, data);
	    },
	    py::arg("urdf_path"), py::arg("srdf_path"), py::arg("generate_actuators") = false,
	    py::arg("attach_prefix") = std::string(""),
	    "Derive a compiled MuJoCo model+data from URDF/SRDF, with no simulation required. "
	    "Set generate_actuators to derive native MuJoCo actuators from ros2_control command interfaces. "
	    "Set attach_prefix to namespace composed model names.");

#if MJR_ROS_VERSION == ROS_1
	module.def("set_ros1_logger_level", &SetRosOneLoggerLevel, py::arg("logger_name"), py::arg("level"),
	           "Set a roscpp/rosconsole logger to the given level ('debug', 'info', 'warn', 'error', 'fatal') "
	           "and notify roscpp of the change. Initializes roscpp as /mujoco_server first if not already done.");
#endif

	py::class_<SensorStreamSnapshot>(module, "_SensorStream")
	    .def_readonly("name", &SensorStreamSnapshot::name)
	    .def_readonly("is_public", &SensorStreamSnapshot::is_public);

	py::class_<SensorsView>(module, "_SensorHub")
	    .def("empty", &SensorsView::Empty)
	    .def("names", &SensorsView::Names)
	    .def_property_readonly(
	        "native", [](const SensorsView &view) { return SensorsView{ view.state, SensorProviderKind::kNative }; })
	    .def_property_readonly(
	        "custom", [](const SensorsView &view) { return SensorsView{ view.state, SensorProviderKind::kCustom }; })
	    .def("__getitem__", &SensorsView::Get)
	    .def("__contains__", &SensorsView::Contains);

	py::class_<PhysicsLock>(module, "_PhysicsLock")
	    .def("__enter__",
	         [](const PhysicsLock &lock) {
		         lock.Enter();
		         return lock;
	         })
	    .def("__exit__", [](const PhysicsLock &lock, const py::object &, const py::object &, const py::object &) {
		    lock.Exit();
		    return false;
	    });

	py::class_<BatchEditContext>(module, "_BatchEdit")
	    .def("__enter__",
	         [](const BatchEditContext &batch) {
		         batch.Enter();
		         return batch;
	         })
	    .def("__exit__", [](const BatchEditContext &batch, const py::object &type, const py::object &,
	                        const py::object &) { return batch.Exit(type); });

	py::class_<LiveView>(module, "_LiveView")
	    .def("__getattr__", &LiveView::Get)
	    .def("__setattr__", &LiveView::Set)
	    .def("__dir__", [](const LiveView &view) { return ViewFieldNames(view.kind); });

	py::class_<SimInfo>(module, "_SimInfo")
	    .def_readonly("model_path", &SimInfo::model_path)
	    .def_readonly("model_valid", &SimInfo::model_valid)
	    .def_readonly("paused", &SimInfo::paused)
	    .def_readonly("pending_sim_steps", &SimInfo::pending_sim_steps)
	    .def_readonly("rt_setting", &SimInfo::rt_setting)
	    .def("__repr__", [](const SimInfo &info) {
		    return "<SimInfo model_path='" + info.model_path + "' model_valid=" + (info.model_valid ? "true" : "false") +
		           " paused=" + (info.paused ? "true" : "false") + ">";
	    });

	py::class_<StudioHost, std::shared_ptr<StudioHost>>(module, "_StudioHost")
	    .def(py::init<const std::string &, const std::string &, const py::object &, const std::string &, double>(),
	         py::arg("admin_hash") = std::string(), py::arg("params_file") = std::string(),
	         py::arg("runtime_options") = py::none(), py::arg("model_path") = std::string(),
	         py::arg("startup_timeout") = 30.0)
	    .def("shutdown", &StudioHost::Shutdown)
	    .def("step", &StudioHost::Step, py::arg("num_steps") = 1, py::arg("blocking") = true)
	    .def("toggle_paused", &StudioHost::TogglePaused, py::arg("paused"), py::arg("admin_hash") = "")
	    .def("set_rt_factor", &StudioHost::SetRealTimeFactor, py::arg("rt_factor"), py::arg("admin_hash") = "")
	    .def("attach_from_string", &StudioHost::AttachFromString, py::arg("mjcf"), py::arg("parent_name"),
	         py::arg("admin_hash") = "")
	    .def("attach_from_path", &StudioHost::AttachFromPath, py::arg("path"), py::arg("parent_name"),
	         py::arg("admin_hash") = "")
	    .def("attach_from_spec", &StudioHost::AttachFromSpec, py::arg("spec"), py::arg("parent_name"),
	         py::arg("admin_hash") = "")
	    .def("detach_body", &StudioHost::DetachBody, py::arg("body_name"), py::arg("admin_hash") = "")
	    .def("reset", &StudioHost::Reset, py::arg("admin_hash") = "")
	    .def("reload", &StudioHost::Reload, py::arg("admin_hash") = "")
	    .def("reload_world", &StudioHost::ReloadWorld, py::arg("admin_hash") = "")
	    .def("lock", &StudioHost::Lock)
	    .def("batch_edit", &StudioHost::BatchEdit)
	    .def_property_readonly("model", &StudioHost::Model)
	    .def_property_readonly("data", &StudioHost::Data)
	    .def_property_readonly("model_generation", &StudioHost::ModelGeneration)
	    .def_property_readonly("rt_factor", &StudioHost::RealTimeFactor)
	    .def("get_gravity", &StudioHost::Gravity)
	    .def("set_gravity", &StudioHost::SetGravity, py::arg("gravity"), py::arg("admin_hash") = "")
	    .def_property_readonly("runtime_options", &StudioHost::RuntimeOptions)
	    .def("apply_runtime_options", &StudioHost::ApplyRuntimeOptions, py::arg("values"))
	    .def_property_readonly("is_running", &StudioHost::IsRunning)
	    .def_property_readonly("model_valid", &StudioHost::ModelValid)
	    .def_property_readonly("eval_mode", &StudioHost::EvalMode)
	    .def_property_readonly("sim_info", &StudioHost::Info)
	    .def_property_readonly("plugin_stats", &StudioHost::PluginStats)
	    .def_property_readonly("plugins", &StudioHost::Plugins)
	    .def_property_readonly("plugin_names", &StudioHost::PluginNames)
	    .def_property_readonly("sensors", &StudioHost::Sensors)
	    .def_property_readonly("handle_namespace", &StudioHost::HandleNamespace);
}

} // namespace mujoco_nexus::ros::python
