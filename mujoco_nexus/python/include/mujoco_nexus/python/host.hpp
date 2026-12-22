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

#pragma once

#include <mujoco_nexus/python/bindings.hpp>
#include <mujoco_nexus/python/live_views.hpp>

#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/package_resolver.hpp>
#include <mujoco_nexus/runtime_options.hpp>
#include <mujoco_nexus/studio/attach_detach_service.hpp>
#include <mujoco_nexus/studio/control_api_service.hpp>
#include <mujoco_nexus/studio/studio_server.hpp>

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

namespace mujoco_nexus::python {

using Clock = std::chrono::steady_clock;

constexpr auto kQuitTimeout  = std::chrono::seconds(10);
constexpr char kNotRunning[] = "the Studio host of this MujocoEnv is not running (shut down or quit)";

using mujoco_nexus::studio::ServiceOutcome;

/// A gated read or call that returns a value.
template <typename T>
struct Valued : ServiceOutcome
{
	T value = T();
};

/// A failed outcome as the exception Python callers get: a closed gate is "not running", an argument the host cannot
/// honor is a ValueError, every other refusal (wrong admin hash included) a RuntimeError with the host's reason.
[[noreturn]] inline void ThrowOutcome(const ServiceOutcome &outcome)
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

inline std::vector<RuntimeOptionInput> RuntimeOptionInputsFromDict(const py::dict &values)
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

[[noreturn]] inline void ThrowRuntimeOptionsError(const RuntimeOptionsError &error)
{
	const std::string message = (error.field.empty() ? std::string() : error.field + ": ") + error.message;
	if (error.field.empty()) {
		throw std::runtime_error(message);
	}
	throw py::value_error(message);
}

/// What a flavor's server calls back into while it runs. The host fills it; a flavor passes the hooks to its server.
struct HostEmbedding
{
	std::string admin_hash;
	std::function<bool()> quit_requested;
	/// The one ControlApiGate of this host's Core. A flavor whose server already owns one hands that over; a flavor
	/// without one creates it in on_ready and calls this before.
	std::function<void(const std::shared_ptr<mujoco_nexus::studio::ControlApiGate> &)> on_control_api;
	/// `extra` is whatever the flavor wants its Python surface to reach while the handle is valid (may be null).
	std::function<void(mujoco_nexus::studio::StudioServerHandle &, void *extra)> on_ready;
	std::function<void()> on_quitting;
	std::optional<RuntimeOptionsPatch> runtime_options;
};

/// The part of a host that differs between middleware flavors: how the Simulation Server is started and stopped.
/// The host owns the worker thread, the Lease and everything Python sees; a flavor only runs the server.
class HostFlavor
{
public:
	virtual ~HostFlavor() = default;
	/// Before Studio starts, GIL held. A throw aborts the host.
	virtual void Start() {}
	/// On the worker thread; blocks until Studio quits and returns its exit code.
	virtual int RunServer(const HostEmbedding &embedding) = 0;
	/// After Studio stopped, GIL released. Empty on success, else why it could not stop.
	virtual std::string Stop() { return {}; }
	/// Studio did not stop: the abandoned thread still uses what Start made, so release without destroying it.
	virtual void Abandon() {}
	virtual std::string HandleNamespace() const { return {}; }
};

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

	// The Control API gate of this Core, the one every surface calls it through; guarded by `mutex`. Set
	// before ready and kept after quit: a call through it then answers "host closed" without reaching the Core.
	std::shared_ptr<mujoco_nexus::studio::ControlApiGate> gate;

	// Exclusive while the Studio thread invalidates the handle, shared around every call through it. Covers the
	// handle and `extra`; Core calls go through `gate` instead.
	std::shared_mutex lease_mutex;
	mujoco_nexus::studio::StudioServerHandle *handle = nullptr;
	/// Whatever the flavor's server hands over when it is ready (the ROS flavor: its SensorHub); valid like the handle.
	void *extra = nullptr;

	// The one active env.lock(); guarded by hold_mutex.
	std::mutex hold_mutex;
	std::shared_ptr<PhysicsHold> hold;

	// The one active env.batch_edit(); guarded by hold_mutex.
	std::shared_ptr<BatchEdit> batch;
};

class Lease
{
public:
	explicit Lease(HostState &state) : lock_(state.lease_mutex), handle_(state.handle), extra_(state.extra)
	{
		if (handle_ == nullptr) {
			throw std::runtime_error(kNotRunning);
		}
	}
	mujoco_nexus::studio::StudioServerHandle &handle() const { return *handle_; }
	middleware::MiddlewareCore &core() const { return handle_->core(); }
	template <typename T>
	T &extra() const
	{
		return *static_cast<T *>(extra_);
	}

private:
	std::shared_lock<std::shared_mutex> lock_;
	mujoco_nexus::studio::StudioServerHandle *handle_;
	void *extra_;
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
inline std::shared_ptr<PhysicsHold> OwnedHold(HostState &state)
{
	std::lock_guard<std::mutex> lock(state.hold_mutex);
	return state.hold && state.hold->owner == std::this_thread::get_id() ? state.hold : nullptr;
}

/// The batch the calling thread owns, if any.
inline std::shared_ptr<BatchEdit> OwnedBatch(HostState &state)
{
	std::lock_guard<std::mutex> lock(state.hold_mutex);
	return state.batch && state.batch->owner == std::this_thread::get_id() ? state.batch : nullptr;
}

/// Shutdown path: a hold would keep Studio's thread from ever quitting.
inline void ReleaseHold(HostState &state)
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
inline std::atomic<bool> host_alive{ false };

class StudioHost
{
protected:
	StudioHost(std::shared_ptr<HostFlavor> flavor, const std::string &admin_hash, const py::object &runtime_options,
	           const std::string &model_path, double startup_timeout)
	    : flavor_(std::move(flavor)), model_path_(model_path)
	{
		if (!(startup_timeout > 0)) {
			throw py::value_error("startup_timeout must be positive");
		}
		HostEmbedding embedding;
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
			flavor_->Start();
		} catch (...) {
			host_alive.store(false);
			throw;
		}
		StartStudio(admin_hash, std::move(embedding), startup_timeout);
	}

public:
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

	/// Idempotent. Throws when Studio or the flavor did not stop in time; the stuck thread is abandoned and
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
				failure = flavor_->Stop();
			} else {
				flavor_->Abandon();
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

	const std::shared_ptr<HostState> &State() const { return state_; }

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

	/// The flavor's namespace for this host's interfaces (the ROS node namespace); empty when it has none.
	std::string HandleNamespace() const { return flavor_->HandleNamespace(); }

private:
	/// Runs `fn(core)` behind the Control API gate, with the GIL released. The gate is the same one the flavor's
	/// services use, so a call that is still running when Studio quits is drained, and one that arrives later is
	/// refused.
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

	void StartStudio(const std::string &admin_hash, HostEmbedding embedding, double startup_timeout)
	{
		state_                   = std::make_shared<HostState>();
		auto state               = state_;
		embedding.admin_hash     = admin_hash;
		embedding.quit_requested = [state] { return state->quit.load(); };
		embedding.on_control_api = [state](const std::shared_ptr<mujoco_nexus::studio::ControlApiGate> &gate) {
			std::lock_guard<std::mutex> lock(state->mutex);
			state->gate = gate;
		};
		embedding.on_ready = [state](mujoco_nexus::studio::StudioServerHandle &handle, void *extra) {
			{
				std::unique_lock<std::shared_mutex> lease(state->lease_mutex);
				state->handle = &handle;
				state->extra  = extra;
			}
			{
				std::lock_guard<std::mutex> lock(state->mutex);
				state->ready = true;
			}
			state->changed.notify_all();
		};
		embedding.on_quitting = [state] {
			std::unique_lock<std::shared_mutex> lease(state->lease_mutex);
			state->handle = nullptr;
			state->extra  = nullptr;
		};

		// The thread keeps the flavor alive: an abandoned Studio thread may outlive this host.
		auto run = [flavor = flavor_, embedding]() { return flavor->RunServer(embedding); };
		worker_  = std::thread([state, run]() mutable {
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
					ros_failure = flavor_->Stop();
				} else {
					flavor_->Abandon();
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

	std::shared_ptr<HostFlavor> flavor_;
	std::string model_path_;
	std::shared_ptr<HostState> state_;
	std::thread worker_;
	bool shut_down_ = false;
};

/// `load_model_from_description(urdf, srdf, ...)`: a compiled model and data from a URDF and SRDF with no simulation
/// running. `resolver` turns `package://` mesh URIs into paths; empty refuses them.
void DefineLoadModelFromDescription(py::module_ &module, mujoco_nexus::PackageResolver resolver);

/// Registers `Host` (the flavor's StudioHost subclass) with the methods every flavor offers and returns the class so
/// the flavor adds its constructor and its own members. Registered `py::module_local`.
template <class Host>
py::class_<Host, std::shared_ptr<Host>> BindStudioHost(py::module_ &module, const char *name)
{
	return py::class_<Host, std::shared_ptr<Host>>(module, name, py::module_local())
	    .def("shutdown", &Host::Shutdown)
	    .def("step", &Host::Step, py::arg("num_steps") = 1, py::arg("blocking") = true)
	    .def("toggle_paused", &Host::TogglePaused, py::arg("paused"), py::arg("admin_hash") = "")
	    .def("set_rt_factor", &Host::SetRealTimeFactor, py::arg("rt_factor"), py::arg("admin_hash") = "")
	    .def("attach_from_string", &Host::AttachFromString, py::arg("mjcf"), py::arg("parent_name"),
	         py::arg("admin_hash") = "")
	    .def("attach_from_path", &Host::AttachFromPath, py::arg("path"), py::arg("parent_name"),
	         py::arg("admin_hash") = "")
	    .def("attach_from_spec", &Host::AttachFromSpec, py::arg("spec"), py::arg("parent_name"),
	         py::arg("admin_hash") = "")
	    .def("detach_body", &Host::DetachBody, py::arg("body_name"), py::arg("admin_hash") = "")
	    .def("reset", &Host::Reset, py::arg("admin_hash") = "")
	    .def("reload", &Host::Reload, py::arg("admin_hash") = "")
	    .def("reload_world", &Host::ReloadWorld, py::arg("admin_hash") = "")
	    .def("lock", &Host::Lock)
	    .def("batch_edit", &Host::BatchEdit)
	    .def_property_readonly("model", &Host::Model)
	    .def_property_readonly("data", &Host::Data)
	    .def_property_readonly("model_generation", &Host::ModelGeneration)
	    .def_property_readonly("rt_factor", &Host::RealTimeFactor)
	    .def("get_gravity", &Host::Gravity)
	    .def("set_gravity", &Host::SetGravity, py::arg("gravity"), py::arg("admin_hash") = "")
	    .def_property_readonly("runtime_options", &Host::RuntimeOptions)
	    .def("apply_runtime_options", &Host::ApplyRuntimeOptions, py::arg("values"))
	    .def_property_readonly("is_running", &Host::IsRunning)
	    .def_property_readonly("model_valid", &Host::ModelValid)
	    .def_property_readonly("eval_mode", &Host::EvalMode)
	    .def_property_readonly("sim_info", &Host::Info)
	    .def_property_readonly("plugin_stats", &Host::PluginStats)
	    .def_property_readonly("plugins", &Host::Plugins)
	    .def_property_readonly("plugin_names", &Host::PluginNames)
	    .def_property_readonly("handle_namespace", &Host::HandleNamespace);
}

} // namespace mujoco_nexus::python
