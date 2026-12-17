#pragma once

#include <mujoco_nexus/generation.hpp>
#include <mujoco_nexus/plugin_adapter.hpp>

#include <atomic>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <shared_mutex>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace mujoco_nexus {

struct PluginLoadFailure
{
	std::string name;
	std::string type;
	std::string error;
	std::string phase;
};

class GeomPairBinding
{
private:
	struct State
	{
		explicit State(IGeomPairConsumer &owner) : consumer(owner), can_suppress(owner.CanSuppress()) {}

		IGeomPairConsumer &consumer;
		const bool can_suppress;
		std::atomic<bool> accepting{ true };
		std::shared_mutex mutex;
	};

public:
	class Lease
	{
	public:
		Lease(Lease &&) noexcept = default;
		IGeomPairConsumer &Consumer() const { return state_->consumer; }
		bool CanSuppress() const { return state_->can_suppress; }

	private:
		friend class GeomPairBinding;
		Lease(std::shared_ptr<State> state, std::shared_lock<std::shared_mutex> lock)
		    : state_(std::move(state)), lock_(std::move(lock))
		{
		}

		std::shared_ptr<State> state_;
		std::shared_lock<std::shared_mutex> lock_;
	};

	GeomPairBinding() = default;
	ModelGeneration Model() const { return model_generation_; }
	PluginGeneration Generation() const { return generation_; }

	// The stepping thread holds a lease until its collision workers have finished.
	// Release it on that thread before initiating quiescence or rebinding.
	std::optional<Lease> Acquire() const;

private:
	friend class PluginHost;
	GeomPairBinding(ModelGeneration model_generation, PluginGeneration generation, const std::shared_ptr<State> &state,
	                std::function<void(const std::string &)> log_debug = {})
	    : model_generation_(model_generation)
	    , generation_(generation)
	    , state_(state)
	    , log_debug_(std::move(log_debug))
	    , last_acquire_log_(std::make_shared<std::atomic<int>>(-1))
	{
	}

	ModelGeneration model_generation_;
	PluginGeneration generation_;
	std::weak_ptr<State> state_;
	std::function<void(const std::string &)> log_debug_;
	std::shared_ptr<std::atomic<int>> last_acquire_log_;
};

struct PluginLoadReport
{
	ModelGeneration model_generation;
	PluginGeneration generation;
	std::vector<PluginStat> statistics;
	std::vector<PluginLoadFailure> failures;
	GeomPairBinding geom_pairs;
};

class PluginHost;

namespace middleware {
class MiddlewareCore;
}

/// Closes PluginHandle admission and waits for every already admitted call to return.
class PluginHandleAccessState
{
public:
	static std::shared_ptr<PluginHandleAccessState> Create()
	{
		return std::shared_ptr<PluginHandleAccessState>(new PluginHandleAccessState());
	}

	class Lease
	{
	public:
		Lease(Lease &&other) noexcept : state_(std::exchange(other.state_, nullptr)) {}
		Lease &operator=(Lease &&)      = delete;
		Lease(const Lease &)            = delete;
		Lease &operator=(const Lease &) = delete;
		~Lease()
		{
			if (state_) {
				state_->Release();
			}
		}

	private:
		explicit Lease(PluginHandleAccessState *state) : state_(state) {}
		PluginHandleAccessState *state_;
		friend class PluginHandleAccessState;
	};

	Lease Acquire()
	{
		std::lock_guard<std::mutex> lock(mutex_);
		if (closed_) {
			throw std::runtime_error("plugin handle belongs to a destroyed Middleware Core");
		}
		++active_;
		return Lease(this);
	}

	void CloseAndWait()
	{
		std::unique_lock<std::mutex> lock(mutex_);
		closed_ = true;
		condition_.wait(lock, [this] { return active_ == 0; });
	}

private:
	void Release()
	{
		std::lock_guard<std::mutex> lock(mutex_);
		if (--active_ == 0) {
			condition_.notify_all();
		}
	}

	std::mutex mutex_;
	std::condition_variable condition_;
	std::size_t active_ = 0;
	bool closed_        = false;

	PluginHandleAccessState() = default;
};

class PluginHandle
{
public:
	PluginHandle() = default;

	const std::string &Name() const { return name_; }
	const std::string &Type() const { return type_; }
	PluginGeneration Generation() const { return generation_; }
	ModelGeneration Model() const { return model_generation_; }

	// Defined in middleware/middleware_core.hpp (the Core resolves the handle).
	template <typename Func>
	decltype(auto) WithAccess(Func &&func) const;

	template <typename Backend, typename Func>
	decltype(auto) WithBackend(Func &&func) const;

private:
	// Handles are minted by the Middleware Core, which owns the Plugin Host; they never reference MujocoEnv.
	friend class middleware::MiddlewareCore;
	PluginHandle(middleware::MiddlewareCore *core, std::shared_ptr<PluginHandleAccessState> access_state,
	             ModelGeneration model_generation, PluginGeneration generation, std::string name, std::string type)
	    : core_(core)
	    , access_state_(std::move(access_state))
	    , model_generation_(model_generation)
	    , generation_(generation)
	    , name_(std::move(name))
	    , type_(std::move(type))
	{
	}

	middleware::MiddlewareCore *core_ = nullptr;
	std::shared_ptr<PluginHandleAccessState> access_state_;
	ModelGeneration model_generation_;
	PluginGeneration generation_;
	std::string name_;
	std::string type_;
};

class ScopedPluginAccess
{
public:
	ScopedPluginAccess(ScopedPluginAccess &&) noexcept            = default;
	ScopedPluginAccess &operator=(ScopedPluginAccess &&) noexcept = default;
	ScopedPluginAccess(const ScopedPluginAccess &)                = delete;
	ScopedPluginAccess &operator=(const ScopedPluginAccess &)     = delete;

	PluginGeneration Generation() const { return generation_; }
	ModelGeneration Model() const { return model_generation_; }
	std::vector<PluginStat> Statistics() const;
	IPluginAdapter *Adapter(const std::string &name, const std::string &type) const;

	template <typename Backend>
	Backend *BackendObject(const std::string &name, const std::string &type) const
	{
		auto *adapter = Adapter(name, type);
		void *object  = adapter->BackendObject();
		if (object == nullptr) {
			throw std::runtime_error("plugin adapter has no backend object for '" + name + "'");
		}
		return static_cast<Backend *>(object);
	}

private:
	friend class PluginHost;
	ScopedPluginAccess(PluginHost *host, std::unique_lock<std::mutex> lock, ModelGeneration model_generation,
	                   PluginGeneration generation)
	    : host_(host), lock_(std::move(lock)), model_generation_(model_generation), generation_(generation)
	{
	}

	PluginHost *host_ = nullptr;
	std::unique_lock<std::mutex> lock_;
	ModelGeneration model_generation_;
	PluginGeneration generation_;
};

class PluginHost
{
public:
	explicit PluginHost(IPluginAdapterFactory &factory, std::function<void(const std::string &)> log_debug = {})
	    : factory_(factory), log_debug_(std::move(log_debug))
	{
	}
	~PluginHost();

	PluginHost(const PluginHost &)            = delete;
	PluginHost &operator=(const PluginHost &) = delete;

	PluginLoadReport LoadGeneration(const mjModel *, mjData *, ModelGeneration, PluginGeneration);
	void QuiesceAndDestroy();

	void DispatchControl(ModelGeneration, const mjModel *, mjData *);
	void DispatchPassive(ModelGeneration, const mjModel *, mjData *);
	void DispatchRender(ModelGeneration, const mjModel *, mjData *, mjvScene *);
	void DispatchLastStage(ModelGeneration, const mjModel *, mjData *);
	void Reset(ModelGeneration);
	void NotifyGeometryChanged(ModelGeneration, const mjModel *, mjData *, int geom_id);

	std::vector<PluginStat> Statistics() const;
	std::vector<PluginStat> ActiveStatistics() const;
	std::vector<PluginLoadFailure> Diagnostics() const;
	std::size_t ReadyCount() const;
	ModelGeneration ActiveModelGeneration() const;
	ScopedPluginAccess AcquireScopedAccess();
	ScopedPluginAccess AcquireScopedAccess(PluginGeneration expected_generation);
	ScopedPluginAccess AcquireScopedAccess(ModelGeneration expected_model_generation,
	                                       PluginGeneration expected_generation);

private:
	friend class ScopedPluginAccess;

	struct Entry
	{
		std::unique_ptr<IPluginAdapter> adapter;
		bool ready = false;
	};

	void Quiesce();
	IPluginAdapter *FindAdapterLocked(const std::string &name, const std::string &type) const;
	bool ValidateModelGenerationLocked(ModelGeneration model_generation) const;
	void RecordFailureLocked(const IPluginAdapter &adapter, const char *phase, const std::string &error) const;

	template <auto MemberFn, typename... Args>
	void DispatchReadyLocked(ModelGeneration model_generation, const char *phase, const char *operation, Args &&...args);

	IPluginAdapterFactory &factory_;
	std::function<void(const std::string &)> log_debug_;
	// Load and quiescence release the callback lock around plugin code and worker drain.
	std::mutex lifecycle_mutex_;
	mutable std::mutex mutex_;
	std::vector<Entry> entries_;
	std::shared_ptr<GeomPairBinding::State> geom_pairs_;
	ModelGeneration model_generation_;
	PluginGeneration generation_;
	bool generation_active_ = false;
	mutable std::vector<PluginLoadFailure> diagnostics_;
};

} // namespace mujoco_nexus
