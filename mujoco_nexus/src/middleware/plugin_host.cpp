#include <mujoco_nexus/collision_override.hpp>
#include <mujoco_nexus/plugin_host.hpp>

#include <algorithm>
#include <exception>
#include <string>
#include <utility>

namespace mujoco_nexus {

namespace {

PluginLoadFailure MakeFailure(const IPluginAdapter *adapter, const char *phase, std::string error)
{
	PluginLoadFailure failure;
	failure.phase = phase;
	failure.error = std::move(error);
	if (adapter == nullptr) {
		failure.name = "<unknown>";
		failure.type = "<unknown>";
		return failure;
	}
	try {
		failure.name = adapter->Name();
	} catch (...) {
		failure.name = "<unknown>";
	}
	try {
		failure.type = adapter->Type();
	} catch (...) {
		failure.type = "<unknown>";
	}
	return failure;
}

std::string ExceptionMessage(const char *operation)
{
	try {
		throw;
	} catch (const std::exception &exception) {
		return exception.what();
	} catch (...) {
		return std::string("plugin adapter ") + operation + " threw an unknown exception";
	}
}

} // namespace

std::optional<GeomPairBinding::Lease> GeomPairBinding::Acquire() const
{
	auto emit_edge = [this](bool acquired) {
		if (!last_acquire_log_) {
			return;
		}
		const int state = acquired ? 1 : 0;
		if (last_acquire_log_->exchange(state) != state && log_debug_) {
			log_debug_((acquired ? "Geom-pair lease acquired (generation=" : "Geom-pair lease denied (generation=") +
			           std::to_string(generation_.value()) + ")");
		}
	};

	auto state = state_.lock();
	if (!state || !state->accepting.load()) {
		emit_edge(false);
		return std::nullopt;
	}

	std::shared_lock lock(state->mutex);
	if (!state->accepting.load()) {
		emit_edge(false);
		return std::nullopt;
	}
	emit_edge(true);
	return Lease(std::move(state), std::move(lock));
}

PluginHost::~PluginHost()
{
	QuiesceAndDestroy();
}

PluginLoadReport PluginHost::LoadGeneration(const mjModel *model, mjData *data, ModelGeneration model_generation,
                                            PluginGeneration generation)
{
	std::lock_guard lifecycle_lock(lifecycle_mutex_);
	Quiesce();

	std::unique_lock<std::mutex> lock(mutex_);
	PluginLoadReport report;
	report.model_generation = model_generation;
	report.generation       = generation;
	report.geom_pairs       = GeomPairBinding(model_generation, generation, nullptr, log_debug_);
	model_generation_       = model_generation;
	generation_             = generation;
	diagnostics_.clear();
	auto report_failure = [this, &report](PluginLoadFailure failure) {
		report.failures.push_back(failure);
		diagnostics_.push_back(std::move(failure));
	};

	std::vector<std::unique_ptr<IPluginAdapter>> adapters;
	try {
		adapters = factory_.CreateAdapters();
	} catch (const std::exception &exception) {
		report_failure({ "<factory>", "<factory>", exception.what(), "factory" });
		generation_active_ = true;
		return report;
	} catch (...) {
		report_failure({ "<factory>", "<factory>", "plugin adapter factory threw an unknown exception", "factory" });
		generation_active_ = true;
		return report;
	}

	entries_.clear();
	for (auto &adapter : adapters) {
		entries_.push_back(Entry{ std::move(adapter), false });
	}

	std::vector<bool> loaded_entries(entries_.size(), false);
	for (std::size_t index = 0; index < entries_.size(); ++index) {
		auto &entry = entries_[index];
		if (!entry.adapter) {
			report_failure({ "<null>", "<null>", "plugin adapter factory returned null", "factory" });
			continue;
		}
		const auto identity = [&, index]() {
			try {
				return std::pair<std::string, std::string>(entries_[index].adapter->Name(),
				                                           entries_[index].adapter->Type());
			} catch (...) {
				return std::pair<std::string, std::string>("<unknown>", "<unknown>");
			}
		}();
		std::string error;
		bool loaded             = false;
		IPluginAdapter *adapter = entry.adapter.get();
		lock.unlock();
		try {
			loaded = adapter->Load(model, data, error);
		} catch (const std::exception &exception) {
			error = exception.what();
		} catch (...) {
			error = "plugin adapter Load threw an unknown exception";
		}
		lock.lock();
		if (!loaded) {
			if (error.empty()) {
				error = "plugin adapter Load returned false without a diagnostic";
			}
			report_failure({ identity.first, identity.second, std::move(error), "load" });
		} else {
			loaded_entries[index] = true;
		}
	}

	for (auto &entry : entries_) {
		if (!entry.adapter) {
			continue;
		}
		try {
			report.statistics.push_back(entry.adapter->Statistics());
		} catch (const std::exception &exception) {
			auto failure = MakeFailure(entry.adapter.get(), "statistics", exception.what());
			report_failure(failure);
			PluginStat fallback;
			fallback.name = failure.name;
			fallback.type = failure.type;
			report.statistics.push_back(std::move(fallback));
		} catch (...) {
			auto failure =
			    MakeFailure(entry.adapter.get(), "statistics", "plugin adapter Statistics threw an unknown exception");
			report_failure(failure);
			PluginStat fallback;
			fallback.name = failure.name;
			fallback.type = failure.type;
			report.statistics.push_back(std::move(fallback));
		}
	}

	IPluginAdapter *owner = nullptr;
	for (std::size_t index = 0; index < entries_.size(); ++index) {
		if (!loaded_entries[index]) {
			continue;
		}
		auto &entry    = entries_[index];
		auto *consumer = entry.adapter->GeomPairConsumer();
		if (consumer && owner) {
			const auto existing_owner = MakeFailure(owner, "geom_pair_owner", {});
			const auto denied         = MakeFailure(entry.adapter.get(), "geom_pair_owner", {});
			report_failure(MakeFailure(entry.adapter.get(), "geom_pair_owner",
			                           "geom pair consumer already registered by '" + existing_owner.name + "'"));
			if (log_debug_) {
				log_debug_("Geom-pair owner denied for '" + denied.name + "': already owned by '" + existing_owner.name +
				           "'");
			}
			continue;
		}
		if (consumer && consumer->CanSuppress() && CollisionOverride::SpeculativeEnabled(model)) {
			report_failure(MakeFailure(
			    entry.adapter.get(), "geom_pair_suppress",
			    "CanSuppress contact override cannot guarantee native contact suppression while speculative CCD is "
			    "enabled; disable mjENBL_SPECULATIVE or set CanSuppress() false"));
			if (log_debug_) {
				log_debug_("Geom-pair suppress refused for '" + entry.adapter->Name() + "': speculative CCD is enabled");
			}
			continue;
		}
		try {
			entry.adapter->Activate();
			if (consumer) {
				geom_pairs_ = std::make_shared<GeomPairBinding::State>(*consumer);
				owner       = entry.adapter.get();
				if (log_debug_) {
					log_debug_("Geom-pair owner bound: '" + entry.adapter->Name() +
					           "' (can_suppress=" + (consumer->CanSuppress() ? "true" : "false") + ")");
				}
			}
			entry.ready = true;
		} catch (...) {
			report_failure(MakeFailure(entry.adapter.get(), "activate", ExceptionMessage("Activate")));
		}
	}

	report.geom_pairs  = GeomPairBinding(model_generation, generation, geom_pairs_, log_debug_);
	generation_active_ = true;
	return report;
}

void PluginHost::QuiesceAndDestroy()
{
	std::lock_guard lifecycle_lock(lifecycle_mutex_);
	Quiesce();
}

void PluginHost::Quiesce()
{
	std::vector<Entry> entries;
	std::shared_ptr<GeomPairBinding::State> binding;
	{
		std::lock_guard lock(mutex_);
		generation_active_ = false;
		entries.swap(entries_);
		binding = std::move(geom_pairs_);
		if (binding) {
			binding->accepting.store(false);
		}
	}

	// Workers may still be using the consumer. Wait without holding the plugin callback lock.
	if (binding) {
		std::unique_lock wait_for_leases(binding->mutex);
	}
}

bool PluginHost::ValidateModelGenerationLocked(ModelGeneration model_generation) const
{
	if (!generation_active_) {
		return false;
	}
	if (model_generation_ != model_generation) {
		throw std::runtime_error("plugin callback belongs to an inactive Model Generation");
	}
	return true;
}

void PluginHost::RecordFailureLocked(const IPluginAdapter &adapter, const char *phase, const std::string &error) const
{
	diagnostics_.push_back(MakeFailure(&adapter, phase, error));
}

template <auto MemberFn, typename... Args>
void PluginHost::DispatchReadyLocked(ModelGeneration model_generation, const char *phase, const char *operation,
                                     Args &&...args)
{
	std::lock_guard<std::mutex> lock(mutex_);
	if (!ValidateModelGenerationLocked(model_generation))
		return;
	for (auto &entry : entries_) {
		if (entry.ready) {
			try {
				(entry.adapter.get()->*MemberFn)(std::forward<Args>(args)...);
			} catch (...) {
				RecordFailureLocked(*entry.adapter, phase, ExceptionMessage(operation));
				throw;
			}
		}
	}
}

void PluginHost::DispatchControl(ModelGeneration model_generation, const mjModel *model, mjData *data)
{
	DispatchReadyLocked<&IPluginAdapter::Control>(model_generation, "control", "Control", model, data);
}

void PluginHost::DispatchPassive(ModelGeneration model_generation, const mjModel *model, mjData *data)
{
	DispatchReadyLocked<&IPluginAdapter::Passive>(model_generation, "passive", "Passive", model, data);
}

void PluginHost::DispatchRender(ModelGeneration model_generation, const mjModel *model, mjData *data, mjvScene *scene)
{
	DispatchReadyLocked<&IPluginAdapter::Render>(model_generation, "render", "Render", model, data, scene);
}

void PluginHost::DispatchLastStage(ModelGeneration model_generation, const mjModel *model, mjData *data)
{
	DispatchReadyLocked<&IPluginAdapter::LastStage>(model_generation, "last_stage", "LastStage", model, data);
}

void PluginHost::Reset(ModelGeneration model_generation)
{
	DispatchReadyLocked<&IPluginAdapter::Reset>(model_generation, "reset", "Reset");
}

void PluginHost::NotifyGeometryChanged(ModelGeneration model_generation, const mjModel *model, mjData *data,
                                       int geom_id)
{
	DispatchReadyLocked<&IPluginAdapter::GeometryChanged>(model_generation, "geometry", "GeometryChanged", model, data,
	                                                      geom_id);
}

std::vector<PluginStat> PluginHost::Statistics() const
{
	std::lock_guard<std::mutex> lock(mutex_);
	std::vector<PluginStat> statistics;
	statistics.reserve(entries_.size());
	for (const auto &entry : entries_) {
		try {
			statistics.push_back(entry.adapter->Statistics());
		} catch (...) {
			RecordFailureLocked(*entry.adapter, "statistics", ExceptionMessage("Statistics"));
			throw;
		}
	}
	return statistics;
}

std::vector<PluginStat> PluginHost::ActiveStatistics() const
{
	std::lock_guard<std::mutex> lock(mutex_);
	std::vector<PluginStat> statistics;
	for (const auto &entry : entries_) {
		if (entry.ready) {
			try {
				statistics.push_back(entry.adapter->Statistics());
			} catch (...) {
				RecordFailureLocked(*entry.adapter, "statistics", ExceptionMessage("Statistics"));
				throw;
			}
		}
	}
	return statistics;
}

std::vector<PluginLoadFailure> PluginHost::Diagnostics() const
{
	std::lock_guard<std::mutex> lock(mutex_);
	return diagnostics_;
}

std::size_t PluginHost::ReadyCount() const
{
	std::lock_guard<std::mutex> lock(mutex_);
	return static_cast<std::size_t>(
	    std::count_if(entries_.begin(), entries_.end(), [](const auto &entry) { return entry.ready; }));
}

ModelGeneration PluginHost::ActiveModelGeneration() const
{
	std::lock_guard<std::mutex> lock(mutex_);
	if (!generation_active_) {
		throw std::runtime_error("no active Model Generation");
	}
	return model_generation_;
}

ScopedPluginAccess PluginHost::AcquireScopedAccess()
{
	std::unique_lock<std::mutex> lock(mutex_);
	if (!generation_active_) {
		throw std::runtime_error("no active Plugin Generation");
	}
	return ScopedPluginAccess(this, std::move(lock), model_generation_, generation_);
}

ScopedPluginAccess PluginHost::AcquireScopedAccess(PluginGeneration expected_generation)
{
	std::unique_lock<std::mutex> lock(mutex_);
	if (!generation_active_ || generation_ != expected_generation) {
		throw std::runtime_error("plugin handle belongs to an inactive Plugin Generation");
	}
	return ScopedPluginAccess(this, std::move(lock), model_generation_, generation_);
}

ScopedPluginAccess PluginHost::AcquireScopedAccess(ModelGeneration expected_model_generation,
                                                   PluginGeneration expected_generation)
{
	std::unique_lock<std::mutex> lock(mutex_);
	if (!generation_active_ || model_generation_ != expected_model_generation || generation_ != expected_generation) {
		throw std::runtime_error("plugin handle belongs to an inactive Model or Plugin Generation");
	}
	return ScopedPluginAccess(this, std::move(lock), model_generation_, generation_);
}

IPluginAdapter *PluginHost::FindAdapterLocked(const std::string &name, const std::string &type) const
{
	for (const auto &entry : entries_) {
		if (entry.ready && entry.adapter->Name() == name && entry.adapter->Type() == type) {
			return entry.adapter.get();
		}
	}
	throw std::runtime_error("active plugin adapter not found: '" + name + "' of type '" + type + "'");
}

IPluginAdapter *ScopedPluginAccess::Adapter(const std::string &name, const std::string &type) const
{
	if (!lock_.owns_lock()) {
		throw std::runtime_error("plugin access scope is not active");
	}
	return host_->FindAdapterLocked(name, type);
}

std::vector<PluginStat> ScopedPluginAccess::Statistics() const
{
	if (!lock_.owns_lock()) {
		throw std::runtime_error("plugin access scope is not active");
	}
	std::vector<PluginStat> statistics;
	for (const auto &entry : host_->entries_) {
		if (entry.ready) {
			try {
				statistics.push_back(entry.adapter->Statistics());
			} catch (...) {
				host_->RecordFailureLocked(*entry.adapter, "statistics", ExceptionMessage("Statistics"));
				throw;
			}
		}
	}
	return statistics;
}

} // namespace mujoco_nexus
