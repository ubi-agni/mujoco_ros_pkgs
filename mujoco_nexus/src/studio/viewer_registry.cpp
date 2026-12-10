#include <mujoco_nexus/studio/viewer_registry.hpp>

#include <algorithm>
#include <stdexcept>
#include <string>

namespace mujoco_nexus::studio {

ViewerRole ViewerRegistry::Register(ViewerConnectionId id, ViewerKind kind)
{
	std::lock_guard<std::mutex> lock(mutex_);
	if (viewers_.count(id)) {
		throw std::invalid_argument("viewer connection " + std::to_string(id) + " is already registered");
	}
	// Joining while Native peers exist never fills a vacated slot: only an explicit TryTakeControl may.
	const bool native_present =
	    std::any_of(viewers_.begin(), viewers_.end(), [](const auto &v) { return v.second.kind == ViewerKind::Native; });
	const bool grant_active = !active_ && !native_present && (kind == ViewerKind::Native || allow_web_active_);
	viewers_[id]            = Entry{ kind, grant_active ? ViewerRole::Active : ViewerRole::Passive };
	if (grant_active) {
		active_ = id;
	}
	return viewers_[id].role;
}

void ViewerRegistry::RegisterPassive(ViewerConnectionId id, ViewerKind kind)
{
	std::lock_guard<std::mutex> lock(mutex_);
	if (viewers_.count(id)) {
		throw std::invalid_argument("viewer connection " + std::to_string(id) + " is already registered");
	}
	viewers_[id] = Entry{ kind, ViewerRole::Passive };
}

bool ViewerRegistry::Unregister(ViewerConnectionId id)
{
	std::lock_guard<std::mutex> lock(mutex_);
	if (viewers_.erase(id) == 0) {
		return false;
	}
	if (active_ == id) {
		active_.reset();
	}
	return true;
}

std::optional<ViewerRole> ViewerRegistry::Role(ViewerConnectionId id) const
{
	std::lock_guard<std::mutex> lock(mutex_);
	auto it = viewers_.find(id);
	if (it == viewers_.end()) {
		return std::nullopt;
	}
	return it->second.role;
}

ActiveSlotState ViewerRegistry::ActiveSlot() const
{
	std::lock_guard<std::mutex> lock(mutex_);
	return active_ ? ActiveSlotState::Occupied : ActiveSlotState::Vacant;
}

std::optional<ViewerKind> ViewerRegistry::ActiveKind() const
{
	std::lock_guard<std::mutex> lock(mutex_);
	if (!active_) {
		return std::nullopt;
	}
	auto it = viewers_.find(*active_);
	if (it == viewers_.end()) {
		throw std::logic_error("active viewer " + std::to_string(*active_) + " is not registered");
	}
	return it->second.kind;
}

bool ViewerRegistry::TryTakeControl(ViewerConnectionId id)
{
	std::lock_guard<std::mutex> lock(mutex_);
	auto it = viewers_.find(id);
	if (it == viewers_.end() || active_) {
		return false;
	}
	if (it->second.kind == ViewerKind::Web && !allow_web_active_) {
		return false;
	}
	it->second.role = ViewerRole::Active;
	active_         = id;
	return true;
}

bool ViewerRegistry::TryStealControl(ViewerConnectionId id)
{
	std::lock_guard<std::mutex> lock(mutex_);
	auto it = viewers_.find(id);
	if (it == viewers_.end() || !active_ || *active_ == id) {
		return false;
	}
	if (it->second.kind == ViewerKind::Web && !allow_web_active_) {
		return false;
	}
	auto holder = viewers_.find(*active_);
	if (holder == viewers_.end()) {
		throw std::logic_error("active viewer " + std::to_string(*active_) + " is not registered");
	}
	// Only a Web holder can be displaced: Native Active is never stolen, whether by Web or by another Native viewer.
	if (holder->second.kind != ViewerKind::Web) {
		return false;
	}
	holder->second.role = ViewerRole::Passive;
	it->second.role     = ViewerRole::Active;
	active_             = id;
	return true;
}

ActiveOperation ViewerRegistry::TryAcquireActiveOperation(ViewerConnectionId id) const
{
	std::lock_guard<std::mutex> lock(mutex_);
	return ActiveOperation(active_ == id);
}

} // namespace mujoco_nexus::studio
