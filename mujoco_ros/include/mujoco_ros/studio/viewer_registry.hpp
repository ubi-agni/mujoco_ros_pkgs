#pragma once

#include <cstdint>
#include <map>
#include <mutex>
#include <optional>

namespace mujoco_ros::studio {

using ViewerConnectionId = std::uint64_t;

enum class ViewerRole
{
	Active,
	Passive
};
enum class ViewerKind
{
	Native,
	Web
};
enum class ActiveSlotState
{
	Occupied,
	Vacant
};

class ViewerRegistry;

/// Proof that the holder was Active when an Active-only operation started. Empty for Passive or unknown connections.
/// Short-lived: it covers one mutate call and is never a session; the role itself ends on disconnect.
class ActiveOperation
{
public:
	ActiveOperation() = default;
	explicit operator bool() const { return granted_; }

private:
	friend class ViewerRegistry;
	explicit ActiveOperation(bool granted) : granted_(granted) {}
	bool granted_ = false;
};

/**
 * Host authority for Active/Passive viewer roles. Exactly one Active viewer at a time.
 * The Active slot only changes hands through TryTakeControl on a vacant slot: no stealing and no promotion
 * when the Active viewer disconnects. Web connections stay Passive unless the host explicitly allows Web Active.
 * Thread-safe.
 */
class ViewerRegistry
{
public:
	explicit ViewerRegistry(bool allow_web_active = false) : allow_web_active_(allow_web_active) {}

	/// Active only when the slot is vacant and no Native viewer is registered; otherwise Passive.
	/// Throws std::invalid_argument if the id is already registered.
	ViewerRole Register(ViewerConnectionId id, ViewerKind kind);

	/// Returns false for an unknown id. Vacates the Active slot when the Active viewer leaves.
	bool Unregister(ViewerConnectionId id);

	std::optional<ViewerRole> Role(ViewerConnectionId id) const;
	ActiveSlotState ActiveSlot() const;

	/// Vacant-only. False when the slot is occupied, the id is unknown, or Web Active is not allowed.
	bool TryTakeControl(ViewerConnectionId id);

	/// Empty unless `id` currently holds the Active role.
	ActiveOperation TryAcquireActiveOperation(ViewerConnectionId id) const;

private:
	struct Entry
	{
		ViewerKind kind;
		ViewerRole role;
	};

	bool allow_web_active_;
	mutable std::mutex mutex_;
	std::map<ViewerConnectionId, Entry> viewers_;
	std::optional<ViewerConnectionId> active_;
};

} // namespace mujoco_ros::studio
