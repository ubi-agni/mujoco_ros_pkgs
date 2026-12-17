#pragma once

#include <cstdint>
#include <map>
#include <mutex>
#include <optional>

namespace mujoco_nexus::studio {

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
 * A vacant slot is only filled by an explicit TryTakeControl: nobody is promoted when the Active viewer disconnects.
 * An occupied slot only changes hands through TryStealControl, and only upward: Native may take it from Web, Web may
 * take it from Web, Web never takes it from Native, and Native never takes it from Native. There is no queue.
 * Web viewers may hold Active by default; pass false for a Passive-only Web host. Thread-safe.
 */
class ViewerRegistry
{
public:
	explicit ViewerRegistry(bool allow_web_active = true) : allow_web_active_(allow_web_active) {}

	/// Active only when the slot is vacant and no Native viewer is registered; otherwise Passive.
	/// Throws std::invalid_argument if the id is already registered.
	ViewerRole Register(ViewerConnectionId id, ViewerKind kind);

	/// Registers a viewer that never fills the slot on joining, even when it is vacant and no Native viewer is
	/// registered. It can still become Active later through TryTakeControl or TryStealControl. For connections that
	/// only watch, such as the browsers on the Web `/state` stream. Throws std::invalid_argument if the id is
	/// already registered.
	void RegisterPassive(ViewerConnectionId id, ViewerKind kind);

	/// Returns false for an unknown id. Vacates the Active slot when the Active viewer leaves.
	bool Unregister(ViewerConnectionId id);

	std::optional<ViewerRole> Role(ViewerConnectionId id) const;
	ActiveSlotState ActiveSlot() const;
	/// Kind of the current Active holder; empty when the slot is vacant.
	std::optional<ViewerKind> ActiveKind() const;

	/// Vacant-only. False when the slot is occupied, the id is unknown, or Web Active is not allowed.
	bool TryTakeControl(ViewerConnectionId id);

	/// Takes an occupied slot from a lower-ranked holder (Native over Web, Web over Web). The prior holder stays
	/// registered as Passive. False for an unknown id, an id that is already Active, a vacant slot (use
	/// TryTakeControl), a Web id when Web Active is not allowed, or a holder the matrix does not let `id` displace.
	bool TryStealControl(ViewerConnectionId id);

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

} // namespace mujoco_nexus::studio
