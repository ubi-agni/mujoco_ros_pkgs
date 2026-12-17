// Changed by us (David P. Leins): UI reflection of the host's Active/Passive viewer role and the Take control request.

#ifndef MUJOCO_STUDIO_UX_VIEWER_ROLE_H_
#define MUJOCO_STUDIO_UX_VIEWER_ROLE_H_

#include <functional>
#include <string>
#include <utility>

namespace mujoco::studio {

// What the host says about this viewer right now. The host stays the authority: this only drives what the UI shows
// and offers. Mutations are enforced by MutationGuard regardless of what the UI displays.
struct ViewerRoleStatus
{
	bool active      = false;
	bool slot_vacant = false;
	// Occupied by a lower-ranked holder this viewer may displace (the native viewer over an Active Web viewer).
	bool slot_stealable = false;
};

// Polled every frame, never cached. Unset means the embedder has no role concept and the UI shows no role bar.
using ViewerRoleProvider = std::function<ViewerRoleStatus()>;
// Asks the host to hand this viewer the Active slot. Returns whether the host granted it.
using TakeControlRequest = std::function<bool()>;

// Offered only to a Passive viewer while the slot is vacant, or occupied by a holder the host lets it displace. The
// host decides what is stealable; an occupied slot that is not stealable has nobody to take control from.
inline bool CanTakeControl(const ViewerRoleStatus &status)
{
	return !status.active && (status.slot_vacant || status.slot_stealable);
}

inline const char *RoleLabel(const ViewerRoleStatus &status)
{
	return status.active ? "Active" : "Passive";
}

inline const char *TakeControlHint(const ViewerRoleStatus &status)
{
	if (status.active) {
		return "This viewer already holds control.";
	}
	if (status.slot_vacant) {
		return "Take control of the simulation.";
	}
	return status.slot_stealable ? "A Web viewer is Active; take control from it." :
	                               "Another viewer is Active; control cannot be taken.";
}

// Loud, persistent text for the last rejected Take control. Cleared once this viewer is Active.
struct TakeControlNotice
{
	std::string message;
};

// Re-reads the host status right before asking, so a stale button press cannot take an occupied slot. Records the
// rejection in `notice`; the host still decides and a denied request changes nothing.
inline bool AttemptTakeControl(const ViewerRoleProvider &role, const TakeControlRequest &take,
                               TakeControlNotice &notice)
{
	const ViewerRoleStatus status = role ? role() : ViewerRoleStatus{};
	if (!take || !CanTakeControl(status)) {
		notice.message = "Take control rejected: the Active slot is occupied by a viewer that cannot be displaced. "
		                 "This viewer stays Passive.";
		return false;
	}
	if (!take()) {
		notice.message = "Take control rejected by the host. This viewer stays Passive.";
		return false;
	}
	notice.message.clear();
	return true;
}

} // namespace mujoco::studio

#endif // MUJOCO_STUDIO_UX_VIEWER_ROLE_H_
