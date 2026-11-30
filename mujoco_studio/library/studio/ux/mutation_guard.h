// Changed by us (David P. Leins): host gate for viewer actions that mutate the shared simulation.

#ifndef MUJOCO_STUDIO_UX_MUTATION_GUARD_H_
#define MUJOCO_STUDIO_UX_MUTATION_GUARD_H_

#include <functional>
#include <optional>
#include <utility>
#include <vector>

#include <mujoco/mujoco.h>

namespace mujoco::studio {

// Asked immediately before each viewer action that mutates the shared simulation, never cached: the embedder decides
// per call. An unset guard denies, so a viewer without a host verdict cannot mutate.
using MutationGuard = std::function<bool()>;

inline bool MutationAllowed(const MutationGuard &guard)
{
	return guard && guard();
}

// Explicit opt-in for a single-viewer embedder with no host authority. Never the default.
inline MutationGuard AllowAllMutations()
{
	return [] { return true; };
}

// One shared warning for a denied viewer mutation (reaches the Console through the engine log handler). Call it on
// an attempted action or a denied apply, never per frame for disabled widgets.
inline void WarnMutationDenied(const char *what)
{
	mju_warning("Viewer mutation denied (viewer is not Active): %s", what);
}

// Consumes a queued viewer request at the moment it would be applied. The guard is asked again here, not only when
// the request was made, because the viewer may have lost Active in between; a denied request is dropped.
inline bool TakeIfAllowed(const MutationGuard &guard, bool &requested)
{
	const bool was = requested;
	requested      = false;
	if (was && !MutationAllowed(guard)) {
		WarnMutationDenied("queued request dropped");
		return false;
	}
	return was;
}

template <typename T>
std::optional<T> TakeIfAllowed(const MutationGuard &guard, std::optional<T> &requested)
{
	std::optional<T> taken = std::move(requested);
	requested.reset();
	if (taken && !MutationAllowed(guard)) {
		WarnMutationDenied("queued request dropped");
		return std::nullopt;
	}
	return taken;
}

// Writes the keyframe into the shared model.
inline bool SaveKeyframeIfAllowed(const MutationGuard &guard, mjModel *m, mjData *d, int key)
{
	if (!MutationAllowed(guard)) {
		WarnMutationDenied("save keyframe");
		return false;
	}
	mj_setKeyframe(m, d, key);
	return true;
}

// Applies the viewer's mouse perturbation to the sim. When denied, the perturbation is dropped so a later grant
// cannot replay a stale drag.
inline void ApplyViewerPerturb(const MutationGuard &guard, const mjModel *m, mjData *d, mjvPerturb *pert, bool paused)
{
	if (!paused) {
		mju_zero(d->xfrc_applied, 6 * m->nbody);
	}
	if (!MutationAllowed(guard)) {
		pert->active  = 0;
		pert->active2 = 0;
		return;
	}
	if (!paused) {
		mjv_applyPerturbPose(m, d, pert, 0);
		mjv_applyPerturbForce(m, d, pert);
	} else {
		mjv_applyPerturbPose(m, d, pert, 1);
	}
}

// Runs a GUI that edits the shared model's option and visual (and the spec option behind it) in place, and restores
// them when the guard denies, so the write-back is enforced here and not only by disabling widgets.
template <typename Edit>
void GuardSharedModelWrites(const MutationGuard &guard, mjModel *model, mjSpec *spec, Edit &&edit)
{
	if (!model) {
		std::forward<Edit>(edit)();
		return;
	}
	const mjOption opt = model->opt;
	const mjVisual vis = model->vis;
	mjOption spec_opt{};
	if (spec) {
		spec_opt = spec->option;
	}
	std::forward<Edit>(edit)();
	if (!MutationAllowed(guard)) {
		model->opt = opt;
		model->vis = vis;
		if (spec) {
			spec->option = spec_opt;
		}
	}
}

// Runs a GUI that writes the shared mjData (ctrl, qpos, mj_setState, ...) and restores the integration state when the
// guard denies, so the write-back is enforced here and not only by disabling widgets. Returns true when the edit stood.
template <typename Edit>
bool GuardSharedDataWrites(const MutationGuard &guard, const mjModel *model, mjData *data, Edit &&edit)
{
	if (!model || !data) {
		std::forward<Edit>(edit)();
		return MutationAllowed(guard);
	}
	constexpr int sig = mjSTATE_INTEGRATION;
	std::vector<mjtNum> before(mj_stateSize(model, sig));
	mj_getState(model, data, before.data(), sig);
	std::forward<Edit>(edit)();
	if (MutationAllowed(guard)) {
		return true;
	}
	std::vector<mjtNum> after(before.size());
	mj_getState(model, data, after.data(), sig);
	if (after != before) {
		mj_setState(model, data, before.data(), sig);
		WarnMutationDenied("shared mjData write reverted");
	}
	return false;
}

// Applies a viewer reset / keyframe load / history load only when allowed; denied is a fail-closed no-op.
template <typename Apply>
bool RunIfAllowed(const MutationGuard &guard, const char *what, Apply &&apply)
{
	if (!MutationAllowed(guard)) {
		WarnMutationDenied(what);
		return false;
	}
	std::forward<Apply>(apply)();
	return true;
}

} // namespace mujoco::studio

#endif // MUJOCO_STUDIO_UX_MUTATION_GUARD_H_
