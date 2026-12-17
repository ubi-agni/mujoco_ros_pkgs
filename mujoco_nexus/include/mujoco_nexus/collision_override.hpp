#pragma once

#include <mujoco_nexus/plugin_adapter.hpp>

#include <mujoco/mujoco.h>

namespace mujoco_nexus {

/// Process-wide arm for the current physics step's geom-pair consumer.
/// Collision workers on any thread read this; the stepping thread owns the pointed-to state for the step.
struct CollisionArm
{
	IGeomPairConsumer *consumer = nullptr;
	bool can_suppress           = false;
};

/// Wraps stock `mjCOLLISIONFUNC` so an armed `IGeomPairConsumer` can suppress native contacts per pair.
/// Returning zero from a wrapper is not enough under speculative CCD; refuse CanSuppress when that flag is on.
class CollisionOverride
{
public:
	/// Installs wrappers around every non-null stock collider. Idempotent.
	static void EnsureInstalled();

	/// Points collision workers at `arm` for this step. `arm` must outlive Disarm().
	static void Arm(const CollisionArm *arm);
	static void Disarm();

	/// True when `model` enables speculative contacts (`mjENBL_SPECULATIVE`).
	static bool SpeculativeEnabled(const mjModel *model) noexcept;
};

} // namespace mujoco_nexus
