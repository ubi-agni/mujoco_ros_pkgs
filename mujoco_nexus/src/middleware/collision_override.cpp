#include <mujoco_nexus/collision_override.hpp>

#include <atomic>
#include <mutex>

namespace mujoco_nexus {
namespace {

std::once_flag install_once;
mjfCollision originals[mjNGEOMTYPES][mjNGEOMTYPES] = {};
std::atomic<const CollisionArm *> active_arm{ nullptr };
thread_local int reentry_depth = 0;

int WrappedCollision(const mjModel *m, mjData *d, mjPreContact *con, int g1, int g2, mjtNum margin)
{
	const int t1          = m->geom_type[g1];
	const int t2          = m->geom_type[g2];
	mjfCollision original = originals[t1][t2];
	if (original == nullptr) {
		return 0;
	}

	const CollisionArm *arm = active_arm.load(std::memory_order_acquire);
	if (arm == nullptr || arm->consumer == nullptr || reentry_depth > 0) {
		return original(m, d, con, g1, g2, margin);
	}

	++reentry_depth;
	const PairDisposition disposition = arm->consumer->OnGeomPair(m, d, g1, g2, margin);
	--reentry_depth;

	if (disposition == PairDisposition::Suppress && arm->can_suppress) {
		return 0;
	}
	return original(m, d, con, g1, g2, margin);
}

void InstallWrappers()
{
	for (int i = 0; i < mjNGEOMTYPES; ++i) {
		for (int j = 0; j < mjNGEOMTYPES; ++j) {
			originals[i][j] = mjCOLLISIONFUNC[i][j];
			if (mjCOLLISIONFUNC[i][j] != nullptr) {
				mjCOLLISIONFUNC[i][j] = &WrappedCollision;
			}
		}
	}
}

} // namespace

void CollisionOverride::EnsureInstalled()
{
	std::call_once(install_once, InstallWrappers);
}

void CollisionOverride::Arm(const CollisionArm *arm)
{
	EnsureInstalled();
	active_arm.store(arm, std::memory_order_release);
}

void CollisionOverride::Disarm()
{
	active_arm.store(nullptr, std::memory_order_release);
}

bool CollisionOverride::SpeculativeEnabled(const mjModel *model) noexcept
{
	return model != nullptr && (model->opt.enableflags & mjENBL_SPECULATIVE) != 0;
}

} // namespace mujoco_nexus
