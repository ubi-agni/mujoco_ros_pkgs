#pragma once

#include <mujoco_nexus/generation.hpp>
#include <mujoco_nexus/model_edit_batch.hpp>

#include <cstdint>

namespace mujoco_nexus {

namespace middleware {
class MiddlewareCore;
} // namespace middleware

/// Opaque proof that a plugin claimed one DOF scalar of one joint. Only ServerContext::claim_dof_param makes a valid
/// one; a default-constructed handle is never valid. It is bound to the Model Generation it was claimed in.
class DofParamHandle
{
public:
	DofParamHandle() = default;

	bool valid() const { return slot_ != kNoSlot; }

private:
	friend class middleware::MiddlewareCore;

	static constexpr std::uint32_t kNoSlot = 0xffffffffu;

	ModelGeneration generation_;
	ModelEditField field_ = ModelEditField::kDofDamping;
	DofSpan span_;
	std::uint32_t slot_ = kNoSlot;
	/// Unique per claim for the life of the Core, so a slot reused after a teardown never matches an old handle.
	std::uint64_t claim_id_ = 0;
};

/// Writes claimed DOF scalars straight into the live model. Only legal inside the Core write window (plugin `Load`
/// and the LastStage dispatch); Control and Passive never see an open window, so `set` throws there. Physics thread
/// only: a call from a plugin's own worker thread throws instead of racing the step.
class DofParamWriter
{
public:
	explicit DofParamWriter(middleware::MiddlewareCore &core) : core_(core) {}

	/// PHYSICS THREAD ONLY: call it from the thread that runs `Load` / the last-stage callback, never from a worker
	/// thread. Throws std::logic_error from any other thread, outside the write window, for a handle of another Model
	/// Generation or one that is not claimed, and std::invalid_argument for a value that is not finite and
	/// non-negative.
	void set(DofParamHandle handle, double value);

private:
	middleware::MiddlewareCore &core_;
};

} // namespace mujoco_nexus
