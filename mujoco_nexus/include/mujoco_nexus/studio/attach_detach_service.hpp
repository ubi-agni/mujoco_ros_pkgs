#pragma once

#include <mujoco_nexus/studio/control_api_service.hpp>

#include <mujoco/mujoco.h>

#include <string>

namespace mujoco_nexus::middleware {
class MiddlewareCore;
} // namespace mujoco_nexus::middleware

namespace mujoco_nexus::studio {

/// Flavor-neutral bodies of the AttachModel and DetachBody services. They block until the host has finished the
/// edit. Any refusal (payload shape, admin hash, host failure) comes back as success=false with the reason in
/// `message`, so a caller never mistakes it for an applied edit. Like every other `Handle*` body they run behind the
/// ControlApiGate, so a call that arrives while Studio quits is refused without reaching the Core.
struct AttachModelResult : ServiceOutcome
{
	std::string attached_body_name;
};

struct DetachBodyResult : ServiceOutcome
{};

/// Exactly one of `mjcf` and `model_path` must be non-empty.
AttachModelResult HandleAttachModel(middleware::MiddlewareCore &core, const std::string &admin_hash,
                                    const std::string &parent_name, const std::string &mjcf,
                                    const std::string &model_path);

/// In-process variant for a caller that holds an `mjSpec` (the Python bindings). Core copies the spec, so the caller
/// keeps owning it, and it must stay unmodified during the call. Same refusals as HandleAttachModel.
AttachModelResult HandleAttachSpec(middleware::MiddlewareCore &core, const std::string &admin_hash,
                                   const std::string &parent_name, mjSpec *spec);

DetachBodyResult HandleDetachBody(middleware::MiddlewareCore &core, const std::string &admin_hash,
                                  const std::string &body_name);

} // namespace mujoco_nexus::studio
