#include <mujoco_nexus/studio/attach_detach_service.hpp>

#include <mujoco_nexus/middleware/middleware_core.hpp>

#include <exception>
#include <utility>

namespace mujoco_nexus::studio {

namespace {

AttachModelResult AttachRefused(std::string message)
{
	AttachModelResult result;
	result.success = false;
	result.message = std::move(message);
	return result;
}

} // namespace

// Core and the host report every refusal (bad admin hash, unknown parent, compile failure) as a std::exception.
// Anything else is not a refusal and is left to propagate.
AttachModelResult HandleAttachModel(middleware::MiddlewareCore &core, const std::string &admin_hash,
                                    const std::string &parent_name, const std::string &mjcf,
                                    const std::string &model_path)
{
	if (parent_name.empty()) {
		return AttachRefused("Attach needs a non-empty parent_name: a body, a frame, or \"world\"");
	}
	if (mjcf.empty() == model_path.empty()) {
		return AttachRefused("Attach needs exactly one of mjcf and model_path to be non-empty");
	}
	try {
		auto body = mjcf.empty() ? core.AttachFromPath(model_path, parent_name, admin_hash) :
		                           core.AttachFromString(mjcf, parent_name, admin_hash);
		AttachModelResult result;
		result.success            = true;
		result.attached_body_name = std::move(body);
		return result;
	} catch (const std::exception &e) {
		return AttachRefused(e.what());
	}
}

AttachModelResult HandleAttachSpec(middleware::MiddlewareCore &core, const std::string &admin_hash,
                                   const std::string &parent_name, mjSpec *spec)
{
	if (parent_name.empty()) {
		return AttachRefused("Attach needs a non-empty parent_name: a body, a frame, or \"world\"");
	}
	if (spec == nullptr) {
		return AttachRefused("Attach needs a spec");
	}
	try {
		AttachModelResult result;
		result.attached_body_name = core.AttachFromSpec(spec, parent_name, admin_hash);
		result.success            = true;
		return result;
	} catch (const std::exception &e) {
		return AttachRefused(e.what());
	}
}

DetachBodyResult HandleDetachBody(middleware::MiddlewareCore &core, const std::string &admin_hash,
                                  const std::string &body_name)
{
	DetachBodyResult result;
	try {
		core.DetachBody(body_name, admin_hash);
		result.success = true;
	} catch (const std::exception &e) {
		result.success = false;
		result.message = e.what();
	}
	return result;
}

} // namespace mujoco_nexus::studio
