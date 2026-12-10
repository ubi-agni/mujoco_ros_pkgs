#pragma once

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <string>

namespace mujoco_nexus::middleware {
class MiddlewareCore;
} // namespace mujoco_nexus::middleware

namespace mujoco_nexus::studio {

/// Flavor-neutral bodies of the AttachModel and DetachBody ROS services. They block until the host has finished
/// the edit. Any refusal (payload shape, admin hash, host failure) comes back as success=false with the reason,
/// so a caller never mistakes it for an applied edit.
struct AttachModelResult
{
	bool success = false;
	std::string status_message;
	std::string attached_body_name;
};

struct DetachBodyResult
{
	bool success = false;
	std::string status_message;
};

/// Exactly one of `mjcf` and `model_path` must be non-empty.
AttachModelResult HandleAttachModel(middleware::MiddlewareCore &core, const std::string &admin_hash,
                                    const std::string &parent_name, const std::string &mjcf,
                                    const std::string &model_path);

DetachBodyResult HandleDetachBody(middleware::MiddlewareCore &core, const std::string &admin_hash,
                                  const std::string &body_name);

} // namespace mujoco_nexus::studio

namespace mujoco_nexus::studio {

/// Lets the services outlive the Core they call into. Service callbacks run on a ROS executor thread, so one may
/// still be blocked on the host when Studio quits. Callbacks hold the gate by shared_ptr; the owner of the Core
/// calls Close() before the Core is destroyed. A call that arrives after Close() fails without touching the Core.
class AttachDetachGate
{
public:
	explicit AttachDetachGate(middleware::MiddlewareCore &core) : core_(core) {}

	AttachModelResult AttachModel(const std::string &admin_hash, const std::string &parent_name, const std::string &mjcf,
	                              const std::string &model_path);
	DetachBodyResult DetachBody(const std::string &admin_hash, const std::string &body_name);

	/// Refuses new calls, then waits until the calls already running have returned. False when `timeout` passed
	/// first: a call is then still using the Core.
	bool Close(std::chrono::milliseconds timeout);

private:
	// Counts one call in flight for its scope; not admitted once the gate is closed.
	class Call;

	middleware::MiddlewareCore &core_;
	std::mutex mutex_;
	std::condition_variable drained_;
	bool closed_   = false;
	int in_flight_ = 0;
};

} // namespace mujoco_nexus::studio
