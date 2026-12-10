#include <mujoco_nexus/studio/attach_detach_service.hpp>

#include <mujoco_nexus/middleware/middleware_core.hpp>

#include <exception>
#include <utility>

namespace mujoco_nexus::studio {

// Core and the host report every refusal (bad admin hash, unknown parent, compile failure) as a std::exception.
// Anything else is not a refusal and is left to propagate.
AttachModelResult HandleAttachModel(middleware::MiddlewareCore &core, const std::string &admin_hash,
                                    const std::string &parent_name, const std::string &mjcf,
                                    const std::string &model_path)
{
	if (parent_name.empty()) {
		return { false, "Attach needs a non-empty parent_name: a body, a frame, or \"world\"", "" };
	}
	if (mjcf.empty() == model_path.empty()) {
		return { false, "Attach needs exactly one of mjcf and model_path to be non-empty", "" };
	}
	try {
		auto body = mjcf.empty() ? core.AttachFromPath(model_path, parent_name, admin_hash) :
		                           core.AttachFromString(mjcf, parent_name, admin_hash);
		return { true, "", std::move(body) };
	} catch (const std::exception &e) {
		return { false, e.what(), "" };
	}
}

DetachBodyResult HandleDetachBody(middleware::MiddlewareCore &core, const std::string &admin_hash,
                                  const std::string &body_name)
{
	try {
		core.DetachBody(body_name, admin_hash);
		return { true, "" };
	} catch (const std::exception &e) {
		return { false, e.what() };
	}
}

class AttachDetachGate::Call
{
public:
	explicit Call(AttachDetachGate &gate) : gate_(gate)
	{
		std::lock_guard<std::mutex> lock(gate_.mutex_);
		if (!gate_.closed_) {
			++gate_.in_flight_;
			admitted_ = true;
		}
	}
	// Runs on any exit, including an exception that is not a std::exception.
	~Call()
	{
		if (!admitted_) {
			return;
		}
		std::lock_guard<std::mutex> lock(gate_.mutex_);
		if (--gate_.in_flight_ == 0) {
			gate_.drained_.notify_all();
		}
	}
	Call(const Call &)            = delete;
	Call &operator=(const Call &) = delete;
	bool admitted() const { return admitted_; }

private:
	AttachDetachGate &gate_;
	bool admitted_ = false;
};

namespace {

constexpr char kClosedMessage[] = "The Studio host is shutting down";

} // namespace

AttachModelResult AttachDetachGate::AttachModel(const std::string &admin_hash, const std::string &parent_name,
                                                const std::string &mjcf, const std::string &model_path)
{
	const Call call(*this);
	if (!call.admitted()) {
		return { false, kClosedMessage, "" };
	}
	return HandleAttachModel(core_, admin_hash, parent_name, mjcf, model_path);
}

DetachBodyResult AttachDetachGate::DetachBody(const std::string &admin_hash, const std::string &body_name)
{
	const Call call(*this);
	if (!call.admitted()) {
		return { false, kClosedMessage };
	}
	return HandleDetachBody(core_, admin_hash, body_name);
}

bool AttachDetachGate::Close(std::chrono::milliseconds timeout)
{
	std::unique_lock<std::mutex> lock(mutex_);
	closed_ = true;
	return drained_.wait_for(lock, timeout, [this] { return in_flight_ == 0; });
}

} // namespace mujoco_nexus::studio
