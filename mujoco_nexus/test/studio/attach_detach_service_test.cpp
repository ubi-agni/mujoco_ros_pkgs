// The AttachModel / DetachBody service bodies against a real MiddlewareCore over the fake control backend: the
// payload rule, the admin hash gate and host failures all surface as success=false with the reason.

#include <gtest/gtest.h>

#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/studio/attach_detach_service.hpp>

#include "middleware_fakes.hpp"

#include <chrono>
#include <future>
#include <string>
#include <thread>

namespace mujoco_nexus::studio {
namespace {

using middleware::MiddlewareCore;
using middleware::test_support::FakeControlBackend;

TEST(AttachDetachService, AttachModelRejectsBothPayloads)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);

	const auto result = HandleAttachModel(core, backend.admin_hash, "world", "<mujoco/>", "/tmp/model.xml");

	EXPECT_FALSE(result.success);
	EXPECT_NE(result.message.find("exactly one"), std::string::npos) << result.message;
	EXPECT_TRUE(result.attached_body_name.empty());
	EXPECT_EQ(backend.attach_calls, 0);
}

TEST(AttachDetachService, AttachModelRejectsEmptyPayload)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);

	const auto result = HandleAttachModel(core, backend.admin_hash, "world", "", "");

	EXPECT_FALSE(result.success);
	EXPECT_NE(result.message.find("exactly one"), std::string::npos) << result.message;
	EXPECT_TRUE(result.attached_body_name.empty());
	EXPECT_EQ(backend.attach_calls, 0);
}

TEST(AttachDetachService, AttachModelRejectsEmptyParent)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);

	const auto result = HandleAttachModel(core, backend.admin_hash, "", "<mujoco/>", "");

	EXPECT_FALSE(result.success);
	EXPECT_NE(result.message.find("parent_name"), std::string::npos) << result.message;
	EXPECT_TRUE(result.attached_body_name.empty());
	EXPECT_EQ(backend.attach_calls, 0);
}

TEST(AttachDetachService, AttachModelDispatchesMjcfToHost)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);

	const auto result = HandleAttachModel(core, backend.admin_hash, "arm", "<mujoco/>", "");

	EXPECT_TRUE(result.success) << result.message;
	EXPECT_EQ(result.attached_body_name, backend.attach_result_name);
	EXPECT_EQ(backend.attach_calls, 1);
	EXPECT_EQ(backend.last_attach_kind, "string");
	EXPECT_EQ(backend.last_attach_payload, "<mujoco/>");
	EXPECT_EQ(backend.last_attach_parent, "arm");
}

TEST(AttachDetachService, AttachModelDispatchesPathToHost)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);

	const auto result = HandleAttachModel(core, backend.admin_hash, "world", "", "/tmp/model.xml");

	EXPECT_TRUE(result.success) << result.message;
	EXPECT_EQ(result.attached_body_name, backend.attach_result_name);
	EXPECT_EQ(backend.last_attach_kind, "path");
	EXPECT_EQ(backend.last_attach_payload, "/tmp/model.xml");
}

TEST(AttachDetachService, AttachModelReportsBadAdminHash)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);

	const auto result = HandleAttachModel(core, "wrong", "world", "<mujoco/>", "");

	EXPECT_FALSE(result.success);
	EXPECT_FALSE(result.message.empty());
	EXPECT_EQ(backend.attach_calls, 0);
}

TEST(AttachDetachService, AttachModelReportsHostFailure)
{
	FakeControlBackend backend;
	backend.throw_on_attach_detach = true;
	MiddlewareCore core(backend);

	const auto result = HandleAttachModel(core, backend.admin_hash, "world", "<mujoco/>", "");

	EXPECT_FALSE(result.success);
	EXPECT_EQ(result.message, "Attach failed");
	EXPECT_TRUE(result.attached_body_name.empty());
}

TEST(AttachDetachService, AttachSpecDispatchesTheSpecToHost)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	mjSpec *spec = mj_makeSpec();
	ASSERT_NE(spec, nullptr);

	const auto result = HandleAttachSpec(core, backend.admin_hash, "world", spec);

	EXPECT_TRUE(result.success) << result.message;
	EXPECT_EQ(result.attached_body_name, backend.attach_result_name);
	EXPECT_EQ(backend.last_attach_kind, "spec");
	EXPECT_EQ(backend.last_attach_spec, spec);
	mj_deleteSpec(spec);
}

TEST(AttachDetachService, AttachSpecRejectsEmptyParentAndNullSpec)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	mjSpec *spec = mj_makeSpec();
	ASSERT_NE(spec, nullptr);

	const auto no_parent = HandleAttachSpec(core, backend.admin_hash, "", spec);
	const auto no_spec   = HandleAttachSpec(core, backend.admin_hash, "world", nullptr);

	EXPECT_FALSE(no_parent.success);
	EXPECT_NE(no_parent.message.find("parent_name"), std::string::npos) << no_parent.message;
	EXPECT_FALSE(no_spec.success);
	EXPECT_EQ(backend.attach_calls, 0);
	mj_deleteSpec(spec);
}

TEST(AttachDetachService, DetachBodyDispatchesToHost)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);

	const auto result = HandleDetachBody(core, backend.admin_hash, "sphere");

	EXPECT_TRUE(result.success) << result.message;
	EXPECT_EQ(backend.detach_calls, 1);
	EXPECT_EQ(backend.last_detach_body, "sphere");
}

TEST(AttachDetachService, DetachBodyReportsBadAdminHash)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);

	const auto result = HandleDetachBody(core, "wrong", "sphere");

	EXPECT_FALSE(result.success);
	EXPECT_FALSE(result.message.empty());
	EXPECT_EQ(backend.detach_calls, 0);
}

TEST(AttachDetachService, DetachBodyReportsHostFailure)
{
	FakeControlBackend backend;
	backend.throw_on_attach_detach = true;
	MiddlewareCore core(backend);

	const auto result = HandleDetachBody(core, backend.admin_hash, "sphere");

	EXPECT_FALSE(result.success);
	EXPECT_EQ(result.message, "Detach failed");
}

// Blocks inside the host until released, as an attach waiting for Studio's physics thread does.
class BlockingBackend : public FakeControlBackend
{
public:
	std::string ControlAttachFromString(const std::string &, const std::string &) override
	{
		entered.set_value();
		release.get_future().wait();
		return attach_result_name;
	}
	std::promise<void> entered;
	std::promise<void> release;
};

TEST(ControlApiGateAttachDetach, CallsAfterCloseFailWithoutReachingHost)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	ControlApiGate gate(core);
	ASSERT_TRUE(gate.Close(std::chrono::milliseconds(0)));

	const auto attach =
	    gate.Run([&](MiddlewareCore &c) { return HandleAttachModel(c, backend.admin_hash, "world", "<mujoco/>", ""); });
	const auto detach = gate.Run([&](MiddlewareCore &c) { return HandleDetachBody(c, backend.admin_hash, "sphere"); });

	EXPECT_FALSE(attach.success);
	EXPECT_EQ(attach.message, kControlApiClosedMessage);
	EXPECT_FALSE(detach.success);
	EXPECT_EQ(detach.message, kControlApiClosedMessage);
	EXPECT_EQ(attach.reason, ServiceOutcome::Reason::kHostClosed);
	EXPECT_EQ(detach.reason, ServiceOutcome::Reason::kHostClosed);
	EXPECT_EQ(backend.attach_calls, 0);
	EXPECT_EQ(backend.detach_calls, 0);
}

TEST(ControlApiGateAttachDetach, OpenGateDispatchesToHost)
{
	FakeControlBackend backend;
	MiddlewareCore core(backend);
	ControlApiGate gate(core);

	const auto result =
	    gate.Run([&](MiddlewareCore &c) { return HandleAttachModel(c, backend.admin_hash, "world", "<mujoco/>", ""); });

	EXPECT_TRUE(result.success) << result.message;
	EXPECT_EQ(result.attached_body_name, backend.attach_result_name);
}

TEST(ControlApiGateAttachDetach, CloseWaitsForCallInFlight)
{
	BlockingBackend backend;
	MiddlewareCore core(backend);
	ControlApiGate gate(core);
	auto entered = backend.entered.get_future();
	auto call    = std::async(std::launch::async, [&] {
      return gate.Run(
          [&](MiddlewareCore &c) { return HandleAttachModel(c, backend.admin_hash, "world", "<mujoco/>", ""); });
   });
	ASSERT_EQ(entered.wait_for(std::chrono::seconds(10)), std::future_status::ready);

	// The call still uses the Core, so Close must report that it did not drain.
	EXPECT_FALSE(gate.Close(std::chrono::milliseconds(50)));

	backend.release.set_value();
	EXPECT_TRUE(call.get().success);
	EXPECT_TRUE(gate.Close(std::chrono::seconds(10)));
}

} // namespace
} // namespace mujoco_nexus::studio
