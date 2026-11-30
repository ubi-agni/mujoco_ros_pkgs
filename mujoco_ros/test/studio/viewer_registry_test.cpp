#include <mujoco_ros/studio/viewer_registry.hpp>

#include <gtest/gtest.h>

#include <stdexcept>

using namespace mujoco_ros::studio;

TEST(ViewerRegistry, FirstNativeIsActiveSecondPassive)
{
	ViewerRegistry r;
	EXPECT_EQ(r.ActiveSlot(), ActiveSlotState::Vacant);
	EXPECT_EQ(r.Register(1, ViewerKind::Native), ViewerRole::Active);
	EXPECT_EQ(r.ActiveSlot(), ActiveSlotState::Occupied);
	EXPECT_EQ(r.Register(2, ViewerKind::Native), ViewerRole::Passive);
	EXPECT_EQ(r.Role(1), ViewerRole::Active);
	EXPECT_EQ(r.Role(2), ViewerRole::Passive);
}

TEST(ViewerRegistry, DuplicateRegisterThrows)
{
	ViewerRegistry r;
	r.Register(1, ViewerKind::Native);
	EXPECT_THROW(r.Register(1, ViewerKind::Native), std::invalid_argument);
}

TEST(ViewerRegistry, ActiveDisconnectVacatesWithoutPromotion)
{
	ViewerRegistry r;
	r.Register(1, ViewerKind::Native);
	r.Register(2, ViewerKind::Native);
	EXPECT_TRUE(r.Unregister(1));
	EXPECT_EQ(r.ActiveSlot(), ActiveSlotState::Vacant);
	EXPECT_EQ(r.Role(2), ViewerRole::Passive);
	EXPECT_FALSE(r.Role(1).has_value());
	// A late joiner does not inherit the vacant slot while another Native viewer is registered.
	EXPECT_EQ(r.Register(3, ViewerKind::Native), ViewerRole::Passive);
	EXPECT_FALSE(r.Unregister(99));
}

TEST(ViewerRegistry, TakeControlOnlyWhenVacant)
{
	ViewerRegistry r;
	r.Register(1, ViewerKind::Native);
	r.Register(2, ViewerKind::Native);
	r.Register(3, ViewerKind::Native);
	EXPECT_FALSE(r.TryTakeControl(2)); // occupied: no steal
	EXPECT_EQ(r.Role(1), ViewerRole::Active);
	r.Unregister(1);
	EXPECT_TRUE(r.TryTakeControl(2));
	EXPECT_EQ(r.Role(2), ViewerRole::Active);
	EXPECT_FALSE(r.TryTakeControl(3)); // second take fails
	EXPECT_EQ(r.Role(3), ViewerRole::Passive);
	EXPECT_FALSE(r.TryTakeControl(42)); // unknown id
}

TEST(ViewerRegistry, WebNeverActiveWhenPolicyOff)
{
	ViewerRegistry r;
	EXPECT_EQ(r.Register(1, ViewerKind::Web), ViewerRole::Passive);
	EXPECT_EQ(r.ActiveSlot(), ActiveSlotState::Vacant);
	EXPECT_FALSE(r.TryTakeControl(1));
	EXPECT_EQ(r.Role(1), ViewerRole::Passive);
	EXPECT_FALSE(r.TryAcquireActiveOperation(1));
	// A Native viewer still gets Active next to a Web-only registry.
	EXPECT_EQ(r.Register(2, ViewerKind::Native), ViewerRole::Active);
}

TEST(ViewerRegistry, WebMayTakeControlWhenPolicyOn)
{
	ViewerRegistry r(true);
	r.Register(1, ViewerKind::Native);
	EXPECT_EQ(r.Register(2, ViewerKind::Web), ViewerRole::Passive);
	EXPECT_FALSE(r.TryTakeControl(2));
	r.Unregister(1);
	EXPECT_TRUE(r.TryTakeControl(2));
	EXPECT_EQ(r.Role(2), ViewerRole::Active);
}

TEST(ViewerRegistry, ActiveOperationOnlyForActive)
{
	ViewerRegistry r;
	r.Register(1, ViewerKind::Native);
	r.Register(2, ViewerKind::Native);
	EXPECT_TRUE(r.TryAcquireActiveOperation(1));
	EXPECT_FALSE(r.TryAcquireActiveOperation(2));
	EXPECT_FALSE(r.TryAcquireActiveOperation(42));
	r.Unregister(1);
	EXPECT_FALSE(r.TryAcquireActiveOperation(1));
}
