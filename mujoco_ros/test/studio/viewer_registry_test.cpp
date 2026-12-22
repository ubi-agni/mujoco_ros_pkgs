#include <mujoco_nexus/studio/viewer_registry.hpp>

#include <gtest/gtest.h>

#include <stdexcept>

using namespace mujoco_nexus::studio;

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
	ViewerRegistry r(false);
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

TEST(ViewerRegistry, DefaultAllowsWebActiveTakeWhenVacant)
{
	ViewerRegistry r;
	r.Register(1, ViewerKind::Native);
	EXPECT_EQ(r.Register(2, ViewerKind::Web), ViewerRole::Passive);
	EXPECT_FALSE(r.TryTakeControl(2)); // occupied
	r.Unregister(1);
	EXPECT_TRUE(r.TryTakeControl(2));
	EXPECT_EQ(r.Role(2), ViewerRole::Active);
	EXPECT_TRUE(r.TryAcquireActiveOperation(2));
}

TEST(ViewerRegistry, WebCannotStealNativeActive)
{
	ViewerRegistry r;
	r.Register(1, ViewerKind::Native);
	r.Register(2, ViewerKind::Web);
	EXPECT_FALSE(r.TryStealControl(2));
	EXPECT_EQ(r.Role(1), ViewerRole::Active);
	EXPECT_EQ(r.Role(2), ViewerRole::Passive);
	EXPECT_TRUE(r.TryAcquireActiveOperation(1));
}

TEST(ViewerRegistry, NativeCanStealWebActive)
{
	ViewerRegistry r;
	ASSERT_EQ(r.Register(1, ViewerKind::Web), ViewerRole::Active);
	ASSERT_EQ(r.Register(2, ViewerKind::Native), ViewerRole::Passive);
	EXPECT_TRUE(r.TryStealControl(2));
	EXPECT_EQ(r.Role(2), ViewerRole::Active);
	EXPECT_EQ(r.Role(1), ViewerRole::Passive);
}

TEST(ViewerRegistry, WebCanStealWebActive)
{
	ViewerRegistry r;
	ASSERT_EQ(r.Register(1, ViewerKind::Web), ViewerRole::Active);
	ASSERT_EQ(r.Register(2, ViewerKind::Web), ViewerRole::Passive);
	EXPECT_TRUE(r.TryStealControl(2));
	EXPECT_EQ(r.Role(2), ViewerRole::Active);
	EXPECT_EQ(r.Role(1), ViewerRole::Passive);
}

TEST(ViewerRegistry, StealVacatesPriorActiveRole)
{
	ViewerRegistry r;
	r.Register(1, ViewerKind::Web);
	r.Register(2, ViewerKind::Web);
	ASSERT_TRUE(r.TryStealControl(2));
	EXPECT_EQ(r.ActiveSlot(), ActiveSlotState::Occupied);
	EXPECT_FALSE(r.TryAcquireActiveOperation(1));
	EXPECT_TRUE(r.TryAcquireActiveOperation(2));
	// The demoted viewer stays registered; leaving the new holder vacates without promoting it back.
	EXPECT_TRUE(r.Unregister(2));
	EXPECT_EQ(r.ActiveSlot(), ActiveSlotState::Vacant);
	EXPECT_EQ(r.Role(1), ViewerRole::Passive);
}

TEST(ViewerRegistry, StealRefusedWhenNothingToSteal)
{
	ViewerRegistry r;
	r.Register(1, ViewerKind::Native);
	r.Register(2, ViewerKind::Native);
	EXPECT_FALSE(r.TryStealControl(2)); // Native never steals Native
	EXPECT_FALSE(r.TryStealControl(1)); // already Active
	EXPECT_FALSE(r.TryStealControl(42)); // unknown id
	r.Unregister(1);
	EXPECT_FALSE(r.TryStealControl(2)); // vacant: only TryTakeControl fills it
	EXPECT_EQ(r.ActiveSlot(), ActiveSlotState::Vacant);
}

TEST(ViewerRegistry, WebCannotStealWhenPolicyOff)
{
	ViewerRegistry r(false);
	r.Register(1, ViewerKind::Native);
	r.Register(2, ViewerKind::Web);
	EXPECT_FALSE(r.TryStealControl(2));
	r.Unregister(1);
	r.Register(3, ViewerKind::Native);
	EXPECT_FALSE(r.TryStealControl(2));
	EXPECT_EQ(r.Role(2), ViewerRole::Passive);
}

TEST(ViewerRegistry, RegisterPassiveNeverFillsVacantSlot)
{
	ViewerRegistry registry(true);
	registry.RegisterPassive(10, ViewerKind::Web);
	EXPECT_EQ(registry.Role(10), ViewerRole::Passive);
	EXPECT_EQ(registry.ActiveSlot(), ActiveSlotState::Vacant);
	EXPECT_THROW(registry.RegisterPassive(10, ViewerKind::Web), std::invalid_argument);
	EXPECT_THROW(registry.Register(10, ViewerKind::Web), std::invalid_argument);

	// It can still be given the slot explicitly.
	EXPECT_TRUE(registry.TryTakeControl(10));
	EXPECT_EQ(registry.Role(10), ViewerRole::Active);
}
