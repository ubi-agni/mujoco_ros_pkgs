// Checks the web viewer's browser sessions against the real ViewerRegistry: roster, /state flow control, UI slot.

#include <algorithm>
#include <chrono>
#include <stdexcept>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include <mujoco_nexus/studio/viewer_registry.hpp>
#include <mujoco_nexus/studio/web/session_table.hpp>

namespace {

using namespace std::chrono_literals;
using mujoco_nexus::studio::ActiveSlotState;
using mujoco_nexus::studio::ViewerConnectionId;
using mujoco_nexus::studio::ViewerKind;
using mujoco_nexus::studio::ViewerRegistry;
using mujoco_nexus::studio::ViewerRole;
using mujoco_nexus::studio::web::ClassifyStateMessage;
using mujoco_nexus::studio::web::Clock;
using mujoco_nexus::studio::web::ControlIntent;
using mujoco_nexus::studio::web::RosterLine;
using mujoco_nexus::studio::web::SendWindow;
using mujoco_nexus::studio::web::SessionTable;
using mujoco_nexus::studio::web::StateMessage;

const Clock::time_point kT0{ 1000s };

TEST(WebSession, RosterRoleFollowsHolder)
{
	EXPECT_EQ(RosterLine(3, true, 8), "viewers=3;role=controller;queue_pos=0;queue_len=0;max_spectators=8");
	EXPECT_EQ(RosterLine(1, false, 0), "viewers=1;role=spectator;queue_pos=0;queue_len=0;max_spectators=0");

	ViewerRegistry registry(false);
	SessionTable table(registry);
	const auto a = table.Connect("a", kT0);
	const auto b = table.Connect("b", kT0);
	ASSERT_TRUE(a.ok && b.ok);
	EXPECT_FALSE(table.IsHolder(a.id));
	ASSERT_TRUE(table.ClaimUi("a", kT0));
	EXPECT_TRUE(table.IsHolder(a.id));
	EXPECT_FALSE(table.IsHolder(b.id));
	table.ReleaseUi("a");
	EXPECT_FALSE(table.IsHolder(a.id));
}

TEST(WebSession, ClassifyControlMessages)
{
	EXPECT_EQ(ClassifyStateMessage("state_ack"), StateMessage::kAck);
	EXPECT_EQ(ClassifyStateMessage("heartbeat"), StateMessage::kHeartbeat);
	EXPECT_EQ(ClassifyStateMessage("request_control"), StateMessage::kRequestControl);
	EXPECT_EQ(ClassifyStateMessage("force_control"), StateMessage::kForceControl);
	EXPECT_EQ(ClassifyStateMessage("leave_queue"), StateMessage::kIgnoredControl);
	for (const char *text : { "", "Heartbeat", "request_control ", " state_ack", "grant", "max_spectators=32",
	                          "theme=dark", "request_control\n" }) {
		EXPECT_EQ(ClassifyStateMessage(text), StateMessage::kOther) << '"' << text << '"';
	}
	EXPECT_EQ(ClassifyStateMessage(std::string_view("heartbeat\0x", 11)), StateMessage::kOther);
}

TEST(WebSession, SendWindowCapsInFlight)
{
	SendWindow window;
	for (int i = 0; i < 8; ++i) {
		ASSERT_TRUE(window.MaySend(kT0)) << i;
		window.OnSent(kT0);
	}
	EXPECT_FALSE(window.MaySend(kT0 + 1s));
	EXPECT_THROW(window.OnSent(kT0 + 1s), std::logic_error);
	window.OnAck();
	EXPECT_TRUE(window.MaySend(kT0 + 1s));
	window.OnSent(kT0 + 1s);
	EXPECT_FALSE(window.MaySend(kT0 + 1s));

	EXPECT_THROW(SendWindow(0), std::invalid_argument);
	EXPECT_THROW(SendWindow(8, 0ms), std::invalid_argument);
}

TEST(WebSession, SendWindowResendsAfterAckTimeout)
{
	SendWindow window(2, 2s);
	window.OnSent(kT0);
	window.OnSent(kT0 + 100ms);
	EXPECT_FALSE(window.MaySend(kT0 + 2099ms));
	EXPECT_TRUE(window.MaySend(kT0 + 2100ms));
	// The lost acks were written off: the whole window is open again.
	window.OnSent(kT0 + 2100ms);
	EXPECT_TRUE(window.MaySend(kT0 + 2100ms));
	window.OnSent(kT0 + 2100ms);
	EXPECT_FALSE(window.MaySend(kT0 + 2100ms));
	// Late acks beyond what is in flight do not open extra room.
	window.OnAck();
	window.OnAck();
	window.OnAck();
	window.OnSent(kT0 + 2200ms);
	window.OnSent(kT0 + 2200ms);
	EXPECT_FALSE(window.MaySend(kT0 + 2200ms));
}

TEST(WebSession, ConnectRegistersWebPassive)
{
	ViewerRegistry registry(false);
	registry.Register(1, ViewerKind::Native);
	SessionTable table(registry);
	const auto admit = table.Connect("a", kT0);
	ASSERT_TRUE(admit.ok);
	EXPECT_EQ(admit.viewers, 1);
	EXPECT_EQ(table.Count(), 1);
	EXPECT_EQ(registry.Role(admit.id), ViewerRole::Passive);
	EXPECT_EQ(registry.Role(1), ViewerRole::Active);
	EXPECT_FALSE(registry.TryAcquireActiveOperation(admit.id));
}

TEST(WebSession, DisconnectUnregisters)
{
	ViewerRegistry registry(false);
	SessionTable table(registry);
	const auto a = table.Connect("a", kT0);
	const auto b = table.Connect("b", kT0);
	table.Disconnect(a.id);
	EXPECT_FALSE(registry.Role(a.id).has_value());
	EXPECT_EQ(registry.Role(b.id), ViewerRole::Passive);
	EXPECT_EQ(table.Count(), 1);
	table.Disconnect(a.id); // already gone
	EXPECT_EQ(table.Count(), 1);
}

TEST(WebSession, DestructionUnregistersRemainingSessions)
{
	ViewerRegistry registry(false);
	ViewerConnectionId id = 0;
	{
		SessionTable table(registry);
		id = table.Connect("a", kT0).id;
		ASSERT_TRUE(registry.Role(id).has_value());
	}
	EXPECT_FALSE(registry.Role(id).has_value());
}

TEST(WebSession, SameSidReplaces)
{
	ViewerRegistry registry(false);
	SessionTable table(registry, 0);
	const auto first = table.Connect("a", kT0);
	ASSERT_TRUE(first.ok);
	// The table is full (0 spectators + 1), yet the same page reconnecting takes its own place.
	const auto second = table.Connect("a", kT0 + 1s);
	ASSERT_TRUE(second.ok);
	EXPECT_NE(second.id, first.id);
	EXPECT_EQ(second.viewers, 1);
	EXPECT_EQ(table.Count(), 1);
	EXPECT_FALSE(registry.Role(first.id).has_value());
	EXPECT_EQ(registry.Role(second.id), ViewerRole::Passive);
	// The stale socket's late close must not drop the new session.
	table.Disconnect(first.id);
	EXPECT_EQ(table.Count(), 1);
	EXPECT_TRUE(registry.Role(second.id).has_value());
}

TEST(WebSession, CapRejectsBeyondSpectatorsPlusHolder)
{
	ViewerRegistry registry(false);
	SessionTable table(registry, 8);
	for (int i = 0; i < 9; ++i) {
		const auto admit = table.Connect("s" + std::to_string(i), kT0);
		ASSERT_TRUE(admit.ok) << i;
		EXPECT_EQ(admit.viewers, i + 1);
	}
	const auto rejected = table.Connect("s9", kT0);
	EXPECT_FALSE(rejected.ok);
	EXPECT_EQ(rejected.viewers, 9);
	EXPECT_EQ(table.Count(), 9);

	EXPECT_THROW(SessionTable(registry, -1), std::invalid_argument);
	EXPECT_THROW(SessionTable(registry, 33), std::invalid_argument);
	EXPECT_THROW(SessionTable(registry, 5, 4), std::invalid_argument);
	EXPECT_NO_THROW(SessionTable(registry, 32));
	EXPECT_THROW(table.Connect("", kT0), std::invalid_argument);
}

TEST(WebSession, SessionsNeverTakeActiveEvenWhenWebActiveAllowed)
{
	ViewerRegistry registry(false);
	SessionTable table(registry);
	ASSERT_EQ(registry.ActiveSlot(), ActiveSlotState::Vacant);
	const auto a = table.Connect("a", kT0);
	ASSERT_TRUE(a.ok);
	ASSERT_TRUE(table.ClaimUi("a", kT0));
	EXPECT_EQ(registry.Role(a.id), ViewerRole::Passive);
	EXPECT_EQ(registry.ActiveSlot(), ActiveSlotState::Vacant);

	// A /state session only watches: even a registry that lets Web hold Active leaves it Passive and the slot
	// vacant. Active goes to the /ui holder, which the listener registers itself.
	ViewerRegistry permissive(true);
	SessionTable watching(permissive);
	const auto b = watching.Connect("b", kT0);
	ASSERT_TRUE(b.ok);
	EXPECT_EQ(permissive.Role(b.id), ViewerRole::Passive);
	EXPECT_EQ(permissive.ActiveSlot(), ActiveSlotState::Vacant);
	EXPECT_EQ(watching.Count(), 1);
	EXPECT_TRUE(permissive.TryTakeControl(b.id)) << "the slot is free for an explicit Take";
}

TEST(WebSession, ReservationCarriesControlIntentToTheUiClaim)
{
	ViewerRegistry registry(true);
	SessionTable table(registry);
	table.Connect("a", kT0);
	table.Connect("b", kT0);
	table.Connect("c", kT0);

	ASSERT_TRUE(table.ReserveUi("a", kT0, ControlIntent::kSteal));
	ASSERT_TRUE(table.ClaimUi("a", kT0));
	EXPECT_EQ(table.TakeHolderIntent(), ControlIntent::kSteal);
	EXPECT_EQ(table.TakeHolderIntent(), ControlIntent::kNone) << "an intent is applied once";
	table.ReleaseUi("a");

	ASSERT_TRUE(table.ReserveUi("b", kT0, ControlIntent::kTake));
	ASSERT_TRUE(table.ClaimUi("b", kT0));
	EXPECT_EQ(table.TakeHolderIntent(), ControlIntent::kTake);
	table.ReleaseUi("b");

	ASSERT_TRUE(table.ClaimUi("c", kT0)); // no reservation: first /ui alone, nothing asked
	EXPECT_EQ(table.TakeHolderIntent(), ControlIntent::kNone);
	EXPECT_TRUE(table.IsHolderSid("c"));
	EXPECT_FALSE(table.IsHolderSid("a"));
	table.ReleaseUi("c");
	EXPECT_FALSE(table.IsHolderSid("c"));
}

TEST(WebSession, RegistryFailureRejectsSession)
{
	ViewerRegistry registry(false);
	registry.Register(SessionTable::kFirstConnectionId, ViewerKind::Native);
	SessionTable table(registry);
	EXPECT_THROW(table.Connect("a", kT0), std::invalid_argument);
	EXPECT_EQ(table.Count(), 0);
	EXPECT_FALSE(table.ReserveUi("a", kT0));
	// The next id is free, so the page gets in on retry.
	const auto retry = table.Connect("a", kT0);
	ASSERT_TRUE(retry.ok);
	EXPECT_EQ(table.Count(), 1);
}

TEST(WebSession, RegistryFailureOnReconnectDropsSession)
{
	ViewerRegistry registry(false);
	registry.Register(SessionTable::kFirstConnectionId + 1, ViewerKind::Native);
	SessionTable table(registry);
	const auto first = table.Connect("a", kT0);
	ASSERT_TRUE(first.ok);
	ASSERT_EQ(first.id, SessionTable::kFirstConnectionId);
	EXPECT_THROW(table.Connect("a", kT0 + 1s), std::invalid_argument);
	EXPECT_EQ(table.Count(), 0);
	EXPECT_FALSE(registry.Role(first.id).has_value());
	EXPECT_FALSE(table.ReserveUi("a", kT0 + 1s));
	EXPECT_NO_THROW(table.Disconnect(first.id));
}

TEST(WebSession, LostRegistrationThrowsAndDropsSession)
{
	ViewerRegistry registry(false);
	SessionTable table(registry);
	const auto a = table.Connect("a", kT0);
	const auto b = table.Connect("b", kT0);
	ASSERT_TRUE(registry.Unregister(a.id));
	EXPECT_THROW(table.Connect("a", kT0), std::logic_error);
	EXPECT_EQ(table.Count(), 1);
	EXPECT_FALSE(table.ReserveUi("a", kT0));

	ASSERT_TRUE(registry.Unregister(b.id));
	EXPECT_THROW(table.Disconnect(b.id), std::logic_error);
	EXPECT_EQ(table.Count(), 0);
	EXPECT_NO_THROW(table.Disconnect(b.id));
}

TEST(WebSession, ReservationSurvivesReconnect)
{
	ViewerRegistry registry(false);
	SessionTable table(registry);
	table.Connect("a", kT0);
	table.Connect("b", kT0);
	ASSERT_TRUE(table.ReserveUi("a", kT0));
	ASSERT_TRUE(table.Connect("a", kT0 + 1s).ok);
	EXPECT_FALSE(table.ReserveUi("b", kT0 + 1s));
	EXPECT_FALSE(table.ClaimUi("b", kT0 + 1s));
	EXPECT_TRUE(table.ClaimUi("a", kT0 + 2s));
}

TEST(WebSession, UiClaimOnlyWhenVacant)
{
	ViewerRegistry registry(false);
	SessionTable table(registry);
	EXPECT_TRUE(table.ClaimUi("a", kT0)); // /ui may open before /state
	EXPECT_FALSE(table.ClaimUi("b", kT0));
	EXPECT_FALSE(table.ClaimUi("a", kT0));
	const auto a = table.Connect("a", kT0);
	EXPECT_TRUE(table.IsHolder(a.id));
}

TEST(WebSession, UiReleaseVacatesSlot)
{
	ViewerRegistry registry(false);
	SessionTable table(registry);
	const auto a = table.Connect("a", kT0);
	ASSERT_TRUE(table.ClaimUi("a", kT0));
	table.ReleaseUi("b"); // not the holder
	EXPECT_FALSE(table.ClaimUi("b", kT0));
	// Losing /state alone keeps the slot; only the /ui close releases it.
	table.Disconnect(a.id);
	EXPECT_FALSE(table.ClaimUi("b", kT0));
	table.ReleaseUi("a");
	EXPECT_TRUE(table.ClaimUi("b", kT0));
}

TEST(WebSession, ReserveOnlyWhenVacant)
{
	ViewerRegistry registry(false);
	SessionTable table(registry);
	table.Connect("a", kT0);
	table.Connect("b", kT0);
	EXPECT_FALSE(table.ReserveUi("ghost", kT0)); // no /state session
	ASSERT_TRUE(table.ClaimUi("a", kT0));
	EXPECT_FALSE(table.ReserveUi("b", kT0));
	table.ReleaseUi("a");
	EXPECT_TRUE(table.ReserveUi("b", kT0));
	EXPECT_TRUE(table.ClaimUi("b", kT0 + 1s));
}

TEST(WebSession, SecondReserveFails)
{
	ViewerRegistry registry(false);
	SessionTable table(registry);
	table.Connect("a", kT0);
	table.Connect("b", kT0);
	ASSERT_TRUE(table.ReserveUi("a", kT0));
	EXPECT_FALSE(table.ReserveUi("b", kT0));
	EXPECT_FALSE(table.ReserveUi("a", kT0));
}

TEST(WebSession, ReservedSlotRejectsOtherClaim)
{
	ViewerRegistry registry(false);
	SessionTable table(registry);
	const auto a = table.Connect("a", kT0);
	table.Connect("b", kT0);
	ASSERT_TRUE(table.ReserveUi("a", kT0));
	EXPECT_FALSE(table.ClaimUi("b", kT0 + 1s));
	EXPECT_TRUE(table.ClaimUi("a", kT0 + 1s));

	// A reservation dies with its /state session.
	table.ReleaseUi("a");
	ASSERT_TRUE(table.ReserveUi("a", kT0 + 2s));
	table.Disconnect(a.id);
	EXPECT_TRUE(table.ClaimUi("b", kT0 + 2s));
}

TEST(WebSession, ReservationExpiresAfter5s)
{
	ViewerRegistry registry(false);
	SessionTable table(registry);
	table.Connect("a", kT0);
	table.Connect("b", kT0);
	ASSERT_TRUE(table.ReserveUi("a", kT0));
	table.Reap(kT0 + 4999ms);
	EXPECT_FALSE(table.ReserveUi("b", kT0 + 4999ms));
	table.Reap(kT0 + 5s);
	EXPECT_TRUE(table.ReserveUi("b", kT0 + 5s));
	// An expired reservation is not honoured even before Reap runs.
	EXPECT_TRUE(table.ClaimUi("a", kT0 + 10s));
}

TEST(WebSession, ReapsAfter300sSilence)
{
	ViewerRegistry registry(false);
	SessionTable table(registry);
	const auto holder = table.Connect("h", kT0);
	const auto quiet  = table.Connect("q", kT0);
	const auto chatty = table.Connect("c", kT0);
	ASSERT_TRUE(table.ClaimUi("h", kT0));
	table.OnHeartbeat(chatty.id, kT0 + 200s);
	table.OnHeartbeat(424242, kT0 + 200s); // unknown id ignored

	EXPECT_TRUE(table.Reap(kT0 + 300s).empty());
	EXPECT_EQ(table.Reap(kT0 + 301s), std::vector<ViewerConnectionId>{ quiet.id });
	auto later = table.Reap(kT0 + 501s);
	std::sort(later.begin(), later.end());
	EXPECT_EQ(later, (std::vector<ViewerConnectionId>{ quiet.id, chatty.id }));
	// Reap only names sessions; they stay registered until the caller disconnects them.
	EXPECT_EQ(table.Count(), 3);
	EXPECT_TRUE(registry.Role(holder.id).has_value());

	// A reconnect counts as activity.
	table.Disconnect(quiet.id);
	ASSERT_TRUE(table.Connect("q", kT0 + 501s).ok);
	EXPECT_EQ(table.Reap(kT0 + 502s), std::vector<ViewerConnectionId>{ chatty.id });
}

} // namespace
