#pragma once

#include <atomic>
#include <chrono>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <mujoco_nexus/studio/viewer_registry.hpp>

namespace mujoco_nexus::studio::web {

using Clock = std::chrono::steady_clock;

/// Roster text frame sent on `/state`. The control queue of the stock viewer is not offered, so its fields are 0.
std::string RosterLine(int viewers, bool holder, int max_spectators);

/// Text messages a browser sends on `/state`. `request_control` takes a vacant slot, `force_control` also steals from
/// a lower-ranked holder. `leave_queue` belongs to the stock control queue, which is not offered: it is recognized only
/// so it can be ignored.
enum class StateMessage
{
	kAck,
	kHeartbeat,
	kRequestControl,
	kForceControl,
	kIgnoredControl,
	kOther
};

/// What a page asked for with the control message that reserved its `/ui` slot. Applied once its `/ui` session starts.
enum class ControlIntent
{
	kNone, ///< No message: the page opened `/ui` on its own, so only the first-/ui-alone rule can make it Active.
	kTake, ///< `request_control`: take the Active slot if it is vacant.
	kSteal ///< `force_control`: take it if vacant, else steal it where the registry allows.
};

/// Exact, case-sensitive match of untrusted browser text; anything unrecognized is `kOther`.
StateMessage ClassifyStateMessage(std::string_view text);

/**
 * @brief Flow control of one `/state` socket: at most `max_in_flight` payloads await a `state_ack`.
 *
 * When the window is full and no ack arrived within `ack_timeout` of the last send, the acks are taken as lost and
 * the window reopens, so a dropped ack never stalls the stream.
 */
class SendWindow
{
public:
	/// Throws std::invalid_argument if `max_in_flight` < 1 or `ack_timeout` is not positive.
	explicit SendWindow(int max_in_flight = 8, std::chrono::milliseconds ack_timeout = std::chrono::seconds(2));

	/// Not a pure query: on ack timeout it resets the in-flight count to 0.
	bool MaySend(Clock::time_point now);
	/// Throws std::logic_error when the window is full (MaySend was not consulted).
	void OnSent(Clock::time_point now);
	/// An ack with nothing in flight (late, after a timeout reset) is ignored.
	void OnAck();

private:
	int max_in_flight_;
	std::chrono::milliseconds ack_timeout_;
	int in_flight_ = 0;
	Clock::time_point last_sent_{};
};

/**
 * @brief Browser sessions of the web viewer: the `/state` sockets and the single `/ui` slot.
 *
 * Every admitted `/state` session is registered in the host ViewerRegistry as a Passive ViewerKind::Web viewer, even
 * when the registry lets Web hold Active and the slot is vacant: a `/state` session only watches. Active goes to the
 * `/ui` holder, which the listener registers itself. The UI slot is keyed by the page's session id (`sid`) because its
 * `/ui` socket may open before its `/state` session. Holding the slot does not depend on the Active role: a holder
 * that loses Active stays the holder.
 *
 * Mutated only on the listener io thread; Count() may be read from any thread. The registry must outlive the table.
 */
class SessionTable
{
public:
	struct Admit
	{
		bool ok;
		ViewerConnectionId id;
		int viewers;
	};

	/// Web connection ids start here, clear of the small ids the host gives Native viewers.
	static constexpr ViewerConnectionId kFirstConnectionId = ViewerConnectionId{ 1 } << 48;
	static constexpr std::chrono::seconds kReservationExpiry{ 5 };
	static constexpr std::chrono::seconds kSilentKick{ 300 };

	/// Throws std::invalid_argument if `max_spectators` is outside [0, hard_cap].
	explicit SessionTable(ViewerRegistry &registry, int max_spectators = 8, int hard_cap = 32);
	/// Unregisters every remaining session.
	~SessionTable();
	SessionTable(const SessionTable &)            = delete;
	SessionTable &operator=(const SessionTable &) = delete;

	/// A new sid is rejected (`ok == false`) once the table holds more than `max_spectators` sessions, so the holder
	/// plus `max_spectators` spectators fit. A known sid replaces its old socket under a fresh id without using a
	/// slot; the old id is unregistered first and becomes unknown. Registry errors propagate and leave the sid
	/// without a session. Throws std::invalid_argument for an empty sid.
	Admit Connect(const std::string &sid, Clock::time_point now);
	/// Unknown ids (already replaced or disconnected) are ignored. Clears a reservation held by the session's sid;
	/// the UI slot itself is released only by ReleaseUi.
	void Disconnect(ViewerConnectionId id);
	/// Liveness of a session; unknown ids are ignored.
	void OnHeartbeat(ViewerConnectionId id, Clock::time_point now);

	/// Succeeds when the slot is vacant and unreserved, or reserved for `sid`; the claim then carries the reservation's
	/// intent.
	bool ClaimUi(const std::string &sid, Clock::time_point now);
	/// Call only for the `/ui` socket whose ClaimUi succeeded: a rejected socket of the same sid must not release it.
	void ReleaseUi(const std::string &sid);
	/// Answer to `request_control` / `force_control`: succeeds only for a sid with a `/state` session while the slot
	/// is vacant and unreserved. The caller then sends `grant`. The intent is handed to the ClaimUi that follows.
	bool ReserveUi(const std::string &sid, Clock::time_point now, ControlIntent intent = ControlIntent::kNone);
	/// True when the session's sid holds the UI slot (roster role `controller`).
	bool IsHolder(ViewerConnectionId id) const;
	/// True when `sid` holds the UI slot, whether or not it has a `/state` session.
	bool IsHolderSid(const std::string &sid) const { return holder_ == sid; }
	/// The intent the current holder claimed the slot with; returns it once, then kNone.
	ControlIntent TakeHolderIntent();

	/// Expires a reservation unclaimed for kReservationExpiry and returns the non-holder sessions silent for more
	/// than kSilentKick. The returned sessions stay until the caller closes them and calls Disconnect.
	std::vector<ViewerConnectionId> Reap(Clock::time_point now);

	int Count() const { return count_.load(); }

private:
	struct Session
	{
		ViewerConnectionId id;
		Clock::time_point last_seen;
	};
	struct Reservation
	{
		std::string sid;
		Clock::time_point at;
		ControlIntent intent;
	};

	std::map<std::string, Session>::iterator FindById(ViewerConnectionId id);
	std::map<std::string, Session>::const_iterator FindById(ViewerConnectionId id) const;
	void ExpireReservation(Clock::time_point now);
	void Erase(std::map<std::string, Session>::iterator it);

	ViewerRegistry &registry_;
	int max_spectators_;
	ViewerConnectionId next_id_ = kFirstConnectionId;
	std::map<std::string, Session> sessions_;
	std::optional<std::string> holder_;
	ControlIntent holder_intent_ = ControlIntent::kNone;
	std::optional<Reservation> reservation_;
	std::atomic<int> count_{ 0 };
};

} // namespace mujoco_nexus::studio::web
