#pragma once

#include <atomic>
#include <chrono>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <mujoco_ros/studio/viewer_registry.hpp>

namespace mujoco_ros::studio::web {

using Clock = std::chrono::steady_clock;

/// Roster text frame sent on `/state`. The control queue of the stock viewer is not offered, so its fields are 0.
std::string RosterLine(int viewers, bool holder, int max_spectators);

/// Text messages a browser sends on `/state`. `force_control` and `leave_queue` belong to the stock control queue,
/// which is not offered: they are recognized only so they can be ignored.
enum class StateMessage
{
	kAck,
	kHeartbeat,
	kRequestControl,
	kIgnoredControl,
	kOther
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
 * Every admitted `/state` session is registered in the host ViewerRegistry as ViewerKind::Web and must come back
 * Passive: a session the registry made Active is unregistered and Connect throws. The UI slot is keyed by the page's
 * session id (`sid`) because its `/ui` socket may open before its `/state` session.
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

	/// Succeeds when the slot is vacant and unreserved, or reserved for `sid`.
	bool ClaimUi(const std::string &sid, Clock::time_point now);
	/// Call only for the `/ui` socket whose ClaimUi succeeded: a rejected socket of the same sid must not release it.
	void ReleaseUi(const std::string &sid);
	/// Answer to `request_control`: succeeds only for a sid with a `/state` session while the slot is vacant and
	/// unreserved. The caller then sends `grant`.
	bool ReserveUi(const std::string &sid, Clock::time_point now);
	/// True when the session's sid holds the UI slot (roster role `controller`).
	bool IsHolder(ViewerConnectionId id) const;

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
	std::optional<Reservation> reservation_;
	std::atomic<int> count_{ 0 };
};

} // namespace mujoco_ros::studio::web
