#include <mujoco_nexus/studio/web/session_table.hpp>

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace mujoco_nexus::studio::web {

std::string RosterLine(int viewers, bool holder, int max_spectators)
{
	return "viewers=" + std::to_string(viewers) + ";role=" + (holder ? "controller" : "spectator") +
	       ";queue_pos=0;queue_len=0;max_spectators=" + std::to_string(max_spectators);
}

StateMessage ClassifyStateMessage(std::string_view text)
{
	if (text == "state_ack") {
		return StateMessage::kAck;
	}
	if (text == "heartbeat") {
		return StateMessage::kHeartbeat;
	}
	if (text == "request_control") {
		return StateMessage::kRequestControl;
	}
	if (text == "force_control") {
		return StateMessage::kForceControl;
	}
	if (text == "leave_queue") {
		return StateMessage::kIgnoredControl;
	}
	return StateMessage::kOther;
}

SendWindow::SendWindow(int max_in_flight, std::chrono::milliseconds ack_timeout)
    : max_in_flight_(max_in_flight), ack_timeout_(ack_timeout)
{
	if (max_in_flight < 1 || ack_timeout <= std::chrono::milliseconds::zero()) {
		throw std::invalid_argument("SendWindow needs at least one payload in flight and a positive ack timeout");
	}
}

bool SendWindow::MaySend(Clock::time_point now)
{
	if (in_flight_ < max_in_flight_) {
		return true;
	}
	if (now - last_sent_ >= ack_timeout_) {
		in_flight_ = 0;
		return true;
	}
	return false;
}

void SendWindow::OnSent(Clock::time_point now)
{
	if (in_flight_ >= max_in_flight_) {
		throw std::logic_error("state payload sent while the send window is full");
	}
	++in_flight_;
	last_sent_ = now;
}

void SendWindow::OnAck()
{
	in_flight_ = std::max(0, in_flight_ - 1);
}

SessionTable::SessionTable(ViewerRegistry &registry, int max_spectators, int hard_cap)
    : registry_(registry), max_spectators_(max_spectators)
{
	if (max_spectators < 0 || max_spectators > hard_cap) {
		throw std::invalid_argument("max_spectators " + std::to_string(max_spectators) + " is outside [0, " +
		                            std::to_string(hard_cap) + "]");
	}
}

SessionTable::~SessionTable()
{
	for (const auto &[sid, session] : sessions_) {
		registry_.Unregister(session.id);
	}
}

SessionTable::Admit SessionTable::Connect(const std::string &sid, Clock::time_point now)
{
	if (sid.empty()) {
		throw std::invalid_argument("browser session id must not be empty");
	}
	auto it = sessions_.find(sid);
	if (it == sessions_.end()) {
		if (static_cast<int>(sessions_.size()) > max_spectators_) {
			return { false, 0, Count() };
		}
	} else {
		// Drop the old socket's registration before the fresh one so the registry never sees both.
		const ViewerConnectionId old = it->second.id;
		if (!registry_.Unregister(old)) {
			Erase(it);
			throw std::logic_error("web viewer " + std::to_string(old) + " was not registered in the ViewerRegistry");
		}
	}

	const ViewerConnectionId id = next_id_++;
	try {
		registry_.RegisterPassive(id, ViewerKind::Web);
	} catch (...) {
		// A replaced socket is already unregistered, so its sid is left without a session.
		if (it != sessions_.end()) {
			Erase(it);
		}
		throw;
	}

	sessions_[sid] = Session{ id, now };
	count_.store(static_cast<int>(sessions_.size()));
	return { true, id, Count() };
}

void SessionTable::Disconnect(ViewerConnectionId id)
{
	auto it = FindById(id);
	if (it == sessions_.end()) {
		return;
	}
	Erase(it);
	if (!registry_.Unregister(id)) {
		throw std::logic_error("web viewer " + std::to_string(id) + " was not registered in the ViewerRegistry");
	}
}

void SessionTable::OnHeartbeat(ViewerConnectionId id, Clock::time_point now)
{
	auto it = FindById(id);
	if (it != sessions_.end()) {
		it->second.last_seen = now;
	}
}

bool SessionTable::ClaimUi(const std::string &sid, Clock::time_point now)
{
	ExpireReservation(now);
	if (holder_ || (reservation_ && reservation_->sid != sid)) {
		return false;
	}
	holder_        = sid;
	holder_intent_ = reservation_ ? reservation_->intent : ControlIntent::kNone;
	reservation_.reset();
	return true;
}

void SessionTable::ReleaseUi(const std::string &sid)
{
	if (holder_ == sid) {
		holder_.reset();
		holder_intent_ = ControlIntent::kNone;
	}
}

ControlIntent SessionTable::TakeHolderIntent()
{
	return std::exchange(holder_intent_, ControlIntent::kNone);
}

bool SessionTable::ReserveUi(const std::string &sid, Clock::time_point now, ControlIntent intent)
{
	ExpireReservation(now);
	if (holder_ || reservation_ || sessions_.count(sid) == 0) {
		return false;
	}
	reservation_ = Reservation{ sid, now, intent };
	return true;
}

bool SessionTable::IsHolder(ViewerConnectionId id) const
{
	auto it = FindById(id);
	return it != sessions_.end() && holder_ == it->first;
}

std::vector<ViewerConnectionId> SessionTable::Reap(Clock::time_point now)
{
	ExpireReservation(now);
	std::vector<ViewerConnectionId> silent;
	for (const auto &[sid, session] : sessions_) {
		if (holder_ != sid && now - session.last_seen > kSilentKick) {
			silent.push_back(session.id);
		}
	}
	return silent;
}

std::map<std::string, SessionTable::Session>::iterator SessionTable::FindById(ViewerConnectionId id)
{
	return std::find_if(sessions_.begin(), sessions_.end(), [id](const auto &s) { return s.second.id == id; });
}

std::map<std::string, SessionTable::Session>::const_iterator SessionTable::FindById(ViewerConnectionId id) const
{
	return std::find_if(sessions_.begin(), sessions_.end(), [id](const auto &s) { return s.second.id == id; });
}

void SessionTable::ExpireReservation(Clock::time_point now)
{
	if (reservation_ && now - reservation_->at >= kReservationExpiry) {
		reservation_.reset();
	}
}

void SessionTable::Erase(std::map<std::string, Session>::iterator it)
{
	if (reservation_ && reservation_->sid == it->first) {
		reservation_.reset();
	}
	sessions_.erase(it);
	count_.store(static_cast<int>(sessions_.size()));
}

} // namespace mujoco_nexus::studio::web
