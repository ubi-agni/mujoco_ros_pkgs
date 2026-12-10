#include <mujoco_nexus/studio/web/web_viewer_listener.hpp>

#include <mujoco_nexus/studio/web/asset_probe.hpp>
#include <mujoco_nexus/studio/web/drop_store.hpp>
#include <mujoco_nexus/studio/web/model_store.hpp>

#include <mujoco/mujoco.h>
#include <studio/web/web_ui_port.h>

// Boost 1.83 any_executor comparison trips GCC's -Wnull-dereference once inlined.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wnull-dereference"
#include <boost/asio.hpp>
#include <boost/beast.hpp>
#pragma GCC diagnostic pop

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cstdio>
#include <deque>
#include <exception>
#include <filesystem>
#include <future>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <thread>
#include <utility>

namespace mujoco_nexus::studio::web {

namespace {

namespace fs        = std::filesystem;
namespace net       = boost::asio;
namespace beast     = boost::beast;
namespace http      = beast::http;
namespace websocket = beast::websocket;
using tcp           = net::ip::tcp;
using error_code    = boost::system::error_code;
using namespace std::chrono_literals;

using Payload = std::shared_ptr<const std::vector<std::byte>>;

// The stock viewer's default; the roster tells browsers the limit.
constexpr int kMaxSpectators = 8;
// Browser text messages are short commands; the longest is a ui_ack with a 64-bit index.
constexpr std::size_t kMaxTextBytes = 256;
// Largest browser message per socket: the client camera message on /state (72 bytes), Hello (8) and Input (328) on
// /ui. Beast closes with 1009 above this.
constexpr std::size_t kMaxMessageBytes = 4096;
constexpr std::size_t kMaxSidBytes     = 128;
// Bounds sockets and memory: browsers beyond it are disconnected at accept.
constexpr std::size_t kMaxConnections = 256;
constexpr auto kHttpReadTimeout       = 30s;
// Request headers include every cookie set for the host name, and cookies for localhost are shared across ports.
constexpr std::uint32_t kMaxHeaderBytes = 32u << 10;
// Re-armed per written block: a slow tunnel may take minutes for a 64 MiB model chunk, but it keeps making progress.
constexpr auto kHttpWriteStallTimeout = 30s;
constexpr auto kAcceptRetryDelay      = 100ms;
constexpr auto kDrainTimeout          = 5s;
// After a 1008 "too slow" close, a browser that does not read cannot receive the close frame either.
constexpr auto kSlowCloseTimeout = 5s;
constexpr auto kHelloTimeout     = 5s;
constexpr auto kReapInterval     = 5s;
constexpr auto kStopGrace        = 1s;
constexpr auto kStopDeadline     = 5s;
// A close frame carries at most 123 bytes of reason.
constexpr std::size_t kMaxCloseReasonBytes = 123;

// Close codes of the stock client protocol.
constexpr std::uint16_t kCloseControllerTaken = 4001;
constexpr std::uint16_t kCloseSessionFull     = 4002;
constexpr std::uint16_t kCloseInactive        = 4003;
constexpr std::uint16_t kCloseNotController   = 4004;

void LogWarning(const std::string &message)
{
	std::fprintf(stderr, "[mujoco_ros web] WARNING: %s\n", message.c_str());
}

void LogError(const std::string &message)
{
	std::fprintf(stderr, "[mujoco_ros web] ERROR: %s\n", message.c_str());
}

/// Cut to the close-frame limit at a UTF-8 character boundary.
std::string CloseReason(std::string text)
{
	if (text.size() > kMaxCloseReasonBytes) {
		std::size_t end = kMaxCloseReasonBytes;
		while (end > 0 && (static_cast<unsigned char>(text[end]) & 0xC0) == 0x80) {
			--end;
		}
		text.resize(end);
	}
	return text;
}

/// The WASM is a pthread build: SharedArrayBuffer needs cross-origin isolation on every response. `set` replaces,
/// so each header appears exactly once. HTTP responses carry no CORS grant: the client loads same-origin, and a grant
/// would let any page the operator visits read the model.
template <typename Fields>
void Isolate(Fields &fields)
{
	fields.set("Cross-Origin-Opener-Policy", "same-origin");
	fields.set("Cross-Origin-Embedder-Policy", "require-corp");
}

std::string_view ContentType(const fs::path &file)
{
	static const std::pair<std::string_view, std::string_view> kTypes[] = {
		{ ".html", "text/html; charset=utf-8" },
		{ ".js", "text/javascript" },
		{ ".wasm", "application/wasm" },
		{ ".data", "application/octet-stream" },
		{ ".json", "application/json" },
		{ ".png", "image/png" },
		{ ".ico", "image/x-icon" },
	};
	const std::string extension = file.extension().string();
	for (const auto &[ext, type] : kTypes) {
		if (extension == ext) {
			return type;
		}
	}
	return "application/octet-stream";
}

fs::path Root(const std::string &dir)
{
	fs::path root = fs::absolute(dir).lexically_normal();
	return root.has_filename() ? root : root.parent_path();
}

/// `root` joined with a request path relative to it; nullopt when the result leaves `root`.
std::optional<fs::path> Contained(const fs::path &root, std::string_view relative)
{
	if (relative.find('\0') != std::string_view::npos || relative.find('\\') != std::string_view::npos) {
		return std::nullopt;
	}
	const fs::path full = (root / fs::path(std::string(relative))).lexically_normal();
	if (std::mismatch(root.begin(), root.end(), full.begin(), full.end()).first != root.end()) {
		return std::nullopt;
	}
	return full;
}

struct Authority
{
	std::string host;
	std::string port;
	bool operator==(const Authority &) const = default;
};

/// "host[:port]" or "[v6]:port", host lowercased; a missing port is `default_port`.
std::optional<Authority> ParseAuthority(std::string_view text, std::string_view default_port)
{
	std::string_view host = text;
	std::string_view port;
	bool has_port = false;
	if (!text.empty() && text.front() == '[') {
		const std::size_t close = text.find(']');
		if (close == std::string_view::npos) {
			return std::nullopt;
		}
		host                        = text.substr(0, close + 1);
		const std::string_view rest = text.substr(close + 1);
		if (!rest.empty()) {
			if (rest.front() != ':') {
				return std::nullopt;
			}
			port     = rest.substr(1);
			has_port = true;
		}
	} else if (const std::size_t colon = text.rfind(':'); colon != std::string_view::npos) {
		host     = text.substr(0, colon);
		port     = text.substr(colon + 1);
		has_port = true;
	}
	if (host.empty() || (has_port && port.empty())) {
		return std::nullopt;
	}
	Authority authority{ std::string(host), std::string(has_port ? port : default_port) };
	std::transform(authority.host.begin(), authority.host.end(), authority.host.begin(),
	               [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
	return authority;
}

/// The stock client opens its WebSockets on the page's own origin, so a browser's `Origin` names the same host and
/// port as its `Host` header. Anything else (another site, "null", no Host) is a cross-origin page.
bool OriginMatchesHost(std::string_view origin, std::string_view host)
{
	const std::size_t separator = origin.find("://");
	if (separator == std::string_view::npos) {
		return false;
	}
	std::string scheme(origin.substr(0, separator));
	std::transform(scheme.begin(), scheme.end(), scheme.begin(),
	               [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
	const std::string_view default_port = scheme == "https" ? "443" : scheme == "http" ? "80" : "";
	const std::string_view rest         = origin.substr(separator + 3);
	if (default_port.empty() || rest.find('/') != std::string_view::npos) {
		return false;
	}
	const auto from_origin = ParseAuthority(rest, default_port);
	const auto from_host   = ParseAuthority(host, default_port);
	return from_origin && from_host && *from_origin == *from_host;
}

enum class Endpoint
{
	kState,
	kUi,
	kDrop,
	kUnknown
};

class HttpSession;
class WsSession;

/// Everything below runs on the listener thread unless a member says otherwise.
struct Core
{
	Core(const WebViewerOptions &opts, ViewerRegistry &reg) : options(opts), registry(reg), sessions(reg, kMaxSpectators)
	{
	}

	void Debug(const std::string &message) const
	{
		if (options.log_debug) {
			options.log_debug(message);
		}
	}

	/// Any thread but the listener's: throws once the listener thread stopped on an error.
	void ThrowIfFailed() const
	{
		if (failed.load(std::memory_order_acquire)) {
			throw std::runtime_error("the web viewer listener stopped serving after an error: " + failure_message);
		}
	}

	void Run();
	void Fail(std::exception_ptr error, std::string message);
	void Accept();
	void ScheduleReap();
	void Reap();
	void BroadcastRoster();
	/// Gives the `/ui` holder what its page asked for: a vacant Active slot for any intent, a steal only for kSteal.
	/// False when it asked for nothing, is not registered yet, or the registry refused.
	bool ApplyControl(ControlIntent intent);
	/// Web↔Web steal: when the `/ui` holder is Active, closes its `/ui` (4001) so the slot frees for the stealer.
	/// A Passive holder (Native or another Web viewer Active) is left alone.
	void ReleaseUiOfActiveWebHolder();
	/// True for the `/ui` holder's page while the registry has it Active.
	bool DropAllowed(const std::string &sid) const;
	/// True for the `/ui` holder's page while the registry has it Active; no lease, for a message that changes no shared
	/// simulation state.
	bool IsActiveHolder(const std::string &sid) const;
	void WakeStateStreams();
	void SendUiBatch(const std::weak_ptr<WsSession> &holder, std::uint64_t generation,
	                 std::vector<std::vector<std::byte>> &messages);
	std::string SessionId(std::string_view query);
	std::pair<std::uint64_t, Payload> LatestState();
	void BeginStop();
	void HardCloseAll();
	/// After the thread was joined: ends what the thread left open.
	void CleanupAfterJoin();

	const WebViewerOptions options;
	ViewerRegistry &registry;
	ModelStore models;
	/// The newest complete drop; read by the LaunchStudio thread.
	DropStore drops;
	// The newest offered download (see WebViewerListener::OfferDownload), read by the listener thread.
	std::mutex download_mutex;
	std::string download_name;
	Payload download_bytes;
	fs::path dist_root;
	fs::path assets_root;

	// Start/Stop caller.
	bool started = false;
	std::thread thread;
	std::shared_future<void> thread_done;
	std::atomic<int> bound_port{ 0 };

	// Written once by the listener thread before `failed` is set; read after it is seen.
	std::exception_ptr failure;
	std::string failure_message;
	std::atomic<bool> failed{ false };

	// Count() is read from any thread.
	SessionTable sessions;

	// The newest `/state` camera message of the Active `/ui` holder's browser, taken once by the LaunchStudio thread.
	std::mutex camera_mutex;
	std::optional<std::vector<std::byte>> client_camera;

	// Latest state payload: written by PublishState, read here.
	std::mutex state_mutex;
	Payload state;
	std::uint64_t state_generation = 0;
	std::atomic<bool> wake_pending{ false };

	// The UI port and the /ui window, shared with the LaunchStudio thread. The port is called only under ui_mutex.
	mutable std::mutex ui_mutex;
	mujoco::studio::WebUiPort *ui_port = nullptr;
	// A port that threw is in an unknown state: no further calls until it is attached again. The exception is
	// rethrown on the LaunchStudio thread.
	bool port_failed = false;
	std::exception_ptr port_error;
	// Counts attaches, so a socket only calls the port it started its session on.
	std::uint64_t port_epoch = 0;
	std::optional<std::uint64_t> ui_generation;
	UiFrameWindow ui_window;
	std::weak_ptr<WsSession> ui_holder;
	// The page origin of ui_holder (the browser's Origin, else http:// and its Host): the stock client opens only
	// absolute URLs, so a download offered to the holder is addressed to it.
	std::string ui_origin;

	// Sockets and timers are declared after the io_context so they are destroyed before it.
	net::io_context ioc;
	tcp::acceptor acceptor{ ioc };
	net::steady_timer reap_timer{ ioc };
	net::steady_timer accept_retry{ ioc };
	std::set<std::shared_ptr<HttpSession>> http_sessions;
	std::set<std::shared_ptr<WsSession>> ws_sessions;
	std::uint64_t next_anonymous = 0;
	bool stopping                = false;
	bool ui_rejection_logged     = false;
};

class WsSession : public std::enable_shared_from_this<WsSession>
{
public:
	WsSession(Core &core, beast::tcp_stream stream, Endpoint endpoint, std::string sid)
	    : endpoint(endpoint)
	    , sid(std::move(sid))
	    , core_(core)
	    , ws_(std::move(stream))
	    , hello_timer_(core.ioc)
	    , slow_close_timer_(core.ioc)
	{
	}

	void Accept(http::request<http::empty_body> request)
	{
		request_ = std::move(request);
		ws_.set_option(websocket::stream_base::timeout{ 5s, 60s, true });
		ws_.set_option(websocket::stream_base::decorator([](websocket::response_type &res) {
			res.set(http::field::server, "mujoco_ros");
			Isolate(res);
			res.set("Access-Control-Allow-Origin", "*");
			res.set("Cross-Origin-Resource-Policy", "cross-origin");
		}));
		// A /drop socket keeps the small limit until it is known to belong to the Active holder.
		ws_.read_message_max(kMaxMessageBytes);
		ws_.async_accept(request_, [self = shared_from_this()](error_code ec) { self->OnAccept(ec); });
	}

	void SendText(std::string text) { Enqueue({ true, std::move(text), nullptr, false, false, {} }); }
	void SendBinary(Payload bytes, bool payload = false)
	{
		Enqueue({ false, {}, std::move(bytes), payload, false, {} });
	}

	/// Closes after everything queued so far; the /ui slot is released at once.
	void Close(std::uint16_t code, std::string reason)
	{
		if (closing_) {
			return;
		}
		closing_ = true;
		if (endpoint == Endpoint::kUi) {
			EndUi();
		}
		if (!accepted_) {
			HardClose();
			return;
		}
		queue_.push_back({ false,
		                   {},
		                   nullptr,
		                   false,
		                   true,
		                   websocket::close_reason(static_cast<websocket::close_code>(code), CloseReason(reason)) });
		if (!writing_) {
			StartWrite();
		}
	}

	void HardClose() { beast::get_lowest_layer(ws_).close(); }

	/// Idempotent teardown: unregisters the session and releases what it held.
	void End()
	{
		if (ended_) {
			return;
		}
		ended_   = true;
		closing_ = true;
		hello_timer_.cancel();
		slow_close_timer_.cancel();
		if (endpoint == Endpoint::kState && admitted) {
			core_.sessions.Disconnect(id);
			if (!core_.stopping) {
				core_.BroadcastRoster();
			}
		}
		if (endpoint == Endpoint::kUi) {
			EndUi();
		}
		HardClose();
		core_.ws_sessions.erase(shared_from_this());
	}

	/// Sends the newest payload when flow control allows; at most one payload waits in the write queue.
	void TrySendState(Clock::time_point now)
	{
		if (endpoint != Endpoint::kState || !admitted || closing_ || payload_queued_) {
			return;
		}
		auto [generation, payload] = core_.LatestState();
		if (!payload || generation == sent_generation_ || !window_.MaySend(now)) {
			return;
		}
		window_.OnSent(now);
		sent_generation_ = generation;
		payload_queued_  = true;
		SendBinary(std::move(payload), true);
	}

	const Endpoint endpoint;
	const std::string sid;
	bool admitted         = false;
	ViewerConnectionId id = 0;

private:
	struct Outgoing
	{
		bool text;
		std::string str;
		Payload bytes;
		bool payload;
		bool close;
		websocket::close_reason reason;
	};

	void OnAccept(error_code ec)
	{
		if (ec) {
			End();
			return;
		}
		accepted_ = true;
		if (core_.stopping) {
			Close(websocket::close_code::going_away, "going away");
		} else if (endpoint == Endpoint::kState) {
			StartState();
		} else if (endpoint == Endpoint::kUi) {
			StartUi();
		} else if (endpoint == Endpoint::kDrop) {
			// Loading a dropped model changes the simulation for every viewer: only the Active /ui holder may.
			if (!core_.DropAllowed(sid)) {
				Close(kCloseNotController, "model drop needs the active controller");
				core_.Debug("[web] /drop refused; message limit " + std::to_string(kMaxMessageBytes) + " bytes");
			} else {
				// One whole file per message, plus the length prefix and the name.
				const DropLimits &limits = core_.options.drop_limits;
				const std::size_t limit  = limits.max_file_bytes + 4 + limits.max_name_bytes;
				ws_.read_message_max(limit);
				core_.Debug("[web] /drop from the Active holder; message limit " + std::to_string(limit) + " bytes");
			}
		} else {
			Close(websocket::close_code::policy_error, "unknown endpoint");
		}
		Read();
	}

	void Read()
	{
		ws_.async_read(buffer_, [self = shared_from_this()](error_code ec, std::size_t) { self->OnRead(ec); });
	}

	void OnRead(error_code ec)
	{
		if (ec) {
			End();
			return;
		}
		if (!closing_) {
			OnMessage();
		}
		buffer_.consume(buffer_.size());
		if (!ended_) {
			Read();
		}
	}

	void OnMessage()
	{
		const bool text = ws_.got_text();
		if (text && buffer_.size() > kMaxTextBytes) {
			Close(websocket::close_code::policy_error, "message too long");
			return;
		}
		if (endpoint == Endpoint::kState) {
			// Binary /state messages carry the client camera message. Only the Active `/ui` holder's browser moves the
			// camera the host streams; anyone else's is dropped unparsed.
			if (text) {
				OnStateText(beast::buffers_to_string(buffer_.data()));
			} else if (core_.IsActiveHolder(sid)) {
				const auto *data = static_cast<const std::byte *>(buffer_.data().data());
				const std::lock_guard<std::mutex> lock(core_.camera_mutex);
				core_.client_camera.emplace(data, data + buffer_.size());
			}
		} else if (endpoint == Endpoint::kUi) {
			OnUiMessage(text);
		} else if (endpoint == Endpoint::kDrop) {
			OnDropMessage();
		}
	}

	/// The role is checked on every message: a holder demoted while its socket is open must not keep loading models.
	/// One binary frame per file ([u32 name length, little-endian][name][bytes]), then an empty frame ends the drop.
	void OnDropMessage()
	{
		if (!core_.DropAllowed(sid)) {
			Close(kCloseNotController, "model drop needs the active controller");
			return;
		}
		if (ws_.got_text()) {
			return;
		}
		const std::size_t size = buffer_.size();
		if (size == 0) {
			FinishDrop();
			return;
		}
		if (size < 4) {
			RefuseDrop(websocket::close_code::policy_error, "malformed drop frame");
			return;
		}
		const auto *data            = static_cast<const unsigned char *>(buffer_.data().data());
		const std::size_t name_size = std::size_t{ data[0] } | std::size_t{ data[1] } << 8 |
		                              std::size_t{ data[2] } << 16 | std::size_t{ data[3] } << 24;
		if (name_size > size - 4) {
			RefuseDrop(websocket::close_code::policy_error, "malformed drop frame");
			return;
		}
		const DropLimits &limits = core_.options.drop_limits;
		const std::string name(reinterpret_cast<const char *>(data + 4), name_size);
		// Each frame is checked as it arrives: an upload with a bad name or too many files stops there instead of
		// piling up memory until its end marker.
		if (name_size > limits.max_name_bytes || drop_files_.size() >= limits.max_files) {
			RefuseDrop(websocket::close_code::policy_error,
			           name_size > limits.max_name_bytes ? "dropped file name too long" : "too many dropped files");
			return;
		}
		try {
			DropStore::ValidateName(name);
		} catch (const std::invalid_argument &e) {
			RefuseDrop(websocket::close_code::policy_error, e.what());
			return;
		}
		// The whole frame counts: names and length prefixes are memory too.
		drop_bytes_ += size;
		if (size - 4 - name_size > limits.max_file_bytes || drop_bytes_ > limits.max_total_bytes) {
			RefuseDrop(websocket::close_code::too_big, "drop too large");
			return;
		}
		drop_files_.push_back({ name, std::vector<std::byte>(reinterpret_cast<const std::byte *>(data + 4 + name_size),
		                                                     reinterpret_cast<const std::byte *>(data + size)) });
	}

	void RefuseDrop(websocket::close_code code, const std::string &reason)
	{
		LogWarning("refused a model drop: " + reason);
		drop_files_.clear();
		Close(code, reason);
	}

	void FinishDrop()
	{
		if (!drop_files_.empty()) {
			try {
				core_.drops.Commit(drop_files_);
				core_.Debug("[web] received a model drop of " + std::to_string(drop_files_.size()) + " file(s)");
			} catch (const std::invalid_argument &e) {
				RefuseDrop(websocket::close_code::policy_error, e.what());
				return;
			} catch (const std::exception &e) {
				LogError(std::string("cannot store a model drop: ") + e.what());
				drop_files_.clear();
				Close(websocket::close_code::internal_error, "cannot store the drop");
				return;
			}
			drop_files_.clear();
		}
		Close(websocket::close_code::normal, "");
	}

	void StartState()
	{
		const auto now                  = Clock::now();
		const SessionTable::Admit admit = core_.sessions.Connect(sid, now);
		if (!admit.ok) {
			core_.Debug("[web] session full; rejecting a browser");
			Close(kCloseSessionFull, "session full");
			return;
		}
		admitted = true;
		id       = admit.id;
		core_.Debug("[web] browser connected (" + std::to_string(admit.viewers) + " total)");
		core_.BroadcastRoster();
		TrySendState(now);
	}

	void OnStateText(const std::string &text)
	{
		const auto now          = Clock::now();
		const StateMessage kind = ClassifyStateMessage(text);
		// Acks keep flowing from hidden tabs, so they are no sign of life.
		if (kind != StateMessage::kAck) {
			core_.sessions.OnHeartbeat(id, now);
		}
		switch (kind) {
			case StateMessage::kAck:
				window_.OnAck();
				TrySendState(now);
				break;
			case StateMessage::kRequestControl:
				OnControlMessage(now, ControlIntent::kTake);
				break;
			case StateMessage::kForceControl:
				OnControlMessage(now, ControlIntent::kSteal);
				break;
			case StateMessage::kIgnoredControl:
				core_.Debug("[web] ignored control queue message '" + text + "'");
				break;
			case StateMessage::kHeartbeat:
				break;
			case StateMessage::kOther:
				core_.Debug("[web] ignored an unknown /state message");
				break;
		}
	}

	/// `request_control` / `force_control`. A page that holds `/ui` already has its UI, so only the Active role can
	/// change. Any other page is granted the vacant `/ui` slot and gets the role when its session starts.
	void OnControlMessage(Clock::time_point now, ControlIntent intent)
	{
		const char *name = intent == ControlIntent::kSteal ? "force_control" : "request_control";
		if (core_.sessions.IsHolderSid(sid)) {
			if (!core_.ApplyControl(intent)) {
				core_.Debug(std::string("[web] ") + name + " from the UI holder changed nothing");
			}
			return;
		}
		if (intent == ControlIntent::kSteal) {
			core_.ReleaseUiOfActiveWebHolder();
		}
		if (core_.sessions.ReserveUi(sid, now, intent)) {
			core_.Debug(std::string("[web] UI slot reserved for a browser sending ") + name);
			SendText("grant");
		} else {
			core_.Debug(std::string("[web] ignored ") + name + ": the UI slot is not vacant");
		}
	}

	std::string PageOrigin() const
	{
		if (const auto origin = request_.find(http::field::origin); origin != request_.end()) {
			return std::string(origin->value());
		}
		return "http://" + std::string(request_[http::field::host]);
	}

	void StartUi()
	{
		bool attached = false;
		bool failed   = false;
		{
			const std::lock_guard<std::mutex> lock(core_.ui_mutex);
			attached = core_.ui_port != nullptr;
			failed   = core_.port_failed;
		}
		if (!attached) {
			Close(kCloseControllerTaken, "controller unavailable");
			return;
		}
		if (failed) {
			Close(websocket::close_code::internal_error, "internal error");
			return;
		}
		if (!core_.sessions.ClaimUi(sid, Clock::now())) {
			core_.Debug("[web] UI slot taken; rejecting a browser");
			Close(kCloseControllerTaken, "controller slot taken");
			return;
		}
		claimed_ = true;
		hello_timer_.expires_after(kHelloTimeout);
		hello_timer_.async_wait([weak = weak_from_this()](error_code ec) {
			const auto self = weak.lock();
			if (!ec && self && !self->ui_started_) {
				self->Close(websocket::close_code::policy_error, "handshake timeout");
			}
		});
	}

	mujoco::studio::BytesView Bytes() const
	{
		const auto data = buffer_.cdata();
		return { static_cast<const std::byte *>(data.data()), data.size() };
	}

	void OnUiMessage(bool text)
	{
		if (!ui_started_) {
			if (text) {
				Close(websocket::close_code::policy_error, "expected a handshake");
			} else {
				OnHello();
			}
			return;
		}
		std::unique_lock<std::mutex> lock(core_.ui_mutex);
		if (text) {
			core_.ui_window.OnAck(beast::buffers_to_string(buffer_.data()));
			return;
		}
		core_.ui_window.OnHolderInput(Clock::now());
		if (core_.ui_port == nullptr || core_.port_epoch != port_epoch_) {
			lock.unlock();
			Close(kCloseControllerTaken, "controller unavailable");
			return;
		}
		if (core_.port_failed) {
			lock.unlock();
			Close(websocket::close_code::internal_error, "internal error");
			return;
		}
		bool accepted = false;
		try {
			accepted = core_.ui_port->PushInput(Bytes());
		} catch (...) {
			PortFailed(lock, "PushInput");
			return;
		}
		lock.unlock();
		if (!accepted) {
			core_.Debug("[web] ignored malformed /ui input");
		}
	}

	void OnHello()
	{
		mujoco::studio::Bytes reply;
		std::uint64_t generation = 0;
		std::string error;
		bool ok = false;
		{
			std::unique_lock<std::mutex> lock(core_.ui_mutex);
			if (core_.ui_port == nullptr) {
				lock.unlock();
				Close(kCloseControllerTaken, "controller unavailable");
				return;
			}
			if (core_.port_failed) {
				lock.unlock();
				Close(websocket::close_code::internal_error, "internal error");
				return;
			}
			try {
				ok = core_.ui_port->StartSession(Bytes(), &reply, &generation, &error);
			} catch (...) {
				PortFailed(lock, "StartSession");
				return;
			}
			if (ok) {
				ui_started_         = true;
				port_epoch_         = core_.port_epoch;
				core_.ui_generation = generation;
				core_.ui_window.Reset();
				core_.ui_holder = weak_from_this();
				core_.ui_origin = PageOrigin();
			}
		}
		if (!ok) {
			// A page running an incompatible client retries every second: say why once.
			if (!core_.ui_rejection_logged) {
				core_.ui_rejection_logged = true;
				LogWarning("rejected a browser UI: " + error);
			}
			Close(websocket::close_code::policy_error, error);
			return;
		}
		hello_timer_.cancel();
		// The registry decides the role. Alone (slot vacant, no native viewer) the first /ui comes back Active; with a
		// native viewer connected it comes back Passive, and only what its page asked for can change that.
		const ViewerRole role = core_.registry.Register(WebViewerListener::kUiHolderId, ViewerKind::Web);
		holder_registered_    = true;
		if (const ControlIntent intent = core_.sessions.TakeHolderIntent();
		    role == ViewerRole::Passive && intent != ControlIntent::kNone && !core_.ApplyControl(intent)) {
			core_.Debug("[web] the UI holder's control request changed nothing");
		}
		SendBinary(std::make_shared<const std::vector<std::byte>>(std::move(reply)));
		core_.Debug("[web] UI session " + std::to_string(generation) + " started");
		core_.BroadcastRoster();
	}

	/// In a catch handler, with `lock` held on ui_mutex: stores the port's exception for the LaunchStudio thread.
	void PortFailed(std::unique_lock<std::mutex> &lock, const char *call)
	{
		RecordPortError(call);
		lock.unlock();
		Close(websocket::close_code::internal_error, "internal error");
	}

	/// In a catch handler, with ui_mutex held.
	void RecordPortError(const char *call)
	{
		core_.port_failed = true;
		core_.port_error  = std::current_exception();
		std::string what  = "unknown exception";
		try {
			throw;
		} catch (const std::exception &e) {
			what = e.what();
		} catch (...) {
		}
		LogError(std::string("the Studio UI port threw in ") + call + ": " + what +
		         "; the listener makes no further calls to it");
	}

	/// Idempotent: ends the UI session, releases the slot and unregisters the holder, in that order, so the slot is
	/// free once the registry no longer lists the holder.
	void EndUi()
	{
		hello_timer_.cancel();
		if (ui_started_) {
			ui_started_ = false;
			const std::lock_guard<std::mutex> lock(core_.ui_mutex);
			if (core_.ui_holder.lock().get() == this) {
				core_.ui_generation.reset();
				core_.ui_window.Reset();
				core_.ui_holder.reset();
				core_.ui_origin.clear();
			}
			if (core_.ui_port != nullptr && !core_.port_failed && core_.port_epoch == port_epoch_) {
				try {
					core_.ui_port->EndSession();
				} catch (...) {
					RecordPortError("EndSession");
				}
			}
		}
		if (claimed_) {
			claimed_ = false;
			core_.sessions.ReleaseUi(sid);
			if (!core_.stopping) {
				core_.BroadcastRoster();
			}
		}
		if (holder_registered_) {
			holder_registered_ = false;
			core_.registry.Unregister(WebViewerListener::kUiHolderId);
		}
	}

	void Enqueue(Outgoing item)
	{
		if (closing_ || !accepted_) {
			return;
		}
		const std::size_t size = Size(item);
		if (queued_bytes_ + size > WebViewerListener::kMaxQueuedBytesPerSocket) {
			CloseTooSlow();
			return;
		}
		queued_bytes_ += size;
		queue_.push_back(std::move(item));
		if (!writing_) {
			StartWrite();
		}
	}

	static std::size_t Size(const Outgoing &item)
	{
		return item.close ? 0 : item.text ? item.str.size() : item.bytes->size();
	}

	/// Drops every unsent message (a write in progress must finish) and closes. A browser that does not read cannot
	/// take the close frame either, so the socket is cut after kSlowCloseTimeout.
	void CloseTooSlow()
	{
		core_.Debug("[web] closing a browser that does not keep up");
		const std::size_t keep = writing_ ? 1 : 0;
		while (queue_.size() > keep) {
			queued_bytes_ -= Size(queue_.back());
			queue_.pop_back();
		}
		Close(websocket::close_code::policy_error, "too slow");
		slow_close_timer_.expires_after(kSlowCloseTimeout);
		slow_close_timer_.async_wait([weak = weak_from_this()](error_code ec) {
			if (const auto self = weak.lock(); !ec && self) {
				self->HardClose();
			}
		});
	}

	void StartWrite()
	{
		writing_       = true;
		Outgoing &item = queue_.front();
		auto self      = shared_from_this();
		if (item.close) {
			ws_.async_close(item.reason, [self](error_code ec) {
				self->writing_ = false;
				if (ec) {
					self->HardClose();
				}
			});
			return;
		}
		ws_.text(item.text);
		const net::const_buffer buffer = item.text ? net::const_buffer(item.str.data(), item.str.size()) :
		                                             net::const_buffer(item.bytes->data(), item.bytes->size());
		ws_.async_write(buffer, [self](error_code ec, std::size_t) { self->OnWrite(ec); });
	}

	void OnWrite(error_code ec)
	{
		writing_ = false;
		if (ec) {
			HardClose();
			return;
		}
		const bool payload = queue_.front().payload;
		queued_bytes_ -= Size(queue_.front());
		queue_.pop_front();
		if (payload) {
			payload_queued_ = false;
			TrySendState(Clock::now());
		}
		if (!queue_.empty() && !writing_) {
			StartWrite();
		}
	}

	Core &core_;
	websocket::stream<beast::tcp_stream> ws_;
	http::request<http::empty_body> request_;
	beast::flat_buffer buffer_;
	std::deque<Outgoing> queue_;
	// Message bytes in queue_, close frames not counted.
	std::size_t queued_bytes_ = 0;
	bool accepted_            = false;
	bool writing_             = false;
	bool closing_             = false;
	bool ended_               = false;

	// /state
	SendWindow window_;
	std::uint64_t sent_generation_ = 0;
	bool payload_queued_           = false;

	// /drop: the files received so far; a drop is stored only once its end marker arrived.
	std::vector<DroppedFile> drop_files_;
	std::size_t drop_bytes_ = 0;

	// /ui. Only the socket whose ClaimUi succeeded releases the slot.
	bool claimed_             = false;
	bool ui_started_          = false;
	bool holder_registered_   = false;
	std::uint64_t port_epoch_ = 0;
	net::steady_timer hello_timer_;
	net::steady_timer slow_close_timer_;
};

class HttpSession : public std::enable_shared_from_this<HttpSession>
{
public:
	HttpSession(Core &core, tcp::socket socket) : core_(core), stream_(std::move(socket)) {}

	void Read()
	{
		parser_.emplace();
		parser_->header_limit(kMaxHeaderBytes);
		stream_.expires_after(kHttpReadTimeout);
		http::async_read(stream_, buffer_, *parser_,
		                 [self = shared_from_this()](error_code ec, std::size_t) { self->OnRead(ec); });
	}

	void Close() { stream_.close(); }

private:
	void End()
	{
		Close();
		core_.http_sessions.erase(shared_from_this());
	}

	void OnRead(error_code ec)
	{
		if (ec == http::error::header_limit) {
			// The rest of the request is still unread: closing at once would reset the connection and the client
			// could lose the answer.
			drain_after_write_ = true;
			Write(Text(http::status::request_header_fields_too_large, "request headers too large\n"), false);
			return;
		}
		if (ec) {
			End();
			return;
		}
		http::request<http::empty_body> req = parser_->release();
		version_                            = req.version();
		const std::string_view target(req.target().data(), req.target().size());
		const std::size_t question  = target.find('?');
		const std::string_view path = target.substr(0, question);
		const std::string_view query =
		    question == std::string_view::npos ? std::string_view{} : target.substr(question + 1);
		const bool ws_path = path == "/state" || path == "/ui" || path == "/drop";

		if (websocket::is_upgrade(req)) {
			// Browsers send Origin on every WebSocket request and apply no same-origin policy to WebSockets, so this
			// is what keeps other sites' pages off /state and /ui. Clients without Origin are not browsers, so no web
			// page can drive them.
			if (const auto origin = req.find(http::field::origin);
			    origin != req.end() && !OriginMatchesHost(origin->value(), req[http::field::host])) {
				core_.Debug("[web] refused a cross-origin WebSocket upgrade");
				Write(Text(http::status::forbidden, "cross-origin WebSocket refused\n"), false);
				return;
			}
			const Endpoint endpoint = path == "/state" ? Endpoint::kState :
			                          path == "/ui"    ? Endpoint::kUi :
			                          path == "/drop"  ? Endpoint::kDrop :
			                                             Endpoint::kUnknown;
			stream_.expires_never();
			auto ws = std::make_shared<WsSession>(core_, std::move(stream_), endpoint, core_.SessionId(query));
			core_.ws_sessions.insert(ws);
			core_.http_sessions.erase(shared_from_this());
			ws->Accept(std::move(req));
			return;
		}

		const bool keep_alive = req.keep_alive();
		try {
			if (req.method() != http::verb::get) {
				Write(Text(http::status::method_not_allowed, "method not allowed\n"), false);
			} else if (ws_path) {
				// A plain request to a WebSocket path, e.g. a speculative probe or a proxy dropping the Upgrade header.
				auto res = Text(http::status::upgrade_required, "WebSocket upgrade required\n");
				res.set(http::field::upgrade, "websocket");
				Write(std::move(res), false);
			} else if (path == "/model") {
				ServeModel(query, keep_alive);
			} else if (path == "/download") {
				ServeDownload(keep_alive);
			} else {
				ServeFile(path, keep_alive);
			}
		} catch (const std::bad_alloc &) {
			LogError("out of memory answering an HTTP request");
			Write(Text(http::status::internal_server_error, "out of memory\n"), false);
		}
	}

	http::response<http::string_body> Text(http::status status, std::string body) const
	{
		http::response<http::string_body> res{ status, version_ };
		res.set(http::field::content_type, "text/plain");
		res.body() = std::move(body);
		return res;
	}

	void ServeModel(std::string_view query, bool keep_alive)
	{
		HttpReply reply = core_.models.Handle(query);
		http::response<http::span_body<const std::byte>> res{ http::int_to_status(static_cast<unsigned>(reply.status)),
			                                                   version_ };
		res.set(http::field::content_type, reply.content_type);
		if (reply.status == 200) {
			res.set(http::field::cache_control, reply.immutable ? "public, max-age=31536000, immutable" : "no-store");
		}
		res.body() = { reply.bytes->data() + reply.offset, reply.size };
		Write(std::move(res), keep_alive, std::move(reply.bytes));
	}

	void ServeDownload(bool keep_alive)
	{
		std::string name;
		Payload bytes;
		{
			const std::lock_guard<std::mutex> lock(core_.download_mutex);
			name  = core_.download_name;
			bytes = core_.download_bytes;
		}
		if (!bytes) {
			Write(Text(http::status::not_found, "no download\n"), keep_alive);
			return;
		}
		http::response<http::span_body<const std::byte>> res{ http::status::ok, version_ };
		res.set(http::field::content_type, "application/octet-stream");
		res.set(http::field::cache_control, "no-store");
		res.set(http::field::content_disposition, "attachment; filename=\"" + name + "\"");
		res.body() = { bytes->data(), bytes->size() };
		Write(std::move(res), keep_alive, std::move(bytes));
	}

	void ServeFile(std::string_view path, bool keep_alive)
	{
		const bool asset          = path.rfind("/assets/", 0) == 0;
		const fs::path &root      = asset ? core_.assets_root : core_.dist_root;
		std::string_view relative = asset ? path.substr(8) : path;
		while (!relative.empty() && relative.front() == '/') {
			relative.remove_prefix(1);
		}
		if (!asset && relative.empty()) {
			relative = "index.html";
		}
		const std::optional<fs::path> file = Contained(root, relative);
		if (!file) {
			Write(Text(http::status::forbidden, "forbidden\n"), keep_alive);
			return;
		}
		std::error_code fs_error;
		http::file_body::value_type body;
		beast::error_code open_error;
		if (fs::is_regular_file(*file, fs_error)) {
			body.open(file->c_str(), beast::file_mode::scan, open_error);
		}
		if (!body.is_open()) {
			Write(Text(http::status::not_found, "not found\n"), keep_alive);
			return;
		}
		http::response<http::file_body> res{ http::status::ok, version_ };
		res.set(http::field::content_type, ContentType(*file));
		if (file->filename() == "index.html") {
			res.set(http::field::cache_control, "no-store");
		}
		res.body() = std::move(body);
		Write(std::move(res), keep_alive);
	}

	/// `owner` keeps the bytes a span body points into alive until the write ends.
	template <typename Body>
	void Write(http::response<Body> &&res, bool keep_alive, std::shared_ptr<const void> owner = nullptr)
	{
		res.set(http::field::server, "mujoco_ros");
		Isolate(res);
		res.keep_alive(keep_alive);
		res.prepare_payload();
		auto message    = std::make_shared<http::response<Body>>(std::move(res));
		auto serializer = std::make_shared<http::response_serializer<Body>>(*message);
		WriteSome(std::move(message), std::move(serializer), std::move(owner));
	}

	/// One block per call, so the stall timeout is re-armed as long as the peer keeps reading.
	template <typename Body>
	void WriteSome(std::shared_ptr<http::response<Body>> message,
	               std::shared_ptr<http::response_serializer<Body>> serializer, std::shared_ptr<const void> owner)
	{
		stream_.expires_after(kHttpWriteStallTimeout);
		http::async_write_some(stream_, *serializer,
		                       [self  = shared_from_this(), message, serializer,
		                        owner = std::move(owner)](error_code ec, std::size_t) mutable {
			                       if (ec) {
				                       self->End();
			                       } else if (!serializer->is_done()) {
				                       self->WriteSome(message, serializer, std::move(owner));
			                       } else if (!message->keep_alive()) {
				                       self->drain_after_write_ ? self->Drain() : self->End();
			                       } else {
				                       self->Read();
			                       }
		                       });
	}

	/// Half-closes, then discards what the client still sends until it closes or kDrainTimeout passes.
	void Drain()
	{
		if (!draining_) {
			draining_ = true;
			error_code ignored;
			stream_.socket().shutdown(tcp::socket::shutdown_send, ignored);
			stream_.expires_after(kDrainTimeout);
		}
		buffer_.clear();
		stream_.async_read_some(buffer_.prepare(4096), [self = shared_from_this()](error_code ec, std::size_t) {
			if (ec) {
				self->End();
			} else {
				self->Drain();
			}
		});
	}

	Core &core_;
	beast::tcp_stream stream_;
	beast::flat_buffer buffer_;
	std::optional<http::request_parser<http::empty_body>> parser_;
	unsigned version_       = 11;
	bool drain_after_write_ = false;
	bool draining_          = false;
};

} // namespace

struct WebViewerListener::Impl : Core
{
	using Core::Core;
};

void Core::Run()
{
	try {
		ioc.run();
	} catch (const std::exception &e) {
		Fail(std::current_exception(), e.what());
	} catch (...) {
		Fail(std::current_exception(), "unknown exception");
	}
}

void Core::Fail(std::exception_ptr error, std::string message)
{
	LogError("the web viewer listener stopped serving: " + message);
	failure         = std::move(error);
	failure_message = std::move(message);
	failed.store(true, std::memory_order_release);
	// Stop accepting and cut every browser off; the sessions are ended by Stop() once the thread is joined.
	stopping = true;
	error_code ignored;
	acceptor.close(ignored);
	HardCloseAll();
}

void Core::Accept()
{
	acceptor.async_accept([this](error_code ec, tcp::socket socket) {
		if (ec == net::error::operation_aborted || stopping) {
			return;
		}
		if (ec) {
			// Out of descriptors, for instance: retrying at once would spin.
			Debug("[web] accept failed: " + ec.message());
			accept_retry.expires_after(kAcceptRetryDelay);
			accept_retry.async_wait([this](error_code wait_ec) {
				if (!wait_ec && !stopping) {
					Accept();
				}
			});
			return;
		} else if (http_sessions.size() + ws_sessions.size() >= kMaxConnections) {
			Debug("[web] connection limit reached; dropping a connection");
			error_code ignored;
			socket.close(ignored);
		} else {
			auto session = std::make_shared<HttpSession>(*this, std::move(socket));
			http_sessions.insert(session);
			session->Read();
		}
		Accept();
	});
}

void Core::ScheduleReap()
{
	reap_timer.expires_after(kReapInterval);
	reap_timer.async_wait([this](error_code ec) {
		if (ec || stopping) {
			return;
		}
		Reap();
		ScheduleReap();
	});
}

void Core::Reap()
{
	const std::vector<ViewerConnectionId> silent = sessions.Reap(Clock::now());
	if (silent.empty()) {
		return;
	}
	const auto open = ws_sessions;
	for (const ViewerConnectionId id : silent) {
		for (const auto &session : open) {
			if (session->endpoint == Endpoint::kState && session->id == id) {
				Debug("[web] closing an inactive browser");
				session->Close(kCloseInactive, "inactive");
			}
		}
		sessions.Disconnect(id);
	}
	BroadcastRoster();
}

void Core::BroadcastRoster()
{
	const int viewers = sessions.Count();
	for (const auto &session : ws_sessions) {
		if (session->endpoint == Endpoint::kState && session->admitted) {
			session->SendText(RosterLine(viewers, sessions.IsHolder(session->id), kMaxSpectators));
		}
	}
}

bool Core::ApplyControl(ControlIntent intent)
{
	constexpr ViewerConnectionId holder = WebViewerListener::kUiHolderId;
	const auto role                     = registry.Role(holder);
	if (!role || *role == ViewerRole::Active || intent == ControlIntent::kNone) {
		return false;
	}
	// A vacant slot is taken, never stolen, whichever message came in; an occupied one only changes hands where the
	// registry's matrix allows it (never from Native Active).
	if (registry.TryTakeControl(holder)) {
		return true;
	}
	return intent == ControlIntent::kSteal && registry.TryStealControl(holder);
}

void Core::ReleaseUiOfActiveWebHolder()
{
	if (registry.Role(WebViewerListener::kUiHolderId) != ViewerRole::Active) {
		return;
	}
	std::shared_ptr<WsSession> holder;
	{
		const std::lock_guard<std::mutex> lock(ui_mutex);
		holder = ui_holder.lock();
	}
	if (!holder) {
		// The UI port detached and the holder is already closing; the steal is refused until it has left.
		LogWarning("force_control: the Active /ui holder has no open session; steal refused");
		return;
	}
	Debug("[web] force_control: the Active /ui holder hands its slot over");
	holder->Close(kCloseControllerTaken, "controller taken");
}

bool Core::DropAllowed(const std::string &sid) const
{
	return sessions.IsHolderSid(sid) &&
	       static_cast<bool>(registry.TryAcquireActiveOperation(WebViewerListener::kUiHolderId));
}

bool Core::IsActiveHolder(const std::string &sid) const
{
	return sessions.IsHolderSid(sid) && registry.Role(WebViewerListener::kUiHolderId) == ViewerRole::Active;
}

void Core::WakeStateStreams()
{
	// Cleared first: a payload published meanwhile posts another wake rather than being missed.
	wake_pending   = false;
	const auto now = Clock::now();
	for (const auto &session : ws_sessions) {
		session->TrySendState(now);
	}
}

void Core::SendUiBatch(const std::weak_ptr<WsSession> &holder, std::uint64_t generation,
                       std::vector<std::vector<std::byte>> &messages)
{
	const auto session = holder.lock();
	{
		const std::lock_guard<std::mutex> lock(ui_mutex);
		if (!session || ui_generation != generation) {
			Debug("[web] discarded a UI batch of session " + std::to_string(generation) + ": the holder left");
			return;
		}
	}
	for (auto &message : messages) {
		session->SendBinary(std::make_shared<const std::vector<std::byte>>(std::move(message)));
	}
}

std::string Core::SessionId(std::string_view query)
{
	while (!query.empty()) {
		const std::size_t end       = query.find('&');
		const std::string_view part = query.substr(0, end);
		if (part.size() > 4 && part.rfind("sid=", 0) == 0) {
			return std::string(part.substr(4, kMaxSidBytes));
		}
		if (end == std::string_view::npos) {
			break;
		}
		query.remove_prefix(end + 1);
	}
	return "anon-" + std::to_string(++next_anonymous);
}

std::pair<std::uint64_t, Payload> Core::LatestState()
{
	const std::lock_guard<std::mutex> lock(state_mutex);
	return { state_generation, state };
}

void Core::BeginStop()
{
	stopping = true;
	error_code ignored;
	acceptor.close(ignored);
	reap_timer.cancel();
	accept_retry.cancel();
	for (const auto &session : std::set<std::shared_ptr<HttpSession>>(http_sessions)) {
		session->Close();
	}
	for (const auto &session : std::set<std::shared_ptr<WsSession>>(ws_sessions)) {
		session->Close(websocket::close_code::going_away, "going away");
	}
}

void Core::HardCloseAll()
{
	for (const auto &session : http_sessions) {
		session->Close();
	}
	for (const auto &session : ws_sessions) {
		session->HardClose();
	}
}

void Core::CleanupAfterJoin()
{
	stopping = true;
	for (const auto &session : std::set<std::shared_ptr<WsSession>>(ws_sessions)) {
		session->End();
	}
	for (const auto &session : http_sessions) {
		session->Close();
	}
	http_sessions.clear();
	bound_port = 0;
}

UiFrameWindow::UiFrameWindow(std::chrono::milliseconds ack_timeout) : ack_timeout_(ack_timeout)
{
	if (ack_timeout <= std::chrono::milliseconds::zero()) {
		throw std::invalid_argument("UiFrameWindow needs a positive ack timeout");
	}
}

bool UiFrameWindow::IsOpen(Clock::time_point now) const
{
	return !in_flight_ || (now - sent_at_ >= ack_timeout_ && last_input_ > sent_at_);
}

void UiFrameWindow::OnSent(std::uint64_t frame_index, Clock::time_point now)
{
	if (!IsOpen(now)) {
		throw std::logic_error("UI batch sent while the previous one is in flight");
	}
	in_flight_    = true;
	expected_ack_ = "ui_ack=" + std::to_string(frame_index);
	sent_at_      = now;
}

bool UiFrameWindow::OnAck(std::string_view text)
{
	if (!in_flight_ || text != expected_ack_) {
		return false;
	}
	in_flight_ = false;
	return true;
}

void UiFrameWindow::OnHolderInput(Clock::time_point now)
{
	last_input_ = now;
}

void UiFrameWindow::Reset()
{
	in_flight_ = false;
	expected_ack_.clear();
	sent_at_    = {};
	last_input_ = {};
}

WebViewerListener::WebViewerListener(const WebViewerOptions &options, ViewerRegistry &registry)
    : impl_(std::make_unique<Impl>(options, registry))
{
}

WebViewerListener::~WebViewerListener()
{
	try {
		Stop();
	} catch (const std::exception &e) {
		if (impl_->thread.joinable()) {
			// The thread still uses this object, so it cannot be freed.
			LogError(std::string("cannot destroy the web viewer listener: ") + e.what());
			std::terminate();
		}
		// The thread is gone; its error was already logged and cannot propagate out of a destructor.
		LogError(std::string("the web viewer listener was destroyed after an error: ") + e.what());
	} catch (...) {
		if (impl_->thread.joinable()) {
			LogError("cannot destroy the web viewer listener: unknown exception");
			std::terminate();
		}
		LogError("the web viewer listener was destroyed after an unknown error");
	}
}

void WebViewerListener::Start()
{
	Impl &core = *impl_;
	if (!core.options.enable) {
		return;
	}
	if (core.started) {
		throw std::logic_error("WebViewerListener::Start called twice");
	}
	// The browser client parses the model bundle (MJB) and the mjSTATE_INTEGRATION state with the MuJoCo it embeds.
	if (std::string_view(mj_versionString()) != kWebClientVersion) {
		throw std::runtime_error(std::string("the web viewer client embeds MuJoCo ") + kWebClientVersion +
		                         ", but the host runs MuJoCo " + mj_versionString());
	}
	if (core.options.port < 0 || core.options.port > 65535) {
		throw std::runtime_error("web viewer port " + std::to_string(core.options.port) + " is outside [0, 65535]");
	}
	const ClientAssets assets = ResolveClientAssets(core.options.dist_dir, core.options.assets_dir);
	core.dist_root            = Root(assets.dist_dir);
	core.assets_root          = Root(assets.assets_dir);

	error_code ec;
	const net::ip::address address = net::ip::make_address(core.options.bind_address, ec);
	if (ec) {
		throw std::runtime_error("invalid web viewer bind address '" + core.options.bind_address + "'");
	}
	if (!address.is_loopback()) {
		LogWarning("the web viewer listens on the non-loopback address " + core.options.bind_address +
		           ". It has no authentication: anyone who can reach the port can watch and, unless "
		           "web_viewer.allow_active is false, take control of the simulation: edit the model, load files, "
		           "change settings and quit the server.");
	}
	const tcp::endpoint endpoint(address, static_cast<unsigned short>(core.options.port));
	core.acceptor.open(endpoint.protocol(), ec);
	if (!ec) {
		core.acceptor.set_option(tcp::acceptor::reuse_address(true), ec);
	}
	if (!ec) {
		core.acceptor.bind(endpoint, ec);
	}
	if (!ec) {
		core.acceptor.listen(net::socket_base::max_listen_connections, ec);
	}
	if (ec) {
		error_code ignored;
		core.acceptor.close(ignored);
		throw std::runtime_error("the web viewer cannot listen on " + core.options.bind_address + ":" +
		                         std::to_string(core.options.port) + ": " + ec.message());
	}
	core.bound_port = core.acceptor.local_endpoint().port();
	core.started    = true;
	core.Debug("[web] serving " + assets.dist_dir + " and " + assets.assets_dir + " on " + core.options.bind_address +
	           ":" + std::to_string(core.bound_port));

	core.Accept();
	core.ScheduleReap();
	std::promise<void> done;
	core.thread_done = done.get_future().share();
	core.thread      = std::thread([&core, done = std::move(done)]() mutable {
      core.Run();
      done.set_value();
   });
}

void WebViewerListener::Stop()
{
	Impl &core = *impl_;
	if (!core.thread.joinable()) {
		return;
	}
	net::post(core.ioc, [&core] { core.BeginStop(); });
	if (core.thread_done.wait_for(kStopGrace) != std::future_status::ready) {
		// Browsers that do not answer the close handshake are cut off; ioc.stop() is retried in case a handler
		// re-armed work meanwhile.
		net::post(core.ioc, [&core] { core.HardCloseAll(); });
		const auto deadline = std::chrono::steady_clock::now() + kStopDeadline;
		while (core.thread_done.wait_for(100ms) != std::future_status::ready) {
			if (std::chrono::steady_clock::now() > deadline) {
				throw std::runtime_error("the web viewer listener thread did not stop within the deadline");
			}
			core.ioc.stop();
		}
	}
	core.thread.join();
	const bool failed = core.failed.load(std::memory_order_acquire);
	try {
		core.CleanupAfterJoin();
	} catch (const std::exception &e) {
		if (!failed) {
			throw;
		}
		LogError(std::string("ending the web viewer sessions after the failure also failed: ") + e.what());
	} catch (...) {
		if (!failed) {
			throw;
		}
		LogError("ending the web viewer sessions after the failure also failed");
	}
	if (failed) {
		std::rethrow_exception(core.failure);
	}
}

std::optional<std::string> WebViewerListener::TakeDroppedModel()
{
	return impl_->drops.TakeRoot();
}

std::optional<std::vector<std::byte>> WebViewerListener::TakeClientCamera()
{
	const std::lock_guard<std::mutex> lock(impl_->camera_mutex);
	std::optional<std::vector<std::byte>> message;
	message.swap(impl_->client_camera);
	return message;
}

std::string WebViewerListener::OfferDownload(std::string filename, std::vector<std::byte> bytes)
{
	if (filename.empty() || bytes.empty()) {
		throw std::invalid_argument("WebViewerListener::OfferDownload needs a filename and bytes");
	}
	Impl &core = *impl_;
	std::string origin;
	{
		const std::lock_guard<std::mutex> lock(core.ui_mutex);
		origin = core.ui_origin;
	}
	if (origin.empty()) {
		throw std::runtime_error("no web UI holder to offer a download to");
	}
	// The name goes into a response header and the browser's save dialog: keep it to plain file name characters.
	for (char &c : filename) {
		if (!std::isalnum(static_cast<unsigned char>(c)) && c != '.' && c != '_' && c != '-') {
			c = '_';
		}
	}
	const std::lock_guard<std::mutex> lock(core.download_mutex);
	core.download_name  = filename.substr(0, 100);
	core.download_bytes = std::make_shared<const std::vector<std::byte>>(std::move(bytes));
	return origin + "/download";
}

int WebViewerListener::Port() const
{
	return impl_->bound_port;
}

std::uint32_t WebViewerListener::SetModel(std::vector<std::byte> bundle)
{
	Impl &core = *impl_;
	core.ThrowIfFailed();
	const std::uint32_t crc = core.models.SetCurrent(std::move(bundle));
	const std::lock_guard<std::mutex> lock(core.state_mutex);
	core.state.reset();
	return crc;
}

void WebViewerListener::PublishState(std::vector<std::byte> payload)
{
	Impl &core = *impl_;
	core.ThrowIfFailed();
	if (core.sessions.Count() == 0) {
		return;
	}
	{
		const std::lock_guard<std::mutex> lock(core.state_mutex);
		core.state = std::make_shared<const std::vector<std::byte>>(std::move(payload));
		++core.state_generation;
	}
	if (!core.wake_pending.exchange(true)) {
		net::post(core.ioc, [&core] { core.WakeStateStreams(); });
	}
}

void WebViewerListener::AttachUiPort(mujoco::studio::WebUiPort *port)
{
	if (port == nullptr) {
		throw std::invalid_argument("WebViewerListener::AttachUiPort: null port");
	}
	const std::lock_guard<std::mutex> lock(impl_->ui_mutex);
	if (impl_->ui_port != nullptr) {
		throw std::logic_error("WebViewerListener::AttachUiPort: a port is already attached");
	}
	impl_->ui_port     = port;
	impl_->port_failed = false;
	impl_->port_error  = nullptr;
	++impl_->port_epoch;
}

void WebViewerListener::DetachUiPort()
{
	Impl &core = *impl_;
	std::weak_ptr<WsSession> holder;
	{
		const std::lock_guard<std::mutex> lock(core.ui_mutex);
		core.ui_port     = nullptr;
		core.port_failed = false;
		core.port_error  = nullptr;
		core.ui_generation.reset();
		core.ui_window.Reset();
		holder = std::exchange(core.ui_holder, {});
		core.ui_origin.clear();
	}
	net::post(core.ioc, [holder] {
		if (const auto session = holder.lock()) {
			session->Close(kCloseControllerTaken, "controller unavailable");
		}
	});
}

bool WebViewerListener::UiWindowOpen() const
{
	impl_->ThrowIfFailed();
	const std::lock_guard<std::mutex> lock(impl_->ui_mutex);
	if (impl_->port_error) {
		std::rethrow_exception(impl_->port_error);
	}
	return impl_->ui_generation.has_value() && impl_->ui_window.IsOpen(Clock::now());
}

void WebViewerListener::PublishUiFrame(std::vector<std::vector<std::byte>> frame_batch, std::uint64_t frame_index,
                                       std::uint64_t session_generation)
{
	if (frame_batch.empty()) {
		throw std::invalid_argument("WebViewerListener::PublishUiFrame: empty batch");
	}
	Impl &core = *impl_;
	core.ThrowIfFailed();
	const auto now = Clock::now();
	std::weak_ptr<WsSession> holder;
	{
		const std::lock_guard<std::mutex> lock(core.ui_mutex);
		if (core.port_error) {
			std::rethrow_exception(core.port_error);
		}
		if (!core.ui_window.IsOpen(now)) {
			throw std::logic_error("WebViewerListener::PublishUiFrame: the previous UI batch is in flight");
		}
		if (core.ui_generation == session_generation) {
			holder = core.ui_holder;
		}
		if (!holder.expired()) {
			core.ui_window.OnSent(frame_index, now);
		}
	}
	if (holder.expired()) {
		core.Debug("[web] discarded a UI batch of session " + std::to_string(session_generation) +
		           ": no holder, or the holder changed");
		return;
	}
	auto messages = std::make_shared<std::vector<std::vector<std::byte>>>(std::move(frame_batch));
	net::post(core.ioc, [&core, holder, session_generation, messages] {
		core.SendUiBatch(holder, session_generation, *messages);
	});
}

int WebViewerListener::ClientCount() const
{
	impl_->ThrowIfFailed();
	return impl_->sessions.Count();
}

} // namespace mujoco_nexus::studio::web
