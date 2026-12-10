#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <mujoco_nexus/studio/viewer_registry.hpp>
#include <mujoco_nexus/studio/web/session_table.hpp>

namespace mujoco::studio {
class WebUiPort;
} // namespace mujoco::studio

namespace mujoco_nexus::studio::web {

/// Bounds on what one `/drop` may make the host hold. Every frame counts whole (name and length prefix included)
/// toward `max_total_bytes`.
struct DropLimits
{
	/// Largest single file; the stock client refuses files above 64 MiB as well.
	std::size_t max_file_bytes  = std::size_t{ 64 } << 20;
	std::size_t max_total_bytes = std::size_t{ 256 } << 20;
	std::size_t max_files       = 4096;
	std::size_t max_name_bytes  = 4096;
};

struct WebViewerOptions
{
	/// Off by default: a disabled listener's Start() binds nothing and probes nothing.
	bool enable = false;
	/// The viewer has no authentication; a non-loopback address logs a warning.
	std::string bind_address = "127.0.0.1";
	/// 0 picks a free port; Port() reports the one bound.
	int port = 8080;
	/// Overrides of the pip-located client files and Studio assets (see ResolveClientAssets).
	std::string dist_dir;
	std::string assets_dir;
	/// Optional verbose breadcrumb sink (empty: silent). Warnings and errors go to stderr. Called from the listener
	/// thread and from the threads calling the listener, so it must be thread-safe. It should not throw: an exception
	/// on the listener thread stops the listener like any other listener-thread error.
	std::function<void(const std::string &)> log_debug;
	DropLimits drop_limits;
};

/**
 * @brief Flow control of the `/ui` stream: at most one UI batch awaits the browser's `ui_ack=<frame_index>`.
 *
 * Batches are deltas against the previous frame, so a batch is never dropped or re-sent; the window only decides
 * when the next one may go out. After `ack_timeout` without the ack, the window reopens only if the holder sent
 * input after the last send: a hidden tab sends no input, draws nothing and must not pile frames up.
 */
class UiFrameWindow
{
public:
	/// Throws std::invalid_argument if `ack_timeout` is not positive.
	explicit UiFrameWindow(std::chrono::milliseconds ack_timeout = std::chrono::seconds(2));

	bool IsOpen(Clock::time_point now) const;
	/// Throws std::logic_error while the window is closed.
	void OnSent(std::uint64_t frame_index, Clock::time_point now);
	/// Reopens the window for `ui_ack=<frame_index>` of the batch in flight; any other text is ignored (false).
	bool OnAck(std::string_view text);
	void OnHolderInput(Clock::time_point now);
	/// For a new holder session: nothing in flight, no input seen.
	void Reset();

private:
	std::chrono::milliseconds ack_timeout_;
	bool in_flight_ = false;
	std::string expected_ack_;
	Clock::time_point sent_at_{};
	Clock::time_point last_input_{};
};

/**
 * @brief Serves the stock MuJoCo Studio browser client (4.0.1 protocol) from inside the Studio host.
 *
 * HTTP: `/` and the client files from the dist dir, `/assets/<file>` from the Studio assets dir, `/model[?...]`
 * from the model store. WebSocket: `/state` streams the latest state payload to every browser, with roster text and
 * `state_ack` flow control; `/ui` gives one browser (the holder) the Studio UI through the attached WebUiPort;
 * `/drop` is accepted only from the Active `/ui` holder and refused with 4004 for anyone else; its files are
 * written to a private temp dir and the root model is handed over by `TakeDroppedModel`. `GET /download` serves the
 * one file offered by `OfferDownload`.
 *
 * Roles. Every `/state` session is registered in `registry` as a Passive ViewerKind::Web connection and never holds
 * Active. The `/ui` holder is registered as kUiHolderId once its session starts, and only it can be Active:
 *   - alone (slot vacant, no Native viewer registered) the first `/ui` is Active, when the registry lets Web hold
 * Active;
 *   - `request_control` takes a vacant Active slot for the page, and grants it the vacant `/ui` slot;
 *   - `force_control` does the same, and also steals an occupied slot where the registry's matrix allows (Native over
 *     Web, Web over Web, never Web over Native); otherwise nothing changes;
 *   - losing Active (a steal, or a Take elsewhere) leaves the holder Passive on the same `/ui` slot, which frees only
 *     when its socket closes. Passive keeps the free camera and pause/speed;
 *   - `leave_queue` is ignored: there is no control queue, and nobody is promoted when the Active viewer leaves.
 *
 * WebSocket upgrades carrying an `Origin` whose host and port differ from the `Host` header are refused with 403, so
 * a web page from another origin cannot open `/state` or `/ui`.
 *
 * All network work runs on one listener thread; no call blocks on a socket. Thread-safe unless noted. An exception
 * escaping the listener thread stops serving: Stop() rethrows it, and PublishState, PublishUiFrame, UiWindowOpen,
 * SetModel and ClientCount throw std::runtime_error from then on.
 */
class WebViewerListener
{
public:
	/// Registry id of the `/ui` holder while it has a session; no other connection uses it.
	static constexpr ViewerConnectionId kUiHolderId = SessionTable::kFirstConnectionId - 1;
	/// A browser whose unsent messages would exceed this is closed with 1008 "too slow". Far above one `/ui` batch
	/// (a first batch with the font atlas is about 300 KB) and one state payload, which is all a reading browser has
	/// queued.
	static constexpr std::size_t kMaxQueuedBytesPerSocket = std::size_t{ 16 } << 20;

	/// The registry must outlive the listener.
	WebViewerListener(const WebViewerOptions &options, ViewerRegistry &registry);
	/// Stops the listener; terminates the process if its thread cannot be stopped.
	~WebViewerListener();
	WebViewerListener(const WebViewerListener &)            = delete;
	WebViewerListener &operator=(const WebViewerListener &) = delete;

	/// Does nothing when disabled. Otherwise checks the host MuJoCo version and the client files, binds and starts
	/// serving. Throws std::runtime_error on a MuJoCo version other than kWebClientVersion, missing or wrong client
	/// files, or a bind failure; std::logic_error when called twice.
	void Start();
	/// Closes every browser with 1001 and stops the listener thread. Idempotent. Throws std::runtime_error when the
	/// thread does not stop within a bounded time; a later call retries. After joining, rethrows the exception that
	/// stopped the listener thread, if any (once).
	void Stop();
	/// The bound port; 0 while not listening.
	int Port() const;

	/// Makes `bundle` the model served at `/model` and returns its zlib crc32, which stamps state payloads. Drops the
	/// latest state, which belongs to the previous model: browsers get nothing until the next PublishState.
	std::uint32_t SetModel(std::vector<std::byte> bundle);
	/// Latest-wins: each browser gets the newest payload its flow control allows. Never blocks; a no-op while no
	/// browser is connected.
	void PublishState(std::vector<std::byte> payload);

	/// The port must stay valid until DetachUiPort returns. Throws std::invalid_argument for null and
	/// std::logic_error when a port is already attached. Clears a stored port error.
	void AttachUiPort(mujoco::studio::WebUiPort *port);
	/// Returns only after any port call in progress ends; the listener makes no port call afterwards and closes the
	/// holder's `/ui` with 4001. Clears a stored port error.
	void DetachUiPort();
	/// True while a `/ui` holder has a session and its window is open. If a port call threw on the listener thread,
	/// the port is in an unknown state: the listener stops calling it, closes the holder with 1011, and this and
	/// PublishUiFrame rethrow that exception until the port is detached or another one is attached.
	bool UiWindowOpen() const;
	/// Sends `frame_batch` (one TakeMessages batch, in order) to the holder whose session produced it and closes the
	/// window. A batch from an earlier session, or with no holder, is discarded. Throws std::invalid_argument for an
	/// empty batch and std::logic_error while a batch is in flight (UiWindowOpen() was false). Rethrows a port error
	/// (see UiWindowOpen).
	void PublishUiFrame(std::vector<std::vector<std::byte>> frame_batch, std::uint64_t frame_index,
	                    std::uint64_t session_generation);

	/// The model file of the newest complete drop from the Active `/ui` holder, once; nullopt when none is waiting.
	/// Any thread.
	std::optional<std::string> TakeDroppedModel();

	/// The newest `/state` binary message (a ClientCameraMessage, unparsed) of the Active `/ui` holder's browser, once;
	/// nullopt when none is waiting. Messages of spectators and of a Passive holder are dropped on arrival. Any thread.
	std::optional<std::vector<std::byte>> TakeClientCamera();

	/// Serves `bytes` at `GET /download` as an attachment named `filename` (replacing any earlier offer) and returns
	/// the absolute URL the `/ui` holder's browser opens to save it (the stock client opens only absolute URLs, on
	/// the origin of the page it runs in). Throws std::invalid_argument for empty bytes or an empty filename and
	/// std::runtime_error while no `/ui` holder has a session.
	std::string OfferDownload(std::string filename, std::vector<std::byte> bytes);

	/// Browser sessions admitted on `/state`.
	int ClientCount() const;

private:
	struct Impl;
	std::unique_ptr<Impl> impl_;
};

} // namespace mujoco_nexus::studio::web
