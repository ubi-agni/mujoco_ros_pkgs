// Changed by us (David P. Leins): byte-level port that draws Studio's UI in a headless Dear ImGui context for one
// web viewer and encodes it in the Studio UI wire format.

#ifndef MUJOCO_STUDIO_WEB_WEB_UI_PORT_H_
#define MUJOCO_STUDIO_WEB_WEB_UI_PORT_H_

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <span>
#include <string>
#include <vector>

namespace mujoco::studio {

// The same types as the wire codec's netui::Bytes and netui::BytesView.
using Bytes     = std::vector<std::byte>;
using BytesView = std::span<const std::byte>;

// Studio UI wire messages taken in one TakeMessages() call. Batches are deltas against the previously taken draw
// frame, so the receiver must get every batch, in order.
struct UiFrameBatch
{
	// Texture and clipboard messages followed by one draw frame, or empty when no new frame is ready.
	std::vector<Bytes> messages;
	// Index of the batch's draw frame; with no messages, the index of the last frame taken (0 before the first).
	std::uint64_t frame_index = 0;
	// Generation of the session that produced the batch.
	std::uint64_t session_generation = 0;
};

// Owns a headless Dear ImGui and ImPlot context, never shared with the native window's, and the Studio UI wire
// session of the one browser that receives this UI. Dear ImGui stays private to libmujoco_studio; only bytes cross
// this interface.
//
// Threading: StartSession(), EndSession() and PushInput() may be called from any thread. DriveFrame()
// and TakeMessages() run on the LaunchStudio thread only.
//
// Lifetime: create after the native window and the App exist and destroy before the App, on the LaunchStudio
// thread. Construction and destruction leave the caller's current Dear ImGui and ImPlot contexts current.
class WebUiPort
{
public:
	// Throws std::runtime_error when the Studio fonts cannot be loaded.
	WebUiPort();
	~WebUiPort();

	WebUiPort(const WebUiPort &)            = delete;
	WebUiPort &operator=(const WebUiPort &) = delete;

	// Starts a session from the browser's Hello message, replacing any active one; frames and input of the previous
	// session are dropped. On success fills `reply` with the Hello to send back and `session_generation` with the
	// new session's generation. On failure fills `error` and leaves the previous session untouched. All pointers
	// must be non-null.
	bool StartSession(BytesView hello, Bytes *reply, std::uint64_t *session_generation, std::string *error);

	// Ends the active session. A frame being drawn meanwhile is discarded.
	void EndSession();

	// Generation of the most recently started session; 0 before the first. A frame during which a session starts is
	// discarded, so read inside DriveFrame()'s `build_ui` it names the session any captured frame belongs to.
	std::uint64_t SessionGeneration() const;

	// Queues one browser Input message for the next frame. Returns false, applying nothing, when the message is
	// malformed or no session is active.
	bool PushInput(BytesView message);

	// Returns the messages captured since the last call, stamped with the producing session's generation.
	UiFrameBatch TakeMessages();

	// Draws one frame in the headless context: applies queued input, calls `build_ui` with the headless contexts
	// current and captures the result. Does nothing while no session is active or before its browser's first input.
	// The caller's contexts are current again on return. An exception from `build_ui` discards the frame and
	// propagates.
	void DriveFrame(const std::function<void()> &build_ui);

private:
	struct Impl;
	std::unique_ptr<Impl> impl_;
};

} // namespace mujoco::studio

#endif // MUJOCO_STUDIO_WEB_WEB_UI_PORT_H_
