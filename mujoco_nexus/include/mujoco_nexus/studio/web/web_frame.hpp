#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <vector>

#include <mujoco/mujoco.h>

#include <mujoco_nexus/studio/web/session_table.hpp>

namespace mujoco::studio {
struct ViewerUiContext;
}

namespace mujoco_nexus::studio::web {

/// The live simulation state one browser state payload is built from.
struct WebStateSlot
{
	/// mj_getState values for `spec`.
	std::vector<mjtNum> state;
	int spec = mjSTATE_INTEGRATION;
	/// The live, runtime-mutable model parts, which the payload re-sends because the browser's model is the bundle.
	mjOption opt{};
	mjVisual vis{};
	mjStatistic stat{};
};

/// Physics lock held. One mj_getState into `slot`; allocates only when the state size changes (first call or another
/// model).
void CaptureState(const mjModel &model, const mjData &data, WebStateSlot &slot);

/// The `/ui` holder's camera and input mapping, which the controlling browser needs to move the camera as the host
/// would.
struct ControllerView
{
	mjvCamera camera{};
	/// Numbered as in studio/ux/interaction.h (tumble, free, tracking, then the model's cameras).
	int camera_index    = 0;
	bool mouse_focus    = false;
	bool keyboard_focus = false;
	/// Changes whenever the host moves the camera itself; the browser adopts the streamed camera only then.
	std::uint32_t camera_generation = 0;
};

/// The Active viewer's visualization options, scene render flags and perturb, which browsers render with so they see
/// what the Active viewer sees.
struct ActiveViewState
{
	mjvOption vis_options;
	mjtByte render_flags[mjNRNDFLAG];
	mjvPerturb perturb;
};

/// Copies the visualization options, render flags and perturb `ctx` draws with. Call on the thread that owns `ctx`.
ActiveViewState SnapshotActiveView(const mujoco::studio::ViewerUiContext &ctx);

/**
 * Serializes `slot` as a browser state payload stamped with `model_crc32`. `model` is the model the browser fetched
 * (the bundle's); the render block carries the slot's live opt, vis and stat, and a camera: the controller's when
 * `controller` is set, else a free camera framed on the model statistics that a spectator's browser keeps moving
 * itself. Visualization options, scene render flags and perturb are `active`'s; with no Active viewer (`active` null)
 * they are the library defaults with geom group 2 hidden, as Studio starts. Throws std::invalid_argument when the
 * slot's state does not fit `model`.
 */
std::vector<std::byte> BuildStatePayload(const mjModel &model, const WebStateSlot &slot, std::uint32_t model_crc32,
                                         const ControllerView *controller = nullptr,
                                         const ActiveViewState *active    = nullptr);

/**
 * Hands the camera between the controlling browser and the host with the stock client's rules: the browser moves the
 * camera within the mode the host streamed and sends it back tagged with the generation it builds on; the host
 * starts a new generation whenever it changes the camera itself, so a browser camera that predates that change is
 * dropped instead of undoing it. Not thread-safe.
 */
class ClientCameraSync
{
public:
	/// Adopts `message`, a ClientCameraMessage from the browser (lookat, distance, azimuth and elevation only), unless
	/// it is malformed, non-finite, built on another generation, in another camera mode, or the host changed the
	/// camera since it last streamed it. Returns whether `camera` was updated.
	bool Apply(mjvCamera &camera, const std::vector<std::byte> &message);
	/// The generation to stream with `camera`; starts a new one if the host changed it since the last call or Apply.
	std::uint32_t UpdateGeneration(const mjvCamera &camera);

private:
	std::uint32_t generation_ = 0;
	std::optional<std::array<double, 10>> synced_;
};

/// Default spacing of state payloads: 60 Hz.
inline constexpr std::chrono::microseconds kStatePublishInterval{ 16666 };

/// Lets at most one publish through per `min_interval`; the first one always passes.
class PublishGate
{
public:
	/// Throws std::invalid_argument if `min_interval` is not positive.
	explicit PublishGate(std::chrono::microseconds min_interval = kStatePublishInterval);
	bool ShouldPublish(Clock::time_point now);

private:
	std::chrono::microseconds min_interval_;
	std::optional<Clock::time_point> last_;
};

/**
 * @brief Carries model bundles and state payloads from Studio's hooks to the web viewer listener.
 *
 * The hooks only copy: OnModelLoaded copies the model, Capture copies the state into a triple buffer. Serializing,
 * SetModel and PublishState run on the publisher's own worker thread, so the physics thread never waits on it.
 * A state is published only stamped with the crc32 of its own model's bundle. Capture does nothing while no browser
 * is connected (the worker refreshes the count at least every 50 ms) and lets at most one state per interval through.
 *
 * An exception on the worker (from the sink, serializing or building a payload) stops publishing; ThrowIfFailed then
 * rethrows it.
 */
class WebStatePublisher
{
public:
	/// Called on the worker thread only.
	struct Sink
	{
		/// Makes the bundle the served model and returns the crc32 that stamps state payloads.
		std::function<std::uint32_t(std::vector<std::byte>)> set_model;
		std::function<void(std::vector<std::byte>)> publish_state;
		/// Browsers receiving state.
		std::function<int()> client_count;
	};

	/// Starts the worker. Throws std::invalid_argument when a sink function is missing.
	explicit WebStatePublisher(Sink sink, std::chrono::microseconds min_interval = kStatePublishInterval);
	/// Stops the worker.
	~WebStatePublisher();
	WebStatePublisher(const WebStatePublisher &)            = delete;
	WebStatePublisher &operator=(const WebStatePublisher &) = delete;

	/// Physics lock held: a new model or a recompile (null: no model, nothing is published until the next one).
	void OnModelLoaded(const mjModel *model);
	/// Physics lock held. Captures the live state for the worker unless no browser is connected or the interval since
	/// the last capture has not passed. Returns whether it captured. Allocates only while one of the three buffer slots
	/// is smaller than the state, so at most once per slot for each larger model.
	bool Capture(const mjModel &model, const mjData &data, Clock::time_point now);

	/// The LaunchStudio thread, before the `/ui` holder's frame: adopts the camera its browser sent (see
	/// ClientCameraSync::Apply). Returns whether `camera`, the holder's own, was updated.
	bool AdoptClientCamera(mjvCamera &camera, const std::vector<std::byte> &message);
	/// The LaunchStudio thread, after the holder's frame: streams `camera` and the holder's input mapping to every
	/// browser from the next state on. Starts a new camera generation when the host changed the camera since the last
	/// call.
	void SetControllerView(const mjvCamera &camera, int camera_index, bool mouse_focus, bool keyboard_focus);
	/// The LaunchStudio thread, once per UI frame (never the physics thread): every state from now on carries `view`,
	/// the Active viewer's visualization, until the next call.
	void SetActiveViewState(const ActiveViewState &view);
	/// The LaunchStudio thread: no viewer holds Active, so states carry the vacant defaults (geom group 2 hidden).
	void ClearActiveViewState();
	/// No holder drew a frame: the last camera and generation stay in the states (no browser jumps), but no browser has
	/// the focus to move it. Any thread.
	void ClearControllerView();
	/// Rethrows the exception that stopped the worker, if any.
	void ThrowIfFailed() const;
	/// Joins the worker; idempotent. Captures after this are never published.
	void Stop();

private:
	struct Impl;
	std::unique_ptr<Impl> impl_;
};

} // namespace mujoco_nexus::studio::web
