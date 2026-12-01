#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <vector>

#include <mujoco/mujoco.h>

#include <mujoco_ros/studio/web/session_table.hpp>

namespace mujoco_ros::studio::web {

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

/**
 * Serializes `slot` as a browser state payload stamped with `model_crc32`. `model` is the model the browser fetched
 * (the bundle's); the render block carries the slot's live opt, vis and stat, a free camera framed on the model
 * statistics, and the library default perturb, visualization options and scene render flags. Throws
 * std::invalid_argument when the slot's state does not fit `model`.
 */
std::vector<std::byte> BuildStatePayload(const mjModel &model, const WebStateSlot &slot, std::uint32_t model_crc32);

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
	/// Rethrows the exception that stopped the worker, if any.
	void ThrowIfFailed() const;
	/// Joins the worker; idempotent. Captures after this are never published.
	void Stop();

private:
	struct Impl;
	std::unique_ptr<Impl> impl_;
};

} // namespace mujoco_ros::studio::web
