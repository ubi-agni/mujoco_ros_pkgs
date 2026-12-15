#pragma once

#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <mujoco/mujoco.h>

#include <mujoco_nexus/generation.hpp>
#include <mujoco_nexus/rendering/render_core.hpp>
#include <mujoco_nexus/rendering/render_snapshot.hpp>

namespace mujoco_nexus::rendering {

/**
 * Host-owned offscreen rendering for a simulation whose physics thread belongs to someone else (MuJoCo Studio).
 *
 * The host owns RenderCore, its Frame Boundary, the SnapshotPool, and the camera registry of the bound model.
 * The physics thread calls Submit after each step:
 *   - Without a due consumer nothing is copied or rendered.
 *   - Otherwise the step's mjData is copied into a SnapshotPool slot and rendered on the host's turn thread while
 *     physics continues. The renderer never reads the live mjData.
 *   - At most one render turn is in flight. A Submit that finds the previous turn still running blocks the physics
 *     thread until that turn finishes, then submits its own capture. It never drops it and never queues a second turn.
 * Quiesce (reload) and Shutdown wake a blocked Submit, which then returns kStopped without a capture.
 *
 * Consumers are bound to one model: BindModel and Quiesce close all of them.
 */
class OffscreenHost
{
public:
	struct Consumer
	{
		CameraId camera = 0;
		ConsumerId id;
	};

	explicit OffscreenHost(std::unique_ptr<IRenderBackend> backend);
	~OffscreenHost();

	OffscreenHost(const OffscreenHost &)            = delete;
	OffscreenHost &operator=(const OffscreenHost &) = delete;

	/// Physics thread, after a model load. Quiesces the previous model, then registers one camera per model camera
	/// (offwidth x offheight, all planes). Call SetCameraResolutions afterward for per-camera sizes. The host renders
	/// from its own copy of the model.
	FrameStatus BindModel(const mjModel &model, ModelGeneration generation);
	/// Updates named cameras to `width` x `height` and resizes the frame layout to the max over all cameras.
	/// Unlisted cameras keep their current size. Call with no open consumers (e.g. right after BindModel / Load).
	/// Throws std::invalid_argument for an unknown name or non-positive size; std::logic_error with open consumers.
	FrameStatus SetCameraResolutions(const std::unordered_map<std::string, std::pair<int, int>> &resolutions);
	/// Cancels the in-flight turn, waits for it to end, closes all consumers and unbinds the model.
	void Quiesce();

	/// Throws std::invalid_argument for an unknown camera name and std::logic_error without a bound model.
	Consumer OpenCamera(const std::string &camera_name, std::chrono::nanoseconds cadence, PlaneMask planes);
	void CloseCamera(const Consumer &consumer);
	/// Applies to this consumer's renders only. Throws std::logic_error for a closed consumer, and when another open
	/// consumer of the same camera would then see different options: a camera retains one latest frame, so mixed
	/// options would hand one consumer the other's pixels.
	void SetVisualOptions(const Consumer &consumer, const mjvOption &options);
	/// Options this consumer renders with: its own, else the camera's. Throws std::logic_error for a closed consumer.
	mjvOption VisualOptions(const Consumer &consumer) const;
	/// Throws std::logic_error for a consumer closed by CloseCamera, BindModel or Quiesce.
	std::optional<FrameLease> AcquireLatest(const Consumer &consumer, PlaneKind plane) const;

	/// Physics thread, after each step. Returns a non-ok status when this capture cannot be submitted, otherwise the
	/// outcome of the last completed render turn. After a context-integrity failure the host stops submitting and
	/// keeps returning that failure until Quiesce or BindModel.
	FrameStatus Submit(const mjData &data);

	/// Any thread. Wakes a blocked Submit, stops the render backend and joins the turn thread.
	void Shutdown();

private:
	struct Turn
	{
		std::shared_ptr<const RenderSnapshot> snapshot;
		std::vector<RenderPlan> plans;
	};

	mjvOption EffectiveOptionsLocked(std::uint64_t consumer) const;
	std::vector<RenderPlan> DuePlansLocked(std::chrono::nanoseconds simulation_time) const;
	void TurnLoop();

	RenderCore core_;
	SnapshotPool pool_;

	mutable std::mutex mutex_;
	std::condition_variable turn_ready_;
	std::condition_variable turn_idle_;
	std::shared_ptr<const mjModel> model_;
	ModelGeneration model_generation_;
	FrameGeneration frame_generation_;
	std::unordered_map<std::string, CameraId> cameras_;
	std::vector<CameraDescriptor> descriptors_;
	std::unordered_set<std::uint64_t> consumers_;
	std::unordered_map<std::uint64_t, mjvOption> consumer_options_;
	std::unordered_map<std::uint64_t, CameraId> consumer_cameras_;
	std::optional<Turn> turn_;
	bool in_flight_ = false;
	bool accepting_ = false;
	bool shutdown_  = false;
	FrameStatus last_turn_status_;
	std::once_flag shutdown_once_;
	std::thread turn_thread_;
};

} // namespace mujoco_nexus::rendering
