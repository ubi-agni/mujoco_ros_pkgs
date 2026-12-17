#include <mujoco_nexus/rendering/offscreen_host.hpp>

#include <algorithm>
#include <cmath>
#include <exception>
#include <stdexcept>

#include <mujoco_nexus/rendering/frame_capacity.hpp>

namespace mujoco_nexus::rendering {

namespace {

FrameStatus Stopped(FrameGeneration generation, const char *message)
{
	return FrameStatus{ FrameStatusCode::kStopped, 0, std::nullopt, generation, message };
}

} // namespace

OffscreenHost::OffscreenHost(std::unique_ptr<IRenderBackend> backend)
    : core_(std::move(backend)), turn_thread_(&OffscreenHost::TurnLoop, this)
{
}

OffscreenHost::~OffscreenHost()
{
	Shutdown();
}

FrameStatus OffscreenHost::BindModel(const mjModel &model, ModelGeneration generation)
{
	Quiesce();
	if (model.ncam == 0) {
		return FrameStatus::Ok();
	}

	std::vector<CameraDescriptor> descriptors;
	std::unordered_map<std::string, CameraId> cameras;
	int unnamed = 0;
	for (int index = 0; index < model.ncam; ++index) {
		CameraDescriptor camera;
		camera.id          = static_cast<CameraId>(index + 1);
		const char *name   = mj_id2name(&model, mjOBJ_CAMERA, index);
		camera.name        = name != nullptr ? std::string(name) : "unnamed_cam_" + std::to_string(unnamed++);
		camera.width       = model.vis.global.offwidth;
		camera.height      = model.vis.global.offheight;
		camera.planes      = PlaneMask::kAll;
		camera.metadata.id = camera.id;
		cameras.emplace(camera.name, camera.id);
		descriptors.push_back(std::move(camera));
	}

	std::size_t largest_plane_bytes = 0;
	std::size_t required_slots      = 0;
	std::size_t required_bytes      = 0;
	try {
		for (const auto &camera : descriptors) {
			largest_plane_bytes = std::max(largest_plane_bytes, LargestEnabledPlaneBytes(camera));
		}
		required_slots = ComputeFrameSlotCapacity(descriptors);
		required_bytes = ComputeFrameByteCapacity(descriptors);
	} catch (const std::exception &error) {
		return FrameStatus{ FrameStatusCode::kInvalidLayout, 0, std::nullopt, frame_generation_,
			                 std::string("offscreen cameras have an invalid layout: ") + error.what() };
	}
	const auto max_slots = core_.frames().max_slots();
	const auto max_bytes = core_.frames().max_bytes();
	if (required_slots > max_slots || required_bytes > max_bytes) {
		return FrameStatus{ FrameStatusCode::kGenerationCapacityExhausted, 0, std::nullopt, frame_generation_,
			                 "offscreen cameras need " + std::to_string(required_slots) + " frame slots and " +
			                     std::to_string(required_bytes) + " bytes; the budget is " + std::to_string(max_slots) +
			                     " slots and " + std::to_string(max_bytes) + " bytes" };
	}
	const auto warm_slots = ComputeWarmSlotCount(max_slots, max_bytes, largest_plane_bytes, required_slots);

	auto model_copy                  = CopyModel(model);
	const auto next_frame_generation = FrameGeneration(frame_generation_.value() + 1);
	const auto status =
	    core_.Reconfigure(generation, next_frame_generation,
	                      FrameLayout(model.vis.global.offwidth, model.vis.global.offheight, largest_plane_bytes),
	                      descriptors, warm_slots);
	if (!status.ok()) {
		return status;
	}
	pool_.Activate(*model_copy, generation);

	std::lock_guard<std::mutex> lock(mutex_);
	if (shutdown_) {
		return Stopped(next_frame_generation, "offscreen host is shut down");
	}
	model_            = std::move(model_copy);
	model_generation_ = generation;
	frame_generation_ = next_frame_generation;
	cameras_          = std::move(cameras);
	descriptors_      = std::move(descriptors);
	accepting_        = true;
	return FrameStatus::Ok();
}

FrameStatus OffscreenHost::SetCameraResolutions(const std::unordered_map<std::string, std::pair<int, int>> &resolutions)
{
	if (resolutions.empty()) {
		return FrameStatus::Ok();
	}

	std::vector<CameraDescriptor> descriptors;
	ModelGeneration model_generation;
	FrameGeneration frame_generation;
	{
		std::lock_guard<std::mutex> lock(mutex_);
		if (!model_) {
			throw std::logic_error("offscreen host has no bound model with cameras");
		}
		if (!consumers_.empty()) {
			throw std::logic_error("offscreen camera resolutions cannot change while consumers are open");
		}
		for (const auto &[name, size] : resolutions) {
			if (cameras_.find(name) == cameras_.end()) {
				throw std::invalid_argument("offscreen host has no camera '" + name + "'");
			}
			if (size.first <= 0 || size.second <= 0) {
				throw std::invalid_argument("offscreen camera '" + name + "' resolution must be positive");
			}
		}
		descriptors      = descriptors_;
		model_generation = model_generation_;
		frame_generation = frame_generation_;
	}

	for (auto &camera : descriptors) {
		const auto it = resolutions.find(camera.name);
		if (it == resolutions.end()) {
			continue;
		}
		camera.width  = it->second.first;
		camera.height = it->second.second;
	}

	std::size_t largest_plane_bytes = 0;
	std::size_t required_slots      = 0;
	std::size_t required_bytes      = 0;
	int layout_width                = 0;
	int layout_height               = 0;
	try {
		for (const auto &camera : descriptors) {
			largest_plane_bytes = std::max(largest_plane_bytes, LargestEnabledPlaneBytes(camera));
			layout_width        = std::max(layout_width, camera.width);
			layout_height       = std::max(layout_height, camera.height);
		}
		required_slots = ComputeFrameSlotCapacity(descriptors);
		required_bytes = ComputeFrameByteCapacity(descriptors);
	} catch (const std::exception &error) {
		return FrameStatus{ FrameStatusCode::kInvalidLayout, 0, std::nullopt, frame_generation,
			                 std::string("offscreen cameras have an invalid layout: ") + error.what() };
	}
	const auto max_slots = core_.frames().max_slots();
	const auto max_bytes = core_.frames().max_bytes();
	if (required_slots > max_slots || required_bytes > max_bytes) {
		return FrameStatus{ FrameStatusCode::kGenerationCapacityExhausted, 0, std::nullopt, frame_generation,
			                 "offscreen cameras need " + std::to_string(required_slots) + " frame slots and " +
			                     std::to_string(required_bytes) + " bytes; the budget is " + std::to_string(max_slots) +
			                     " slots and " + std::to_string(max_bytes) + " bytes" };
	}
	const auto warm_slots            = ComputeWarmSlotCount(max_slots, max_bytes, largest_plane_bytes, required_slots);
	const auto next_frame_generation = FrameGeneration(frame_generation.value() + 1);
	const auto status =
	    core_.Reconfigure(model_generation, next_frame_generation,
	                      FrameLayout(layout_width, layout_height, largest_plane_bytes), descriptors, warm_slots);
	if (!status.ok()) {
		return status;
	}

	std::lock_guard<std::mutex> lock(mutex_);
	if (shutdown_) {
		return Stopped(next_frame_generation, "offscreen host is shut down");
	}
	descriptors_      = std::move(descriptors);
	frame_generation_ = next_frame_generation;
	return FrameStatus::Ok();
}

void OffscreenHost::Quiesce()
{
	{
		std::lock_guard<std::mutex> lock(mutex_);
		accepting_ = false;
	}
	turn_idle_.notify_all();
	core_.StopAcceptingSnapshots();
	core_.RequestCancelRenderTurn();

	std::unique_lock<std::mutex> lock(mutex_);
	turn_idle_.wait(lock, [this] { return !in_flight_; });
	for (const auto consumer : consumers_) {
		core_.UnregisterConsumer(ConsumerId(consumer));
	}
	consumers_.clear();
	consumer_options_.clear();
	consumer_cameras_.clear();
	cameras_.clear();
	descriptors_.clear();
	model_.reset();
	last_turn_status_ = FrameStatus::Ok();
	pool_.Deactivate();
}

OffscreenHost::Consumer OffscreenHost::OpenCamera(const std::string &camera_name, std::chrono::nanoseconds cadence,
                                                  PlaneMask planes)
{
	if (planes == PlaneMask::kNone || (planes & PlaneMask::kAll) != planes) {
		throw std::invalid_argument("offscreen consumer planes must be a non-empty subset of RGB, depth, segmentation");
	}
	std::lock_guard<std::mutex> lock(mutex_);
	if (!model_) {
		throw std::logic_error("offscreen host has no bound model with cameras");
	}
	const auto camera = cameras_.find(camera_name);
	if (camera == cameras_.end()) {
		throw std::invalid_argument("offscreen host has no camera '" + camera_name + "'");
	}
	// ponytail: one option set per camera. The camera keeps one latest frame, so mixed options would serve wrong
	// pixels; upgrade to per-consumer frame retention before allowing more.
	for (const auto other : consumers_) {
		if (consumer_cameras_.at(other) == camera->second &&
		    !SameVisualOptions(EffectiveOptionsLocked(other), DefaultCameraVisualOptions())) {
			throw std::logic_error("camera '" + camera_name +
			                       "' already renders with custom visual options; a consumer with different options "
			                       "cannot share it");
		}
	}
	const auto id = core_.RegisterCadencedConsumer(camera_name, cadence, camera->second);
	core_.SetConsumerPlanes(id, planes);
	consumers_.insert(id.value());
	consumer_cameras_.emplace(id.value(), camera->second);
	return Consumer{ camera->second, id };
}

void OffscreenHost::CloseCamera(const Consumer &consumer)
{
	std::lock_guard<std::mutex> lock(mutex_);
	if (consumers_.erase(consumer.id.value()) != 0) {
		consumer_options_.erase(consumer.id.value());
		consumer_cameras_.erase(consumer.id.value());
		core_.UnregisterConsumer(consumer.id);
	}
}

void OffscreenHost::SetVisualOptions(const Consumer &consumer, const mjvOption &options)
{
	std::lock_guard<std::mutex> lock(mutex_);
	if (consumers_.count(consumer.id.value()) == 0) {
		throw std::logic_error("offscreen consumer is closed or belongs to a previous model");
	}
	// ponytail: one option set per camera (see OpenCamera).
	for (const auto other : consumers_) {
		if (other != consumer.id.value() && consumer_cameras_.at(other) == consumer.camera &&
		    !SameVisualOptions(EffectiveOptionsLocked(other), options)) {
			throw std::logic_error("another consumer of this camera renders with different visual options; a camera "
			                       "serves one option set");
		}
	}
	core_.SetConsumerVisualOptions(consumer.id, options);
	consumer_options_.insert_or_assign(consumer.id.value(), options);
}

mjvOption OffscreenHost::EffectiveOptionsLocked(std::uint64_t consumer) const
{
	const auto it = consumer_options_.find(consumer);
	return it != consumer_options_.end() ? it->second : DefaultCameraVisualOptions();
}

mjvOption OffscreenHost::VisualOptions(const Consumer &consumer) const
{
	std::lock_guard<std::mutex> lock(mutex_);
	if (consumers_.count(consumer.id.value()) == 0) {
		throw std::logic_error("offscreen consumer is closed or belongs to a previous model");
	}
	return EffectiveOptionsLocked(consumer.id.value());
}

std::optional<FrameLease> OffscreenHost::AcquireLatest(const Consumer &consumer, PlaneKind plane) const
{
	std::lock_guard<std::mutex> lock(mutex_);
	if (consumers_.count(consumer.id.value()) == 0) {
		throw std::logic_error("offscreen consumer is closed or belongs to a previous model");
	}
	return core_.AcquireLatest(consumer.camera, plane);
}

std::vector<RenderPlan> OffscreenHost::DuePlansLocked(std::chrono::nanoseconds simulation_time) const
{
	std::vector<RenderPlan> plans;
	if (consumers_.empty()) {
		return plans;
	}
	for (const auto &[name, camera] : cameras_) {
		(void)name;
		for (auto &plan : core_.EvaluateDemandPerVisualOptions(simulation_time, camera)) {
			plans.push_back(std::move(plan));
		}
	}
	return plans;
}

FrameStatus OffscreenHost::Submit(const mjData &data)
{
	const auto simulation_time = std::chrono::nanoseconds(std::llround(data.time * 1e9));
	std::unique_lock<std::mutex> lock(mutex_);
	// Turns fail on the turn thread; physics is the only caller that can report them.
	if (!accepting_) {
		return last_turn_status_;
	}
	auto plans = DuePlansLocked(simulation_time);
	if (plans.empty()) {
		return last_turn_status_;
	}
	if (in_flight_) {
		turn_idle_.wait(lock, [this] { return !in_flight_ || !accepting_; });
		if (!accepting_) {
			return last_turn_status_.ok() ?
			           Stopped(frame_generation_, "offscreen submit interrupted by reload or shutdown") :
			           last_turn_status_;
		}
		// The finished turn delivered to its consumers, which can change what is due now.
		plans = DuePlansLocked(simulation_time);
		if (plans.empty()) {
			return last_turn_status_;
		}
	}

	const auto pooled = pool_.Acquire(*model_, data, model_generation_);
	if (!pooled.ok()) {
		const auto code = pooled.code == SnapshotPool::AcquireCode::kExhausted ? FrameStatusCode::kSnapshotPoolExhausted :
		                                                                         FrameStatusCode::kFrameUnavailable;
		return FrameStatus{ code, 0, std::nullopt, frame_generation_, pooled.message };
	}
	auto snapshot                = std::make_shared<RenderSnapshot>();
	snapshot->model_generation   = model_generation_;
	snapshot->simulation_time_ns = simulation_time.count();
	snapshot->model              = model_;
	snapshot->data               = pooled.data;
	turn_                        = Turn{ std::move(snapshot), std::move(plans) };
	in_flight_                   = true;
	auto previous_turn           = last_turn_status_;
	lock.unlock();
	turn_ready_.notify_one();
	return previous_turn;
}

void OffscreenHost::Shutdown()
{
	std::call_once(shutdown_once_, [this] {
		{
			std::lock_guard<std::mutex> lock(mutex_);
			shutdown_  = true;
			accepting_ = false;
		}
		turn_idle_.notify_all();
		turn_ready_.notify_all();
		// Stops a backend blocked in Render() so the in-flight turn, and with it the turn thread, ends.
		core_.Shutdown();
		if (turn_thread_.joinable()) {
			turn_thread_.join();
		}
		pool_.Deactivate();
	});
}

void OffscreenHost::TurnLoop()
{
	std::unique_lock<std::mutex> lock(mutex_);
	for (;;) {
		turn_ready_.wait(lock, [this] { return shutdown_ || turn_.has_value(); });
		if (!turn_.has_value()) {
			return;
		}
		auto turn = std::move(*turn_);
		turn_.reset();
		lock.unlock();

		auto status = FrameStatus::Ok();
		try {
			for (const auto &plan : turn.plans) {
				status = core_.SubmitSnapshot(turn.snapshot, plan);
				if (status.ok()) {
					status = core_.FinishOrCancelRenderTurn();
				}
				// A cancelled turn has no capture, so its consumers stay due.
				if (!status.ok() || core_.LastTurnCaptureId() == 0) {
					break;
				}
				for (const auto consumer : plan.consumers) {
					core_.MarkDelivered(plan, consumer);
				}
			}
		} catch (const std::exception &error) {
			status = FrameStatus{ FrameStatusCode::kTerminalError, 0, std::nullopt, FrameGeneration(0), error.what() };
		}
		// Release the snapshot slot before physics may acquire the next one.
		turn.snapshot.reset();

		lock.lock();
		last_turn_status_ = status;
		in_flight_        = false;
		// RenderCore rejects every later turn after these; stop copying state for them.
		if (IsContextIntegrityFailure(status)) {
			accepting_ = false;
		}
		turn_idle_.notify_all();
	}
}

} // namespace mujoco_nexus::rendering
