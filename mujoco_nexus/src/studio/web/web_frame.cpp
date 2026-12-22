#include <mujoco_nexus/studio/web/web_frame.hpp>

#include <state_payload.h>
#include <studio/ux/interaction.h>
#include <studio/ux/viewer_ui_context.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <exception>
#include <mutex>
#include <semaphore>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

namespace mujoco_nexus::studio::web {

namespace {

struct ModelDeleter
{
	void operator()(mjModel *model) const { mj_deleteModel(model); }
};
using ModelPtr = std::unique_ptr<mjModel, ModelDeleter>;

// A browser that receives no state still needs its first state soon after it connects.
constexpr std::chrono::milliseconds kClientPoll{ 50 };

std::vector<std::uint8_t> DefaultRenderFlags()
{
	// The flags mjv_makeScene starts a scene with.
	std::vector<std::uint8_t> flags(mjNRNDFLAG);
	for (int i = 0; i < mjNRNDFLAG; ++i) {
		flags[i] = mjRNDSTRING[i][1][0] == '1' ? 1 : 0;
	}
	return flags;
}

} // namespace

void CaptureState(const mjModel &model, const mjData &data, WebStateSlot &slot)
{
	slot.spec = mjSTATE_INTEGRATION;
	slot.state.resize(static_cast<std::size_t>(mj_stateSize(&model, slot.spec)));
	mj_getState(&model, &data, slot.state.data(), slot.spec);
	slot.opt  = model.opt;
	slot.vis  = model.vis;
	slot.stat = model.stat;
}

ActiveViewState SnapshotActiveView(const mujoco::studio::ViewerUiContext &ctx)
{
	ActiveViewState view;
	view.vis_options = *ctx.vis_options;
	std::copy(ctx.render_flags, ctx.render_flags + mjNRNDFLAG, view.render_flags);
	view.perturb = *ctx.perturb;
	return view;
}

std::vector<std::byte> BuildStatePayload(const mjModel &model, const WebStateSlot &slot, std::uint32_t model_crc32,
                                         const ControllerView *controller, const ActiveViewState *active)
{
	if (slot.state.size() != static_cast<std::size_t>(mj_stateSize(&model, slot.spec))) {
		throw std::invalid_argument("BuildStatePayload: the state does not fit the model");
	}
	mjvCamera camera;
	mjv_defaultFreeCamera(&model, &camera);
	mjvPerturb perturb;
	mjvOption vis_options;
	std::vector<std::uint8_t> render_flags;
	if (active != nullptr) {
		perturb     = active->perturb;
		vis_options = active->vis_options;
		render_flags.assign(std::begin(active->render_flags), std::end(active->render_flags));
	} else {
		mjv_defaultPerturb(&perturb);
		mjv_defaultOption(&vis_options);
		// Studio starts with the collision geom group hidden.
		vis_options.geomgroup[2] = 0;
		render_flags             = DefaultRenderFlags();
	}
	// A spectator's view: its UI never has the focus, and the camera is the free camera the viewer tumbles.
	mujoco::studio::ViewerInputState viewer_input;
	viewer_input.camera_index = mujoco::studio::kTumbleCameraIdx;
	if (controller != nullptr) {
		camera                         = controller->camera;
		viewer_input.mouse_focus       = controller->mouse_focus ? 1 : 0;
		viewer_input.keyboard_focus    = controller->keyboard_focus ? 1 : 0;
		viewer_input.camera_index      = controller->camera_index;
		viewer_input.camera_generation = controller->camera_generation;
	}
	return mujoco::studio::SerializeStatePayload(model_crc32, slot.spec, slot.state.data(),
	                                             slot.state.size() * sizeof(mjtNum), camera, perturb, vis_options,
	                                             slot.opt, slot.vis, slot.stat, render_flags, nullptr, 0, viewer_input);
}

namespace {

std::array<double, 10> CameraFields(const mjvCamera &camera)
{
	return { static_cast<double>(camera.type),
		      static_cast<double>(camera.fixedcamid),
		      static_cast<double>(camera.trackbodyid),
		      static_cast<double>(camera.orthographic),
		      camera.lookat[0],
		      camera.lookat[1],
		      camera.lookat[2],
		      camera.distance,
		      camera.azimuth,
		      camera.elevation };
}

} // namespace

bool ClientCameraSync::Apply(mjvCamera &camera, const std::vector<std::byte> &message)
{
	// The host changed the camera: UpdateGeneration starts a new generation, which this browser camera cannot build on.
	if (synced_ && CameraFields(camera) != *synced_) {
		return false;
	}
	mujoco::studio::ClientCameraMessage sent;
	if (!mujoco::studio::ParseClientCameraMessage(message.data(), message.size(), &sent) ||
	    sent.generation != generation_) {
		return false;
	}
	// The browser never switches the camera mode: that is the host's, and it indexes cameras and bodies unchecked.
	if (sent.type != camera.type || sent.fixedcamid != camera.fixedcamid || sent.trackbodyid != camera.trackbodyid ||
	    sent.orthographic != camera.orthographic) {
		return false;
	}
	const double floats[] = {
		sent.lookat[0], sent.lookat[1], sent.lookat[2], sent.distance, sent.azimuth, sent.elevation
	};
	for (const double value : floats) {
		if (!std::isfinite(value)) {
			return false;
		}
	}
	std::copy(std::begin(sent.lookat), std::end(sent.lookat), camera.lookat);
	camera.distance  = sent.distance;
	camera.azimuth   = sent.azimuth;
	camera.elevation = sent.elevation;
	synced_          = CameraFields(camera);
	return true;
}

std::uint32_t ClientCameraSync::UpdateGeneration(const mjvCamera &camera)
{
	const auto fields = CameraFields(camera);
	if (synced_ && fields != *synced_) {
		++generation_;
	}
	synced_ = fields;
	return generation_;
}

PublishGate::PublishGate(std::chrono::microseconds min_interval) : min_interval_(min_interval)
{
	if (min_interval_.count() <= 0) {
		throw std::invalid_argument("PublishGate: the interval must be positive");
	}
}

bool PublishGate::ShouldPublish(Clock::time_point now)
{
	if (last_ && now - *last_ < min_interval_) {
		return false;
	}
	last_ = now;
	return true;
}

struct WebStatePublisher::Impl
{
	struct Slot
	{
		WebStateSlot state;
		std::uint64_t model_serial = 0;
	};
	struct PendingModel
	{
		std::uint64_t serial = 0;
		ModelPtr model;
	};
	static constexpr int kIndexMask = 3;
	static constexpr int kFresh     = 4;

	Impl(Sink sink, std::chrono::microseconds min_interval) : sink(std::move(sink)), gate(min_interval) {}

	void Wake()
	{
		// At most one release is outstanding: only the worker clears the flag, after it consumed the release.
		if (!wake_pending.exchange(true)) {
			wake.release();
		}
	}

	void Run();
	void Serve(ModelPtr &model, std::uint64_t &serial, std::uint32_t &crc);

	const Sink sink;

	// The LaunchStudio thread only.
	ClientCameraSync camera_sync;
	// The `/ui` holder's view, read by the worker for every payload.
	std::mutex view_mutex;
	std::optional<ControllerView> view;
	// The Active viewer's visualization as of the last UI frame; empty is the vacant defaults.
	std::optional<ActiveViewState> active;

	// Physics lock held.
	PublishGate gate;
	std::uint64_t model_serial = 0;
	bool has_model             = false;
	int back                   = 0;

	// Triple buffer: the physics side fills slots[back] and swaps it with `ready`; the worker swaps `front` with it.
	std::array<Slot, 3> slots;
	std::atomic<int> ready{ 1 };
	int front = 2;

	std::mutex model_mutex;
	std::optional<PendingModel> pending_model;

	std::atomic<int> clients{ 0 };
	std::atomic<bool> wake_pending{ false };
	std::binary_semaphore wake{ 0 };
	std::atomic<bool> stop{ false };
	std::atomic<bool> failed{ false };
	std::exception_ptr error;
	std::thread worker;
};

void WebStatePublisher::Impl::Run()
{
	ModelPtr model;
	std::uint64_t serial = 0;
	std::uint32_t crc    = 0;
	try {
		while (true) {
			if (wake.try_acquire_for(kClientPoll)) {
				wake_pending.store(false);
			}
			if (stop.load()) {
				return;
			}
			Serve(model, serial, crc);
		}
	} catch (...) {
		error = std::current_exception();
		clients.store(0);
		failed.store(true, std::memory_order_release);
	}
}

void WebStatePublisher::Impl::Serve(ModelPtr &model, std::uint64_t &serial, std::uint32_t &crc)
{
	clients.store(sink.client_count());

	std::optional<PendingModel> next;
	{
		const std::lock_guard<std::mutex> lock(model_mutex);
		next.swap(pending_model);
	}
	if (next) {
		serial = next->serial;
		model  = std::move(next->model);
		if (model) {
			std::vector<std::string> unreadable;
			auto bundle = mujoco::studio::SerializeModelBundle(model.get(), &unreadable);
			for (const auto &texture : unreadable) {
				std::fprintf(stderr, "[mujoco_ros web] WARN: browsers render a texture untextured: %s\n", texture.c_str());
			}
			crc = sink.set_model(std::move(bundle));
		}
	}

	if ((ready.load() & kFresh) == 0) {
		return;
	}
	front            = ready.exchange(front) & kIndexMask;
	const Slot &slot = slots[front];
	// A state captured before the model change it raced with is dropped; the next capture follows soon.
	if (model && slot.model_serial == serial) {
		std::optional<ControllerView> controller;
		std::optional<ActiveViewState> active_view;
		{
			const std::lock_guard<std::mutex> lock(view_mutex);
			controller  = view;
			active_view = active;
		}
		sink.publish_state(BuildStatePayload(*model, slot.state, crc, controller ? &*controller : nullptr,
		                                     active_view ? &*active_view : nullptr));
	}
}

WebStatePublisher::WebStatePublisher(Sink sink, std::chrono::microseconds min_interval)
{
	if (!sink.set_model || !sink.publish_state || !sink.client_count) {
		throw std::invalid_argument("WebStatePublisher: every sink function is required");
	}
	impl_         = std::make_unique<Impl>(std::move(sink), min_interval);
	impl_->worker = std::thread([impl = impl_.get()] { impl->Run(); });
}

WebStatePublisher::~WebStatePublisher()
{
	Stop();
}

void WebStatePublisher::OnModelLoaded(const mjModel *model)
{
	Impl &core = *impl_;
	ModelPtr copy(model != nullptr ? mj_copyModel(nullptr, model) : nullptr);
	core.has_model = model != nullptr;
	std::optional<Impl::PendingModel> replaced(Impl::PendingModel{ ++core.model_serial, std::move(copy) });
	{
		const std::lock_guard<std::mutex> lock(core.model_mutex);
		core.pending_model.swap(replaced);
	}
	core.Wake();
}

bool WebStatePublisher::Capture(const mjModel &model, const mjData &data, Clock::time_point now)
{
	Impl &core = *impl_;
	if (!core.has_model || core.clients.load(std::memory_order_relaxed) == 0 || !core.gate.ShouldPublish(now)) {
		return false;
	}
	Impl::Slot &slot = core.slots[core.back];
	CaptureState(model, data, slot.state);
	slot.model_serial = core.model_serial;
	core.back         = core.ready.exchange(core.back | Impl::kFresh) & Impl::kIndexMask;
	core.Wake();
	return true;
}

bool WebStatePublisher::AdoptClientCamera(mjvCamera &camera, const std::vector<std::byte> &message)
{
	return impl_->camera_sync.Apply(camera, message);
}

void WebStatePublisher::SetControllerView(const mjvCamera &camera, int camera_index, bool mouse_focus,
                                          bool keyboard_focus)
{
	Impl &core = *impl_;
	ControllerView next;
	next.camera            = camera;
	next.camera_index      = camera_index;
	next.mouse_focus       = mouse_focus;
	next.keyboard_focus    = keyboard_focus;
	next.camera_generation = core.camera_sync.UpdateGeneration(camera);
	const std::lock_guard<std::mutex> lock(core.view_mutex);
	core.view = next;
}

void WebStatePublisher::ClearControllerView()
{
	const std::lock_guard<std::mutex> lock(impl_->view_mutex);
	if (impl_->view) {
		impl_->view->mouse_focus    = false;
		impl_->view->keyboard_focus = false;
	}
}

void WebStatePublisher::SetActiveViewState(const ActiveViewState &view)
{
	const std::lock_guard<std::mutex> lock(impl_->view_mutex);
	impl_->active = view;
}

void WebStatePublisher::ClearActiveViewState()
{
	const std::lock_guard<std::mutex> lock(impl_->view_mutex);
	impl_->active.reset();
}

void WebStatePublisher::ThrowIfFailed() const
{
	if (impl_->failed.load(std::memory_order_acquire)) {
		std::rethrow_exception(impl_->error);
	}
}

void WebStatePublisher::Stop()
{
	Impl &core = *impl_;
	if (!core.worker.joinable()) {
		return;
	}
	core.stop.store(true);
	core.Wake();
	core.worker.join();
}

} // namespace mujoco_nexus::studio::web
