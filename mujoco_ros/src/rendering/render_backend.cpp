#include <mujoco_ros/rendering/render_backend_interface.hpp>

#include <atomic>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <span>
#include <string>

#include <mujoco/mjrfilament.h>
#include <mujoco/mujoco.h>
#include <render/filament/support/mjrf_ptr.h>
#include <studio/io/resources.h>
#include <studio/render/model_scene.h>

namespace mujoco_ros::rendering {
namespace {

RenderStatus FromFrameStatus(const FrameStatus &status)
{
	const auto code =
	    status.code == FrameStatusCode::kStaleGeneration             ? RenderStatusCode::kStaleModelGeneration :
	    status.code == FrameStatusCode::kFrameSlotsExhausted         ? RenderStatusCode::kFrameSlotsExhausted :
	    status.code == FrameStatusCode::kGenerationCapacityExhausted ? RenderStatusCode::kGenerationCapacityExhausted :
	    status.code == FrameStatusCode::kBackendUnavailable          ? RenderStatusCode::kBackendUnavailable :
	                                                                   RenderStatusCode::kFrameUnavailable;
	return RenderStatus::Failure(code, status.message);
}

// Model decor plus plugin geometry per frame; matches the capacity of the classic offscreen scene.
constexpr int kMaxDecorGeometry = 20000;

// Offscreen cameras render through a Filament context owned by this backend. It shares nothing with the
// Studio UI context. mjrf renders and reads back synchronously, one read request per render.
class MjrfRenderBackend final : public IRenderBackend
{
public:
	~MjrfRenderBackend() override { ShutdownOnRenderThread(); }

	RenderStatus Initialize(const mjModel & /*unused*/, const RenderConfiguration &configuration) override
	{
		if (initialized_) {
			return RenderStatus::Failure(RenderStatusCode::kBackendFailure, "backend initialized twice");
		}
		stop_requested_ = false;
		if (context_ == nullptr) {
			// Without an X display Filament aborts the process; report it as a failure instead.
			const char *display = std::getenv("DISPLAY");
			if (display == nullptr || display[0] == '\0') {
				return RenderStatus::Failure(RenderStatusCode::kBackendUnavailable,
				                             "offscreen rendering needs an X display (DISPLAY is not set)");
			}
			mujoco::studio::RegisterProviders();
			mjrfContextConfig context_config;
			mjrf_defaultContextConfig(&context_config);
			context_config.native_window = nullptr;
			// The default API resolves to Vulkan, which aborts where no Vulkan instance can be created.
			context_config.graphics_api = mjGRAPHICS_API_OPENGL;
			context_                    = mujoco::CreateContext(context_config);
			if (context_ == nullptr) {
				return RenderStatus::Failure(RenderStatusCode::kBackendFailure, "mjrf context creation failed");
			}
			mjrfRenderTargetConfig target_config;
			mjrf_defaultRenderTargetConfig(&target_config);
			target_config.width        = configuration.frame_layout.width;
			target_config.height       = configuration.frame_layout.height;
			target_config.color_format = mjPIXEL_FORMAT_RGB8;
			target_config.depth_format = mjPIXEL_FORMAT_DEPTH32F;
			target_                    = mujoco::CreateRenderTarget(context_.get(), target_config);
			if (target_ == nullptr) {
				context_.reset();
				return RenderStatus::Failure(RenderStatusCode::kBackendFailure, "mjrf render target creation failed");
			}
			target_width_  = target_config.width;
			target_height_ = target_config.height;
		}
		initialized_ = true;
		return RenderStatus::Ok();
	}

	RenderStatus Resize(const RenderConfiguration &configuration) override
	{
		if (!initialized_) {
			return RenderStatus::Failure(RenderStatusCode::kNotInitialized, "backend is not initialized");
		}
		ResizeTarget(configuration.frame_layout.width, configuration.frame_layout.height);
		return RenderStatus::Ok();
	}

	RenderStatus Render(const RenderSnapshot &snapshot, const CameraDescriptor &camera, PlaneMask planes,
	                    FrameBoundary &boundary) override
	{
		if (!initialized_) {
			return RenderStatus::Failure(RenderStatusCode::kNotInitialized, "backend is not initialized");
		}
		if (stop_requested_) {
			return RenderStatus::Failure(RenderStatusCode::kStopped, "render backend stop requested");
		}
		if (!snapshot.valid()) {
			return RenderStatus::Failure(RenderStatusCode::kFrameUnavailable, "render snapshot is incomplete");
		}
		const bool want_rgb = HasPlane(planes, PlaneKind::kRgb);
		RenderStatus result = RenderStatus::Ok();
		if (HasPlane(planes, PlaneKind::kDepth) || HasPlane(planes, PlaneKind::kSegmentation)) {
			result = RenderStatus::Failure(RenderStatusCode::kFrameUnavailable,
			                               "mjrf backend does not produce depth or segmentation planes");
		}
		if (!want_rgb) {
			return result;
		}
		const auto rgb = RenderRgb(snapshot, camera, boundary);
		return rgb.ok() ? result : rgb;
	}

	void ShutdownOnRenderThread() override
	{
		DropScene();
		target_.reset();
		context_.reset();
		initialized_ = false;
	}

	// Keeps the Filament context across a model reload; only the model's scene is rebuilt.
	void PrepareReinitializeOnRenderThread() override
	{
		DropScene();
		initialized_ = false;
	}

	void RequestStop() override { stop_requested_ = true; }

private:
	void DropScene()
	{
		model_scene_.reset();
		scene_.reset();
		scene_model_.reset();
	}

	void ResizeTarget(int width, int height)
	{
		if (width != target_width_ || height != target_height_) {
			mjrf_resizeRenderTarget(target_.get(), width, height);
			target_width_  = width;
			target_height_ = height;
		}
	}

	// The scene keeps a pointer to the snapshot model, so it is rebuilt whenever that model changes.
	void BindScene(const std::shared_ptr<const mjModel> &model)
	{
		if (scene_model_ == model) {
			return;
		}
		DropScene();
		mjrfSceneParams scene_params;
		mjrf_defaultSceneParams(&scene_params);
		scene_       = mujoco::CreateScene(context_.get(), scene_params);
		model_scene_ = std::make_unique<mujoco::studio::ModelScene>(context_.get(), scene_.get(), model.get(), nullptr,
		                                                            kMaxDecorGeometry);
		scene_model_ = model;
	}

	RenderStatus RenderRgb(const RenderSnapshot &snapshot, const CameraDescriptor &camera, FrameBoundary &boundary)
	{
		const auto layout = camera.layout(PlaneKind::kRgb);
		auto writer       = boundary.TryAcquireWriter(boundary.generation(), PlaneKind::kRgb, layout);
		if (!writer.status().ok()) {
			return FromFrameStatus(writer.status());
		}
		const mjModel &model = *snapshot.model;
		if (camera.id == 0 || static_cast<int>(camera.id) > model.ncam) {
			return RenderStatus::Failure(RenderStatusCode::kFrameUnavailable,
			                             "camera id " + std::to_string(camera.id) + " is not in the model");
		}
		if (writer.bytes().size() != layout.byte_length) {
			return RenderStatus::Failure(RenderStatusCode::kFrameUnavailable, "frame slot does not match plane layout");
		}

		BindScene(snapshot.model);
		ResizeTarget(camera.width, camera.height);
		const mjrRect viewport{ 0, 0, camera.width, camera.height };
		mjvCamera view_camera;
		mjv_defaultCamera(&view_camera);
		view_camera.type       = mjCAMERA_FIXED;
		view_camera.fixedcamid = static_cast<int>(camera.id) - 1;
		mjvPerturb perturb;
		mjv_defaultPerturb(&perturb);
		const auto *plugin_geometry = snapshot.plugin_geometry.get();
		const std::span<const mjvGeom> extra_geometry =
		    plugin_geometry != nullptr ? std::span<const mjvGeom>(*plugin_geometry) : std::span<const mjvGeom>();
		const int dropped_geometry = model_scene_->Sync(&model, snapshot.data.get(), viewport, &camera.visual_options,
		                                                &perturb, &view_camera, extra_geometry);
		if (dropped_geometry > 0) {
			return RenderStatus::Failure(
			    RenderStatusCode::kFrameUnavailable,
			    "plugin geometry capacity exhausted (plugin_geometry=" + std::to_string(extra_geometry.size()) +
			        ", dropped=" + std::to_string(dropped_geometry) + ")");
		}

		mjrfRenderRequest request;
		mjrf_defaultRenderRequest(&request);
		request.scene               = scene_.get();
		request.camera              = mjv_camera2GLCamera(&model, snapshot.data.get(), &view_camera);
		request.viewport            = viewport;
		request.target              = target_.get();
		request.draw_mode           = mjDRAW_MODE_DEFAULT;
		request.headlight           = model.vis.headlight.active;
		request.headlight_color[0]  = model.vis.headlight.diffuse[0];
		request.headlight_color[1]  = model.vis.headlight.diffuse[1];
		request.headlight_color[2]  = model.vis.headlight.diffuse[2];
		request.headlight_intensity = model_scene_->GetHeadlightIntensity();

		std::atomic<bool> read_completed{ false };
		mjrfReadRequest read;
		mjrf_defaultReadRequest(&read);
		read.target         = target_.get();
		read.output         = writer.bytes().data();
		read.num_bytes      = static_cast<mjtSize>(layout.byte_length);
		read.read_completed = [](void *flag) { static_cast<std::atomic<bool> *>(flag)->store(true); };
		read.user_data      = &read_completed;

		const auto frame = mjrf_render(context_.get(), &request, 1, &read, 1);
		mjrf_waitForFrame(context_.get(), frame);
		if (!read_completed.load()) {
			return RenderStatus::Failure(RenderStatusCode::kBackendFailure, "mjrf RGB read did not complete");
		}
		// mjrf reads rows top first, the order of the published layout; no flip.
		const auto status = writer.Commit();
		return status.ok() ? RenderStatus::Ok() : FromFrameStatus(status);
	}

	mujoco::UniquePtr<mjrfContext> context_{ nullptr, mjrf_destroyContext };
	mujoco::UniquePtr<mjrfRenderTarget> target_{ nullptr, mjrf_destroyRenderTarget };
	mujoco::UniquePtr<mjrfScene> scene_{ nullptr, mjrf_destroyScene };
	std::unique_ptr<mujoco::studio::ModelScene> model_scene_;
	std::shared_ptr<const mjModel> scene_model_;
	int target_width_  = 0;
	int target_height_ = 0;
	bool initialized_  = false;
	std::atomic<bool> stop_requested_{ false };
};

class DisabledRenderBackend final : public IRenderBackend
{
public:
	RenderStatus Initialize(const mjModel & /*unused*/, const RenderConfiguration & /*unused*/) override
	{
		return RenderStatus::Failure(RenderStatusCode::kBackendUnavailable, "render backend is disabled");
	}
	RenderStatus Resize(const RenderConfiguration & /*unused*/) override
	{
		return RenderStatus::Failure(RenderStatusCode::kBackendUnavailable, "render backend is disabled");
	}
	RenderStatus Render(const RenderSnapshot & /*unused*/, const CameraDescriptor & /*unused*/, PlaneMask /*unused*/,
	                    FrameBoundary & /*unused*/) override
	{
		return RenderStatus::Failure(RenderStatusCode::kBackendUnavailable, "render backend is disabled");
	}
	void ShutdownOnRenderThread() override {}
};

} // namespace

std::unique_ptr<IRenderBackend> CreateDisabledRenderBackend()
{
	return std::make_unique<DisabledRenderBackend>();
}

std::unique_ptr<IRenderBackend> CreateRenderBackend()
{
#if defined(MJR_RENDER_BACKEND_GLFW) || defined(MJR_RENDER_BACKEND_EGL) || defined(MJR_RENDER_BACKEND_OSMESA)
	return std::make_unique<MjrfRenderBackend>();
#else
	return CreateDisabledRenderBackend();
#endif
}

// Stable token: any value other than "NONE" means offscreen rendering is available.
const char *CompiledRenderBackendName() noexcept
{
#if defined(MJR_RENDER_BACKEND_GLFW) || defined(MJR_RENDER_BACKEND_EGL) || defined(MJR_RENDER_BACKEND_OSMESA)
	return "MJRF";
#else
	return "NONE";
#endif
}

const char *CompiledRenderBackendDisplayName(RenderBackendDisplayStyle style) noexcept
{
	const char *name = CompiledRenderBackendName();
	if (std::strcmp(name, "MJRF") == 0) {
		return "mjrf";
	}
	if (style == RenderBackendDisplayStyle::kEnvStartupLog) {
		return "NONE. No offscreen rendering available.";
	}
	return name;
}

} // namespace mujoco_ros::rendering
