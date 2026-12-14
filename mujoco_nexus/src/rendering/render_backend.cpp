#include <mujoco_nexus/rendering/render_backend_interface.hpp>

#include <algorithm>
#include <atomic>
#include <cstring>
#include <memory>
#include <span>
#include <string>

#include <mujoco/mjrfilament.h>
#include <mujoco/mujoco.h>
#include <render/filament/support/mjrf_ptr.h>
#include <studio/hal/vulkan_probe.h>
#include <studio/io/resources.h>
#include <studio/render/model_scene.h>

namespace mujoco_nexus::rendering {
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
			// Filament terminates the process when Vulkan has no device, so check first and report it instead.
			if (const std::string &reason = mujoco::studio::VulkanUnavailableReason(); !reason.empty()) {
				return RenderStatus::Failure(RenderStatusCode::kBackendUnavailable,
				                             "offscreen rendering needs a Vulkan device: " + reason);
			}
			mujoco::studio::RegisterProviders();
			mjrfContextConfig context_config;
			mjrf_defaultContextConfig(&context_config);
			context_config.native_window = nullptr;
			// Vulkan with no native window needs no display server; Filament OpenGL here is GLX and exits without X.
			context_config.graphics_api = mjGRAPHICS_API_VULKAN;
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
		const bool want_rgb   = HasPlane(planes, PlaneKind::kRgb);
		const bool want_depth = HasPlane(planes, PlaneKind::kDepth);
		const bool want_seg   = HasPlane(planes, PlaneKind::kSegmentation);
		if (!want_rgb && !want_depth && !want_seg) {
			return RenderStatus::Ok();
		}
		if (want_depth) {
			// The meter mapping needs a valid clip range; refuse before MuJoCo aborts on it or any plane commits.
			const double extent = snapshot.model->stat.extent;
			const double znear  = snapshot.model->vis.map.znear * extent;
			const double zfar   = snapshot.model->vis.map.zfar * extent;
			if (!(znear > 0) || !(zfar > znear)) {
				return RenderStatus::Failure(RenderStatusCode::kFrameUnavailable,
				                             "invalid depth range (znear=" + std::to_string(znear) +
				                                 ", zfar=" + std::to_string(zfar) + ")");
			}
		}
		mjrfRenderRequest request;
		const auto prepared = PrepareView(snapshot, camera, request);
		if (!prepared.ok()) {
			return prepared;
		}
		// Acquire every writer first so a missing slot fails before any plane commits. A render failure
		// later also drops all writers uncommitted; only a failing Commit itself can leave earlier planes.
		FrameWriter rgb_writer;
		FrameWriter depth_writer;
		FrameWriter seg_writer;
		const auto acquire = [&](PlaneKind kind, FrameWriter &writer) {
			writer = boundary.TryAcquireWriter(boundary.generation(), kind, camera.layout(kind));
			return writer.status().ok() ? RenderStatus::Ok() : FromFrameStatus(writer.status());
		};
		if (want_rgb) {
			if (const auto s = acquire(PlaneKind::kRgb, rgb_writer); !s.ok()) {
				return s;
			}
		}
		if (want_depth) {
			if (const auto s = acquire(PlaneKind::kDepth, depth_writer); !s.ok()) {
				return s;
			}
		}
		if (want_seg) {
			if (const auto s = acquire(PlaneKind::kSegmentation, seg_writer); !s.ok()) {
				return s;
			}
		}
		if (want_rgb) {
			if (const auto s = RenderRgb(camera, request, rgb_writer); !s.ok()) {
				return s;
			}
		}
		if (want_depth) {
			if (const auto s = RenderDepth(camera, request, depth_writer); !s.ok()) {
				return s;
			}
		}
		if (want_seg) {
			if (const auto s = RenderSegmentation(camera, request, seg_writer); !s.ok()) {
				return s;
			}
		}
		for (auto *writer : { want_rgb ? &rgb_writer : nullptr, want_depth ? &depth_writer : nullptr,
		                      want_seg ? &seg_writer : nullptr }) {
			if (writer != nullptr) {
				if (const auto status = writer->Commit(); !status.ok()) {
					return FromFrameStatus(status);
				}
			}
		}
		return RenderStatus::Ok();
	}

	void ShutdownOnRenderThread() override
	{
		DropScene();
		depth_target_.reset();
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
			if (depth_target_ != nullptr) {
				mjrf_resizeRenderTarget(depth_target_.get(), width, height);
			}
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
		// ModelScene applies the model's clear color to the context; remember it for after depth renders.
		const int id = mj_name2id(model.get(), mjOBJ_NUMERIC, "filament.clear_color");
		for (int i = 0; i < 3; ++i) {
			clear_color_[i] = (id >= 0 && model->numeric_size[id] == 4) ?
			                      static_cast<float>(model->numeric_data[model->numeric_adr[id] + i]) :
			                      0.0F;
		}
	}

	// Syncs the scene to the snapshot and fills the render request shared by every plane of this turn.
	RenderStatus PrepareView(const RenderSnapshot &snapshot, const CameraDescriptor &camera, mjrfRenderRequest &request)
	{
		const mjModel &model = *snapshot.model;
		if (camera.id == 0 || static_cast<int>(camera.id) > model.ncam) {
			return RenderStatus::Failure(RenderStatusCode::kFrameUnavailable,
			                             "camera id " + std::to_string(camera.id) + " is not in the model");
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
		return RenderStatus::Ok();
	}

	// One render and one read into the writer's slot; mjrf reads synchronously, one read per render.
	RenderStatus RenderAndRead(const mjrfRenderRequest &request, mjrfRenderTarget *target, FrameWriter &writer,
	                           const PlaneLayout &layout, const char *plane_name)
	{
		if (writer.bytes().size() != layout.byte_length) {
			return RenderStatus::Failure(RenderStatusCode::kFrameUnavailable, "frame slot does not match plane layout");
		}
		mjrfRenderRequest plane_request = request;
		plane_request.target            = target;

		std::atomic<bool> read_completed{ false };
		mjrfReadRequest read;
		mjrf_defaultReadRequest(&read);
		read.target         = target;
		read.output         = writer.bytes().data();
		read.num_bytes      = static_cast<mjtSize>(layout.byte_length);
		read.read_completed = [](void *flag) { static_cast<std::atomic<bool> *>(flag)->store(true); };
		read.user_data      = &read_completed;

		const auto frame = mjrf_render(context_.get(), &plane_request, 1, &read, 1);
		mjrf_waitForFrame(context_.get(), frame);
		if (!read_completed.load()) {
			return RenderStatus::Failure(RenderStatusCode::kBackendFailure,
			                             std::string("mjrf ") + plane_name + " read did not complete");
		}
		return RenderStatus::Ok();
	}

	// The render functions fill the writer; Render commits all planes together afterwards.
	// mjrf reads rows top first, the order of the published layout; no flip.
	RenderStatus RenderRgb(const CameraDescriptor &camera, const mjrfRenderRequest &request, FrameWriter &writer)
	{
		return RenderAndRead(request, target_.get(), writer, camera.layout(PlaneKind::kRgb), "RGB");
	}

	// Segmentation ids are geom index + 1 (ModelRenderables::GetSegmentationId), encoded RGB8 as
	// r + (g << 8) + (b << 16). Background clears to 0, which no object uses, so ids never collide with it.
	RenderStatus RenderSegmentation(const CameraDescriptor &camera, const mjrfRenderRequest &request,
	                                FrameWriter &writer)
	{
		mjrfRenderRequest seg_request = request;
		seg_request.draw_mode         = mjDRAW_MODE_SEGMENTATION_BY_ID;
		seg_request.post_processing   = false;
		seg_request.skybox            = false;
		seg_request.haze              = false;
		seg_request.shadows           = false;
		seg_request.reflections       = false;
		const float black[3]          = { 0.0F, 0.0F, 0.0F };
		mjrf_setClearColor(context_.get(), black);
		const auto rendered =
		    RenderAndRead(seg_request, target_.get(), writer, camera.layout(PlaneKind::kSegmentation), "segmentation");
		mjrf_setClearColor(context_.get(), clear_color_);
		return rendered;
	}

	// Filament writes reversed-z device depth: 1 at the near plane, 0 at the far plane. The classic near/far
	// linearization applies to 1 - raw and yields planar distance in meters.
	RenderStatus RenderDepth(const CameraDescriptor &camera, const mjrfRenderRequest &request, FrameWriter &writer)
	{
		const auto layout = camera.layout(PlaneKind::kDepth);
		if (layout.stride_bytes != static_cast<std::size_t>(camera.width) * sizeof(float)) {
			return RenderStatus::Failure(RenderStatusCode::kFrameUnavailable, "depth layout must be tightly packed");
		}
		if (depth_target_ == nullptr) {
			mjrfRenderTargetConfig config;
			mjrf_defaultRenderTargetConfig(&config);
			config.width        = target_width_;
			config.height       = target_height_;
			config.color_format = mjPIXEL_FORMAT_R32F;
			config.depth_format = mjPIXEL_FORMAT_DEPTH32F;
			depth_target_       = mujoco::CreateRenderTarget(context_.get(), config);
			if (depth_target_ == nullptr) {
				return RenderStatus::Failure(RenderStatusCode::kBackendFailure, "mjrf depth render target creation failed");
			}
		}
		mjrfRenderRequest depth_request = request;
		depth_request.draw_mode         = mjDRAW_MODE_DEPTH;
		depth_request.post_processing   = false;
		depth_request.skybox            = false;
		depth_request.haze              = false;
		depth_request.shadows           = false;
		depth_request.reflections       = false;

		// Background pixels must read raw 0 (far); the model's clear color is restored for colour planes.
		const float black[3] = { 0.0F, 0.0F, 0.0F };
		mjrf_setClearColor(context_.get(), black);
		const auto rendered = RenderAndRead(depth_request, depth_target_.get(), writer, layout, "depth");
		mjrf_setClearColor(context_.get(), clear_color_);
		if (!rendered.ok()) {
			return rendered;
		}

		const double znear = request.camera.frustum_near;
		const double zfar  = request.camera.frustum_far;
		auto &bytes        = writer.bytes();
		for (std::size_t offset = 0; offset + sizeof(float) <= bytes.size(); offset += sizeof(float)) {
			float raw;
			std::memcpy(&raw, bytes.data() + offset, sizeof(float));
			const double z     = std::clamp(1.0 - static_cast<double>(raw), 0.0, 1.0);
			const float meters = static_cast<float>(znear * zfar / (zfar - z * (zfar - znear)));
			std::memcpy(bytes.data() + offset, &meters, sizeof(float));
		}
		return RenderStatus::Ok();
	}

	mujoco::UniquePtr<mjrfContext> context_{ nullptr, mjrf_destroyContext };
	mujoco::UniquePtr<mjrfRenderTarget> target_{ nullptr, mjrf_destroyRenderTarget };
	mujoco::UniquePtr<mjrfRenderTarget> depth_target_{ nullptr, mjrf_destroyRenderTarget };
	mujoco::UniquePtr<mjrfScene> scene_{ nullptr, mjrf_destroyScene };
	std::unique_ptr<mujoco::studio::ModelScene> model_scene_;
	std::shared_ptr<const mjModel> scene_model_;
	float clear_color_[3] = { 0.0F, 0.0F, 0.0F };
	int target_width_     = 0;
	int target_height_    = 0;
	bool initialized_     = false;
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

} // namespace mujoco_nexus::rendering
