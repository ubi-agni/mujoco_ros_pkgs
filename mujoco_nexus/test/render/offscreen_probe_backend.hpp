#pragma once

#include <mujoco/mujoco.h>

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <vector>

#include <mujoco_nexus/rendering/render_backend_interface.hpp>

namespace mujoco_nexus::rendering::test_support {

inline constexpr auto kWakeBound = std::chrono::seconds(2);

// Shared with the host, which owns the backend: tests keep the handle to observe and release renders.
struct BackendProbe
{
	std::mutex mutex;
	std::condition_variable changed;
	bool block = false;
	bool stop  = false;
	std::optional<RenderStatus> fail_with;
	bool throw_context_integrity = false;
	int entered                  = 0;
	int renders                  = 0;
	int in_progress              = 0;
	int max_overlap              = 0;
	std::vector<double> rendered_times;
	std::vector<const mjData *> rendered_data;
	std::vector<mjvOption> rendered_options;

	void SetBlock(bool value)
	{
		std::lock_guard<std::mutex> lock(mutex);
		block = value;
		changed.notify_all();
	}

	int Entered()
	{
		std::lock_guard<std::mutex> lock(mutex);
		return entered;
	}

	int Renders()
	{
		std::lock_guard<std::mutex> lock(mutex);
		return renders;
	}

	void Release()
	{
		std::lock_guard<std::mutex> lock(mutex);
		block = false;
		changed.notify_all();
	}

	bool WaitForEntered(int count)
	{
		std::unique_lock<std::mutex> lock(mutex);
		return changed.wait_for(lock, kWakeBound, [&] { return entered >= count; });
	}

	bool WaitForRenders(int count)
	{
		std::unique_lock<std::mutex> lock(mutex);
		return changed.wait_for(lock, kWakeBound, [&] { return renders >= count; });
	}
};

// Commits every requested plane without touching a GPU.
class ProbeBackend final : public IRenderBackend
{
public:
	explicit ProbeBackend(std::shared_ptr<BackendProbe> probe) : probe_(std::move(probe)) {}

	RenderStatus Initialize(const mjModel &, const RenderConfiguration &) override { return RenderStatus::Ok(); }
	RenderStatus Resize(const RenderConfiguration &) override { return RenderStatus::Ok(); }

	RenderStatus Render(const RenderSnapshot &snapshot, const CameraDescriptor &camera, PlaneMask planes,
	                    FrameBoundary &boundary) override
	{
		{
			std::unique_lock<std::mutex> lock(probe_->mutex);
			++probe_->entered;
			++probe_->in_progress;
			probe_->max_overlap = std::max(probe_->max_overlap, probe_->in_progress);
			probe_->changed.notify_all();
			probe_->changed.wait(lock, [&] { return !probe_->block || probe_->stop; });
			--probe_->in_progress;
			if (probe_->stop) {
				return RenderStatus::Failure(RenderStatusCode::kStopped, "stopped");
			}
			if (probe_->throw_context_integrity) {
				throw ContextIntegrityError("injected context loss");
			}
			if (probe_->fail_with) {
				return *probe_->fail_with;
			}
		}
		const auto stamp = boundary.BeginCapture(snapshot.model_generation, snapshot.simulation_time_ns, camera.id);
		for (const auto plane : { PlaneKind::kRgb, PlaneKind::kDepth, PlaneKind::kSegmentation }) {
			if (!HasPlane(planes, plane)) {
				continue;
			}
			auto writer = boundary.TryAcquireWriter(boundary.generation(), stamp, plane, camera.layout(plane));
			if (!writer.status().ok() || !writer.Commit().ok()) {
				return RenderStatus::Failure(RenderStatusCode::kFrameUnavailable, "frame commit failed");
			}
		}
		std::lock_guard<std::mutex> lock(probe_->mutex);
		// Read at render time: a live-data renderer would see the mutations the test makes after Submit.
		probe_->rendered_times.push_back(snapshot.data->time);
		probe_->rendered_data.push_back(snapshot.data.get());
		probe_->rendered_options.push_back(camera.visual_options);
		++probe_->renders;
		probe_->changed.notify_all();
		return RenderStatus::Ok();
	}

	void ShutdownOnRenderThread() override {}

	void RequestStop() override
	{
		std::lock_guard<std::mutex> lock(probe_->mutex);
		probe_->stop = true;
		probe_->changed.notify_all();
	}

private:
	std::shared_ptr<BackendProbe> probe_;
};

inline constexpr char kSmallCameraModel[] = R"(<mujoco>
  <visual><global offwidth="8" offheight="6"/></visual>
  <worldbody>
    <body name="arm"><joint type="hinge"/><geom size="0.1"/><camera name="cam"/></body>
  </worldbody>
</mujoco>)";

struct ModelAndData
{
	explicit ModelAndData(const char *xml = kSmallCameraModel)
	{
		mjVFS vfs;
		mj_defaultVFS(&vfs);
		mj_addBufferVFS(&vfs, "offscreen_host.xml", xml, std::strlen(xml));
		char error[1024] = {};
		model            = mj_loadXML("offscreen_host.xml", &vfs, error, sizeof(error));
		mj_deleteVFS(&vfs);
		if (model == nullptr) {
			throw std::runtime_error(error);
		}
		data = mj_makeData(model);
	}
	~ModelAndData()
	{
		mj_deleteData(data);
		mj_deleteModel(model);
	}
	ModelAndData(const ModelAndData &)            = delete;
	ModelAndData &operator=(const ModelAndData &) = delete;

	mjModel *model = nullptr;
	mjData *data   = nullptr;
};

} // namespace mujoco_nexus::rendering::test_support
