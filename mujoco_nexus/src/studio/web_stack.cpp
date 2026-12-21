#include "web_stack.hpp"

#include "dropped_model_files.hpp"

#include <mujoco_nexus/studio/dropped_model.hpp>
#include <mujoco_nexus/studio/studio_adapter.hpp>
#include <studio/launcher.h>

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <utility>
#include <vector>

namespace mujoco_nexus::studio {

namespace {

// The listener closes a browser whose unsent messages exceed its per-socket limit; a message that cannot fit would
// never arrive, so it is an error here rather than a disconnect there. A `/state` socket queues at most one payload.
// A `/ui` socket can hold two batches: an ack timeout reopens the window while the previous batch is still unsent.
constexpr std::size_t kMaxStatePayloadBytes = web::WebViewerListener::kMaxQueuedBytesPerSocket;
constexpr std::size_t kMaxUiBatchBytes      = web::WebViewerListener::kMaxQueuedBytesPerSocket / 2;

void CheckSendable(std::size_t bytes, std::size_t limit, const char *what)
{
	if (bytes > limit) {
		throw std::runtime_error(std::string("web viewer: a ") + what + " of " + std::to_string(bytes) +
		                         " bytes exceeds its per-browser limit of " + std::to_string(limit) + " bytes");
	}
}

} // namespace

WebStack::WebStack(const web::WebViewerOptions &options, ViewerRegistry &viewers) : listener_(options, viewers)
{
	listener_.Start();
	publisher_ = std::make_unique<web::WebStatePublisher>(web::WebStatePublisher::Sink{
	    .set_model = [this](std::vector<std::byte> bundle) { return listener_.SetModel(std::move(bundle)); },
	    .publish_state =
	        [this](std::vector<std::byte> payload) {
		        CheckSendable(payload.size(), kMaxStatePayloadBytes, "state payload");
		        listener_.PublishState(std::move(payload));
	        },
	    .client_count = [this] { return listener_.ClientCount(); } });
}

void WebStack::AttachTo(StudioAdapter &adapter)
{
	adapter.AttachWebPublisher(*publisher_);
}

void WebStack::WireLauncher(mujoco::studio::LauncherConfig &config, StudioAdapter &adapter, DroppedModelSupport support)
{
	using UiHolder                = web::WebViewerListener;
	config.web_ui.enable          = true;
	config.web_ui.may_mutate      = adapter.ViewerMutationGuard(UiHolder::kUiHolderId);
	config.web_ui.viewer_role     = [&adapter] { return adapter.ViewerRoleStatus(UiHolder::kUiHolderId); };
	config.web_ui.on_port_ready   = [this](mujoco::studio::WebUiPort *port) { listener_.AttachUiPort(port); };
	config.web_ui.on_port_closing = [this] { listener_.DetachUiPort(); };
	config.web_ui.window_open     = [this, &adapter] {
      // Asked every frame, so a failed state worker ends the server as soon as a failed listener would.
      publisher_->ThrowIfFailed();
      return listener_.UiWindowOpen();
	};
	// Only the Active holder's browser moves the camera itself; a Passive holder's camera still reaches the browser
	// through the stream, moved by the host. A message that waited while the holder lost Active is discarded.
	config.web_ui.adopt_client_camera = [this, &adapter](mjvCamera &camera) {
		const bool active  = adapter.ViewerRoleStatus(UiHolder::kUiHolderId).active;
		const auto message = listener_.TakeClientCamera();
		if (active && message) {
			publisher_->AdoptClientCamera(camera, *message);
		}
		return active;
	};
	config.web_ui.publish_camera = [this](const mujoco::studio::WebCameraView *view) {
		if (view == nullptr) {
			publisher_->ClearControllerView();
		} else {
			publisher_->SetControllerView(*view->camera, view->camera_index, view->mouse_focus, view->keyboard_focus);
		}
	};
	// Every Web state follows the Active viewer's visualization, whichever kind holds Active.
	config.web_ui.active_host = [&adapter]() -> std::optional<mujoco::studio::ViewerUiContext::Host> {
		const auto kind = adapter.Viewers().ActiveKind();
		if (!kind) {
			return std::nullopt;
		}
		return *kind == ViewerKind::Web ? mujoco::studio::ViewerUiContext::Host::kWeb :
		                                  mujoco::studio::ViewerUiContext::Host::kNative;
	};
	config.web_ui.publish_active_view = [this](const mujoco::studio::ViewerUiContext *active) {
		if (active == nullptr) {
			publisher_->ClearActiveViewState();
		} else {
			publisher_->SetActiveViewState(web::SnapshotActiveView(*active));
		}
	};
	config.web_ui.publish_frame = [this](std::vector<std::vector<std::byte>> messages, std::uint64_t frame_index,
	                                     std::uint64_t session_generation) {
		std::size_t bytes = 0;
		for (const auto &message : messages) {
			bytes += message.size();
		}
		CheckSendable(bytes, kMaxUiBatchBytes, "UI frame batch");
		listener_.PublishUiFrame(std::move(messages), frame_index, session_generation);
	};
	// The listener keeps only files an Active browser UI uploaded.
	// The listener keeps only files an Active browser UI uploaded.
	config.web_ui.take_dropped_model = [this]() -> std::string {
		return listener_.TakeDroppedModel().value_or(std::string{});
	};
	// A URDF is converted here, on the LaunchStudio thread that loads it as the startup description is, and
	// only after the uploader's guard allowed the load.
	config.web_ui.prepare_dropped_model = [this, support](std::string uploaded) -> std::string {
		try {
			DroppedModelLoad dropped = PrepareDroppedModel(uploaded, support.bundle.value_or(DescriptionBundle{}));
			support.files.Adopt(dropped.temp_file);
			return dropped.model_file;
		} catch (const std::exception &e) {
			// A bad upload must not end the server.
			support.log_error(std::string("Dropped model refused: ") + e.what());
			return {};
		}
	};
	config.web_ui.offer_download = [this, support](std::string filename, std::vector<std::byte> bytes) -> std::string {
		try {
			return listener_.OfferDownload(std::move(filename), std::move(bytes));
		} catch (const std::exception &e) {
			support.log_error(std::string("Save model download refused: ") + e.what());
			return {};
		}
	};
}

std::exception_ptr WebStack::Stop()
{
	publisher_->Stop();
	try {
		listener_.Stop();
	} catch (...) {
		return std::current_exception();
	}
	return nullptr;
}

void WebStack::ThrowIfFailed() const
{
	publisher_->ThrowIfFailed();
}

} // namespace mujoco_nexus::studio
