#pragma once

#include <mujoco_nexus/description_bundle.hpp>
#include <mujoco_nexus/studio/web/web_frame.hpp>
#include <mujoco_nexus/studio/web/web_viewer_listener.hpp>

#include <exception>
#include <functional>
#include <memory>
#include <optional>
#include <string>

namespace mujoco::studio {
struct LauncherConfig;
}

namespace mujoco_nexus::studio {

class DroppedModelFiles;
class StudioAdapter;
class ViewerRegistry;

/**
 * The browser viewer of a Studio host: the listener that serves browsers, and the state publisher that feeds it.
 * Built only when the viewer is enabled. It uses the adapter's viewer registry, so it is declared after the adapter and
 * stopped through Stop() before Studio quits.
 */
class WebStack
{
public:
	/// What loading a model dropped into a browser needs from the host.
	struct DroppedModelSupport
	{
		/// Description bundle options the dropped URDF is converted with.
		const std::optional<DescriptionBundle> &bundle;
		DroppedModelFiles &files;
		/// Reports a refused drop or download; it must not end the server.
		std::function<void(const std::string &)> log_error;
	};

	/// Binds the listener and starts the publisher. @throws whatever the listener's start throws (port in use, missing
	/// assets); nothing is left running then.
	WebStack(const web::WebViewerOptions &options, ViewerRegistry &viewers);
	WebStack(const WebStack &)            = delete;
	WebStack &operator=(const WebStack &) = delete;

	web::WebViewerListener &listener() { return listener_; }
	web::WebStatePublisher &publisher() { return *publisher_; }

	/// Lets the adapter hand state to the publisher.
	void AttachTo(StudioAdapter &adapter);
	/// Fills the launcher's web UI callbacks and its dropped-model and download hooks.
	void WireLauncher(mujoco::studio::LauncherConfig &config, StudioAdapter &adapter, DroppedModelSupport support);
	/// Stops the publisher, then the listener. The listener's stop error is returned so quitting can finish first.
	std::exception_ptr Stop();
	/// Rethrows a failure of the state worker.
	void ThrowIfFailed() const;

private:
	web::WebViewerListener listener_;
	std::unique_ptr<web::WebStatePublisher> publisher_;
};

} // namespace mujoco_nexus::studio
