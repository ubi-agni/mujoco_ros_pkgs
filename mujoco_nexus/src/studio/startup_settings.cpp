#include <mujoco_nexus/studio/startup_settings.hpp>

#include <mujoco_nexus/description_bundle.hpp>

namespace mujoco_nexus::studio {

std::string ResolveGfxMode(const StartupSettings &settings)
{
	if (!settings.gfx_mode.empty()) {
		return settings.gfx_mode;
	}
	// Headless uses Vulkan without a window, so it needs no display server but a Vulkan driver (GPU or lavapipe).
	return settings.headless ? "vulkan_software" : "";
}

StudioServerOptions ToStudioServerOptions(const StartupSettings &settings, const std::string &admin_hash)
{
	StudioServerOptions options;
	options.gfx_mode = ResolveGfxMode(settings);
	// A headless host with no camera planes has no frame consumer: no Filament, no Vulkan driver.
	options.render_backend   = !IsHeadlessGfxMode(options.gfx_mode) || settings.camera_planes;
	options.modelfile        = settings.modelfile;
	options.bundle           = TryParseDescriptionBundleFromMap(settings.bundle);
	options.start_paused     = !settings.unpause;
	options.eval_mode        = settings.eval_mode;
	options.admin_hash       = admin_hash;
	options.sim_time_rewind  = settings.sim_time_rewind;
	options.web_viewer       = settings.web_viewer;
	options.allow_web_active = settings.allow_web_active;
	options.num_mj_threads   = settings.num_mj_threads;

	return options;
}

void ChainOnReady(StudioServerOptions &options, std::function<void(StudioServerHandle &)> next)
{
	auto previous    = std::move(options.on_ready);
	options.on_ready = [previous = std::move(previous), next = std::move(next)](StudioServerHandle &handle) {
		if (previous) {
			previous(handle);
		}
		next(handle);
	};
}

void ChainOnQuitting(StudioServerOptions &options, std::function<void()> next)
{
	auto previous       = std::move(options.on_quitting);
	options.on_quitting = [previous = std::move(previous), next = std::move(next)] {
		next();
		if (previous) {
			previous();
		}
	};
}

} // namespace mujoco_nexus::studio
