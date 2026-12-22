#include <mujoco_nexus/studio/startup_settings.hpp>

#include <mujoco_nexus/description_bundle.hpp>
#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/studio/control_api_service.hpp>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <thread>

namespace mujoco_nexus::studio {

namespace {

// Ends the host after a fixed number of steps. The worker is the only user of the handle's Core, so on_quitting
// cancels and joins it before the handle goes away.
class StepsThenExit
{
public:
	StepsThenExit(int steps, std::string admin_hash, std::string log_prefix)
	    : steps_(steps), admin_hash_(std::move(admin_hash)), log_prefix_(std::move(log_prefix))
	{
	}

	void Start(StudioServerHandle &handle)
	{
		worker_ = std::thread([this, &core = handle.core()] { Run(core); });
	}

	void Stop()
	{
		stopping_.store(true);
		if (worker_.joinable()) {
			worker_.join();
		}
	}

private:
	void Run(middleware::MiddlewareCore &core)
	{
		using namespace std::chrono_literals;
		while (!stopping_.load() && core.GetControlSnapshot().model_lifecycle != ModelLifecyclePhase::kOperational) {
			std::this_thread::sleep_for(5ms);
		}
		if (stopping_.load()) {
			return;
		}
		const auto result =
		    HandleStep(core, static_cast<unsigned>(steps_), [this] { return stopping_.load(); }, [](unsigned) {});
		if (result.status == StepResult::Status::kRejected) {
			std::fprintf(stderr, "%s num_steps could not run: %s\n", log_prefix_.c_str(), result.message.c_str());
		}
		if (!stopping_.load()) {
			core.RequestShutdown(admin_hash_);
		}
	}

	const int steps_;
	const std::string admin_hash_;
	const std::string log_prefix_;
	std::atomic<bool> stopping_{ false };
	std::thread worker_;
};

} // namespace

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
	if (settings.exit_after_steps.has_value()) {
		if (*settings.exit_after_steps < 1) {
			throw std::invalid_argument("num_steps must be at least 1, got " + std::to_string(*settings.exit_after_steps));
		}
		if (settings.unpause) {
			throw std::invalid_argument("num_steps steps a paused simulation, so it cannot be combined with unpause");
		}
	}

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

	if (settings.realtime_factor.has_value()) {
		const double factor = *settings.realtime_factor < 0.0 ? 0.0 : *settings.realtime_factor;
		ChainOnReady(options, [factor](StudioServerHandle &handle) { handle.SetRealTimeFactor(factor); });
	}
	if (settings.exit_after_steps.has_value()) {
		auto stepper = std::make_shared<StepsThenExit>(*settings.exit_after_steps, admin_hash, options.log_prefix);
		ChainOnReady(options, [stepper](StudioServerHandle &handle) { stepper->Start(handle); });
		ChainOnQuitting(options, [stepper] { stepper->Stop(); });
	}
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
