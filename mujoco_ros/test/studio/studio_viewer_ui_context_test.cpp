// Tests that each viewer's UI reads its own host guard and role: the native window and a Web viewer drawn through
// WebUiPort share one App but never each other's UI state, Dear ImGui context or permissions. Dear ImGui is private
// to libmujoco_studio, so imgui.h is used for ImGuiKey values only and Web input is built by hand in the Studio UI
// wire layout (mujoco/studio/web/ui_codec.h).

#include <gtest/gtest.h>

#include <imgui.h>
#include <mujoco/mujoco.h>
#include <studio/app.h>
#include <studio/hal/graphics_mode.h>
#include <studio/io/resources.h>
#include <studio/launcher.h>
#include <studio/sim/step_control.h>
#include <studio/ux/interaction.h>
#include <studio/ux/plugin.h>
#include <studio/ux/viewer_role.h>
#include <studio/ux/viewer_ui_context.h>
#include <studio/web/web_ui_port.h>

#include <signal.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cfloat>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace mujoco::studio {

struct AppTestPeer
{
	static std::mutex &PhysicsMutex(App &app) { return app.physics_mutex_; }
	static std::uint64_t ModelChange(App &app) { return app.model_change_; }
	static bool HasModel(App &app) { return app.has_model(); }
	static int BodyCount(App &app) { return app.model()->nbody; }
	static int BodyId(App &app, const char *name) { return mj_name2id(app.model(), mjOBJ_BODY, name); }
	// Arms `pert` on `body` with its target a metre off the body, so a granted step applies a real force.
	static void ArmPerturb(App &app, mjvPerturb *pert, int body)
	{
		pert->select = body;
		mujoco::studio::InitPerturb(app.model(), app.data(), app.native_ui_context().camera, pert, mjPERT_TRANSLATE);
		pert->refselpos[0] += 1.0;
	}
	static mjtNum Time(App &app) { return app.data()->time; }
	static bool AnyAppliedForce(App &app)
	{
		for (int i = 0; i < 6 * app.model()->nbody; ++i) {
			if (app.data()->xfrc_applied[i] != 0) {
				return true;
			}
		}
		return false;
	}
	static int KeyIndex(App &app) { return app.tmp_.key_idx; }
	static int ThreadCount(App &app) { return app.ui_.nthread; }
	static bool ThreadPoolUpdatePending(App &app) { return app.tmp_.update_threadpool; }
	static int OpenDialog(App &app) { return app.tmp_.file_dialog; }
	static bool ShouldExit(App &app) { return app.tmp_.should_exit; }
	static bool LoadPending(App &app) { return app.pending_load_.has_value(); }
	static bool ReloadPending(App &app) { return app.pending_reload_; }
	static bool RecompilePending(App &app) { return app.recompile_spec_; }
	static void OpenDialogAsNative(App &app, App::FileDialog kind, const std::string &last_path)
	{
		app.tmp_.last_path[kind] = last_path;
		app.tmp_.filename[0]     = 0;
		app.tmp_.file_dialog     = kind;
	}
	static void CloseDialog(App &app) { app.tmp_.file_dialog = App::FileDialog_None; }
	static std::string DialogFilename(App &app) { return app.tmp_.filename; }
	static std::vector<int> TimerCounts(App &app)
	{
		std::vector<int> counts;
		for (const mjTimerStat &timer : app.timer_prev_) {
			counts.push_back(timer.number);
		}
		return counts;
	}
	static int SimTimerCount(App &app) { return app.data()->timer[mjTIMER_STEP].number; }
	static void Pause(App &app)
	{
		app.step_control_.SetPauseState(mujoco::studio::StepControl::PauseState::kNormalPaused);
	}
	static void RenderToTexture(App &app, mjvCamera *camera, int width, int height)
	{
		(void)app.RenderToTexture(camera, width, height);
	}
	static bool SdlWindowHidden(App &app) { return app.window_ && app.window_->IsSdlHidden(); }
};

} // namespace mujoco::studio

namespace {

namespace fs = std::filesystem;
using mujoco::studio::App;
using mujoco::studio::AppTestPeer;
using mujoco::studio::Bytes;
using mujoco::studio::ViewerRoleStatus;
using mujoco::studio::ViewerUiContext;
using mujoco::studio::WebUiPort;

// MessageHeader: u32 size, u16 flags, u8 kind, u8 version.
constexpr std::uint8_t kCodecVersion = 1;
constexpr std::uint8_t kKindHello    = 1;
constexpr std::uint8_t kKindInput    = 2;
constexpr std::size_t kHelloSize     = 8;

// Input: header, u64 keys_down[4], u32 chars[64], f32 framebuffer_scale, f32 mouse_pos[2], f32 mouse_wheel[2],
// u32 char_count, u32 mouse_down_mask, u16 screen_size[2]. A key's bit is its offset from ImGuiKey_NamedKey_BEGIN;
// modifiers use the ImGuiKey_ReservedForMod* bits.
constexpr std::size_t kInputSize                   = 328;
constexpr std::size_t kInputKeysDownOffset         = 8;
constexpr std::size_t kInputFramebufferScaleOffset = 296;
constexpr std::size_t kInputMousePosOffset         = 300;
constexpr std::size_t kInputMouseDownOffset        = 320;
constexpr std::size_t kInputScreenSizeOffset       = 324;
constexpr std::uint16_t kInputRequestKeyframe      = 1u << 0;
constexpr std::uint16_t kScreenWidth               = 1280;
constexpr std::uint16_t kScreenHeight              = 720;

template <typename T>
void Put(Bytes &bytes, std::size_t offset, T value)
{
	std::memcpy(bytes.data() + offset, &value, sizeof(value));
}

Bytes Header(std::size_t size, std::uint8_t kind, std::uint16_t flags = 0)
{
	Bytes bytes(size);
	Put<std::uint32_t>(bytes, 0, static_cast<std::uint32_t>(size));
	Put<std::uint16_t>(bytes, 4, flags);
	Put<std::uint8_t>(bytes, 6, kind);
	Put<std::uint8_t>(bytes, 7, kCodecVersion);
	return bytes;
}

struct WebInput
{
	std::vector<ImGuiKey> keys;
	float mouse_x            = -FLT_MAX;
	float mouse_y            = -FLT_MAX;
	std::uint32_t mouse_down = 0;
};

Bytes Encode(const WebInput &in)
{
	Bytes bytes = Header(kInputSize, kKindInput, kInputRequestKeyframe);
	for (ImGuiKey key : in.keys) {
		const int bit         = static_cast<int>(key) - ImGuiKey_NamedKey_BEGIN;
		const std::size_t off = kInputKeysDownOffset + 8 * (bit / 64);
		std::uint64_t word;
		std::memcpy(&word, bytes.data() + off, sizeof(word));
		word |= std::uint64_t{ 1 } << (bit % 64);
		Put<std::uint64_t>(bytes, off, word);
	}
	Put<float>(bytes, kInputFramebufferScaleOffset, 1.0f);
	Put<float>(bytes, kInputMousePosOffset, in.mouse_x);
	Put<float>(bytes, kInputMousePosOffset + 4, in.mouse_y);
	Put<std::uint32_t>(bytes, kInputMouseDownOffset, in.mouse_down);
	Put<std::uint16_t>(bytes, kInputScreenSizeOffset, kScreenWidth);
	Put<std::uint16_t>(bytes, kInputScreenSizeOffset + 2, kScreenHeight);
	return bytes;
}

ViewerRoleStatus PassiveRole()
{
	return ViewerRoleStatus{ .active = false, .slot_vacant = false };
}

// One App with the test model, the native viewer's guard switchable, and one Web viewer's context and port.
struct Harness
{
	fs::path dir;
	fs::path ini;
	std::atomic<bool> native_allowed{ false };
	std::atomic<bool> web_allowed{ false };
	// The Web viewer's role as its UI reads it; with web_allowed it makes an Active Web viewer.
	std::atomic<bool> web_active{ false };
	std::atomic<bool> reload_world_available{ true };
	std::atomic<int> reload_world_calls{ 0 };
	std::string reload_world_error;
	// What the host's download sink was handed (Save model from a Web viewer).
	int offers = 0;
	std::string offered_name;
	std::vector<std::byte> offered_bytes;
	std::unique_ptr<App> app;
	ViewerUiContext web{ ViewerUiContext::Host::kWeb,
		                  [this] { return web_allowed.load(); },
		                  [this] { return ViewerRoleStatus{ .active = web_active.load(), .slot_vacant = false }; },
		                  {} };
	std::unique_ptr<WebUiPort> port;

	Harness()
	{
		static int counter = 0;
		dir                = fs::temp_directory_path() /
		      ("studio_viewer_ui_context_test_" + std::to_string(getpid()) + "_" + std::to_string(counter++));
		fs::remove_all(dir);
		fs::create_directories(dir);
		ini = dir / "studio.ini";
	}

	~Harness()
	{
		port.reset();
		app.reset();
		fs::remove_all(dir);
	}

	void Start(bool native_active)
	{
		native_allowed = native_active;
		mujoco::studio::RegisterProviders();
		App::Config config;
		config.width       = 640;
		config.height      = 480;
		config.ini_path    = ini.string();
		config.gfx_mode    = mujoco::studio::GraphicsMode::FilamentVulkanSoftware;
		config.hide_window = true;
		config.may_mutate  = [this] { return native_allowed.load(); };
		config.viewer_role = [this] { return ViewerRoleStatus{ .active = native_allowed.load(), .slot_vacant = false }; };
		config.reload_world_available = [this] { return reload_world_available.load(); };
		config.reload_world           = [this](std::function<void(std::string)> report_error) {
         ++reload_world_calls;
         if (!reload_world_error.empty()) {
            report_error(reload_world_error);
         }
		};
		config.web_offer_download = [this](std::string name, std::vector<std::byte> bytes) {
			++offers;
			offered_name  = std::move(name);
			offered_bytes = std::move(bytes);
			return std::string("http://browser.test/download");
		};
		app = std::make_unique<App>(std::move(config));
		app->LoadModelFromFile(TEST_MODEL_FILE);
		if (app->load_failed()) {
			throw std::runtime_error("test model failed to load: " + app->load_error());
		}
		NativeFrames(2);
	}

	void StartPort(std::unique_ptr<WebUiPort> existing = nullptr)
	{
		port = existing ? std::move(existing) : std::make_unique<WebUiPort>();
		Bytes reply;
		std::uint64_t generation = 0;
		std::string error;
		if (!port->StartSession(Header(kHelloSize, kKindHello), &reply, &generation, &error)) {
			throw std::runtime_error("StartSession failed: " + error);
		}
	}

	bool NativeFrame()
	{
		const bool running = app->Update();
		app->BuildGui();
		app->Render();
		return running;
	}

	void NativeFrames(int n)
	{
		for (int i = 0; i < n; ++i) {
			NativeFrame();
		}
	}

	// The browser's input reaches Studio only through a drawn frame.
	void WebFrame(const WebInput &in = {})
	{
		ASSERT_TRUE(port->PushInput(Encode(in)));
		port->DriveFrame([this] { app->BuildWebFrame(web); });
	}

	// A Web frame that also reports how much content the named window got in it.
	float WebFrameWindowHeight(const char *window_name)
	{
		float height = -1.0f;
		EXPECT_TRUE(port->PushInput(Encode({})));
		port->DriveFrame([&] {
			app->BuildWebFrame(web);
			height = app->CurrentWindowContentHeight(window_name);
		});
		return height;
	}

	template <typename Fn>
	auto Locked(Fn &&fn)
	{
		const std::lock_guard<std::mutex> lock(AppTestPeer::PhysicsMutex(*app));
		return fn();
	}

	// What LaunchStudio does once per loop iteration: the physics step applies the perturb of whoever holds Active.
	void PublishActive(std::optional<ViewerUiContext::Host> host)
	{
		app->SetActivePerturbContext(mujoco::studio::ResolveActiveContext(host, app->native_ui_context(), &web));
	}

	// Lets the physics thread take at least `steps` steps, then reports whether any force was seen on the way.
	bool ForceSeenOver(std::chrono::milliseconds span)
	{
		bool seen          = false;
		const auto timeout = std::chrono::steady_clock::now() + span;
		while (std::chrono::steady_clock::now() < timeout) {
			std::this_thread::sleep_for(std::chrono::milliseconds(5));
			seen = seen || Locked([&] { return AppTestPeer::AnyAppliedForce(*app); });
		}
		return seen;
	}

	// Ctrl + left drag across the viewport center, which no panel covers. No native frame runs meanwhile: the native
	// viewer's own mouse handling would end a native drag. Returns whether the Web viewer's perturb became active and
	// whether the physics thread applied a force while it was.
	struct Drag
	{
		bool web_perturb_active = false;
		bool force_seen         = false;
	};
	Drag WebCtrlDrag(int frames = 30)
	{
		const float x = kScreenWidth / 2.0f;
		const float y = kScreenHeight / 2.0f;
		WebFrame({ .keys = { ImGuiKey_ReservedForModCtrl, ImGuiKey_LeftCtrl }, .mouse_x = x, .mouse_y = y });
		WebFrame(
		    { .keys = { ImGuiKey_ReservedForModCtrl, ImGuiKey_LeftCtrl }, .mouse_x = x, .mouse_y = y, .mouse_down = 1 });
		Drag drag;
		for (int i = 1; i <= frames; ++i) {
			WebFrame({ .keys       = { ImGuiKey_ReservedForModCtrl, ImGuiKey_LeftCtrl },
			           .mouse_x    = x + 4.0f * i,
			           .mouse_y    = y - 3.0f * i,
			           .mouse_down = 1 });
			// Let the physics thread step with whatever perturb is active.
			std::this_thread::sleep_for(std::chrono::milliseconds(10));
			Locked([&] {
				drag.web_perturb_active = drag.web_perturb_active || web.perturb->active != 0;
				drag.force_seen         = drag.force_seen || AppTestPeer::AnyAppliedForce(*app);
			});
		}
		return drag;
	}
};

int gui_plugin_updates = 0;

// Studio plugins are process-wide and cannot be unregistered: register the counter once.
void RegisterCountingGuiPlugin()
{
	static const bool registered = [] {
		mujoco::studio::GuiPlugin plugin;
		plugin.name   = "studio_viewer_ui_context_test.counter";
		plugin.active = true;
		plugin.update = [](mujoco::studio::GuiPlugin *) { ++gui_plugin_updates; };
		mujoco::studio::RegisterPlugin(plugin);
		return true;
	}();
	(void)registered;
}

// Passive native: the native viewer's own guard denies. Web: the native viewer is Active and allowed, so only the
// Web viewer's guard stands between its action and the shared simulation.
enum class Acting
{
	kPassiveNative,
	kWeb,
};

class PassiveViewer : public ::testing::TestWithParam<Acting>
{
protected:
	void SetUp() override
	{
		h.Start(/*native_active=*/GetParam() == Acting::kWeb);
		if (GetParam() == Acting::kWeb) {
			h.StartPort();
			h.WebFrame();
		}
	}

	ViewerUiContext &ctx() { return GetParam() == Acting::kWeb ? h.web : h.app->native_ui_context(); }

	App &app() { return *h.app; }

	Harness h;
};

TEST_P(PassiveViewer, PassiveRefusesUnload)
{
	const std::uint64_t before = AppTestPeer::ModelChange(app());
	EXPECT_FALSE(h.Locked([&] { return app().RequestUnload(ctx()); }));
	EXPECT_FALSE(AppTestPeer::LoadPending(app()));
	h.NativeFrames(3);
	EXPECT_EQ(AppTestPeer::ModelChange(app()), before);
	EXPECT_TRUE(h.Locked([&] { return AppTestPeer::HasModel(app()); }));
}

TEST_P(PassiveViewer, PassiveRefusesQuit)
{
	EXPECT_FALSE(h.Locked([&] { return app().RequestQuit(ctx()); }));
	EXPECT_FALSE(AppTestPeer::ShouldExit(app()));
	EXPECT_TRUE(h.NativeFrame()) << "the main loop keeps running";
}

TEST_P(PassiveViewer, PassiveRefusesThreadsChange)
{
	const int before = AppTestPeer::ThreadCount(app());
	EXPECT_FALSE(h.Locked([&] { return app().SetThreadCount(ctx(), before + 3); }));
	EXPECT_EQ(AppTestPeer::ThreadCount(app()), before);
	EXPECT_FALSE(AppTestPeer::ThreadPoolUpdatePending(app()));
}

TEST_P(PassiveViewer, PassiveRefusesKeyframeSelect)
{
	const int before = AppTestPeer::KeyIndex(app());
	EXPECT_FALSE(h.Locked([&] { return app().SelectKeyframe(ctx(), before + 1); }));
	EXPECT_EQ(AppTestPeer::KeyIndex(app()), before);
}

TEST_P(PassiveViewer, PassiveRefusesFileDialogs)
{
	for (int kind = App::FileDialog_Load; kind < App::NumFileDialogs; ++kind) {
		EXPECT_FALSE(h.Locked([&] { return app().OpenFileDialog(ctx(), static_cast<App::FileDialog>(kind)); }))
		    << "dialog " << kind;
		EXPECT_EQ(AppTestPeer::OpenDialog(app()), App::FileDialog_None) << "dialog " << kind;
	}
	const mjtNum before = h.Locked([&] { return AppTestPeer::Time(app()); });
	h.NativeFrames(3);
	const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
	while (h.Locked([&] { return AppTestPeer::Time(app()); }) == before && std::chrono::steady_clock::now() < deadline) {
		h.NativeFrame();
	}
	EXPECT_GT(h.Locked([&] { return AppTestPeer::Time(app()); }), before) << "physics did not pause for a dialog";
}

TEST_P(PassiveViewer, PassiveRefusesConfigWrites)
{
	ASSERT_FALSE(fs::exists(h.ini));
	EXPECT_FALSE(h.Locked([&] { return app().SaveConfig(ctx()); }));
	EXPECT_FALSE(h.Locked([&] { return app().ResetConfig(ctx()); }));
	EXPECT_FALSE(fs::exists(h.ini));
	// Each write path below is checked on its own.
	fs::remove(h.ini);

	// Dear ImGui asks for the automatic save once its 5 s ini saving timer runs out after a layout change.
	const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(6500);
	while (std::chrono::steady_clock::now() < until) {
		if (GetParam() == Acting::kWeb) {
			h.WebFrame();
		} else {
			h.NativeFrame();
		}
	}
	EXPECT_FALSE(fs::exists(h.ini)) << "automatic settings save";
	if (GetParam() == Acting::kPassiveNative) {
		fs::remove(h.ini);
		h.app.reset();
		EXPECT_FALSE(fs::exists(h.ini)) << "save on exit";
	}
}

TEST_P(PassiveViewer, PassiveRefusesModelLoad)
{
	const std::uint64_t before = AppTestPeer::ModelChange(app());
	EXPECT_FALSE(h.Locked([&] { return app().RequestModelLoad(ctx(), TEST_MODEL_FILE); }));
	EXPECT_FALSE(h.Locked([&] { return app().RequestModelReload(ctx()); }));
	EXPECT_FALSE(AppTestPeer::LoadPending(app()));
	EXPECT_FALSE(AppTestPeer::ReloadPending(app()));
	h.NativeFrames(3);
	EXPECT_EQ(AppTestPeer::ModelChange(app()), before);
}

TEST_P(PassiveViewer, PassiveRefusesReloadWorld)
{
	EXPECT_FALSE(h.Locked([&] { return app().RequestReloadWorld(ctx()); }));
	EXPECT_EQ(h.reload_world_calls.load(), 0) << "a Passive viewer never reaches the host";
}

TEST_P(PassiveViewer, PassiveRefusesModelSave)
{
	const fs::path xml = h.dir / "saved.xml";
	const fs::path mjb = h.dir / "saved.mjb";
	EXPECT_FALSE(h.Locked([&] { return app().SaveModel(ctx(), xml.string(), App::ModelFormat::kXml); }));
	EXPECT_FALSE(h.Locked([&] { return app().SaveModel(ctx(), mjb.string(), App::ModelFormat::kMjb); }));
	EXPECT_FALSE(fs::exists(xml));
	EXPECT_FALSE(fs::exists(mjb));
}

TEST_P(PassiveViewer, PassiveRefusesSpecEditorRecompile)
{
	const std::uint64_t before = AppTestPeer::ModelChange(app());
	EXPECT_FALSE(h.Locked([&] { return app().RequestRecompile(ctx()); }));
	EXPECT_FALSE(AppTestPeer::RecompilePending(app()));
	h.NativeFrames(3);
	EXPECT_EQ(AppTestPeer::ModelChange(app()), before);
}

// Pauses the simulation and waits until the physics thread has stopped stepping.
mjtNum PauseAndSettle(Harness &h)
{
	h.Locked([&] { AppTestPeer::Pause(*h.app); });
	mjtNum time = h.Locked([&] { return AppTestPeer::Time(*h.app); });
	for (int i = 0; i < 50; ++i) {
		h.NativeFrame();
		std::this_thread::sleep_for(std::chrono::milliseconds(10));
		const mjtNum now = h.Locked([&] { return AppTestPeer::Time(*h.app); });
		if (now == time && i >= 5) {
			break;
		}
		time = now;
	}
	return time;
}

// Runs native frames for a while, so the physics thread gets every chance to take a pending single step.
void LetPhysicsRun(Harness &h)
{
	for (int i = 0; i < 20; ++i) {
		h.NativeFrame();
		std::this_thread::sleep_for(std::chrono::milliseconds(10));
	}
}

TEST_P(PassiveViewer, PassiveRefusesSingleStep)
{
	const mjtNum paused = PauseAndSettle(h);
	EXPECT_FALSE(h.Locked([&] { return app().RequestSingleStep(ctx()); }));
	LetPhysicsRun(h);
	EXPECT_EQ(h.Locked([&] { return AppTestPeer::Time(app()); }), paused);
}

INSTANTIATE_TEST_SUITE_P(StudioViewerUiContext, PassiveViewer, ::testing::Values(Acting::kPassiveNative, Acting::kWeb),
                         [](const ::testing::TestParamInfo<Acting> &info) {
	                         return info.param == Acting::kWeb ? std::string("Web") : std::string("PassiveNative");
                         });

TEST(StudioViewerUiContext, ActiveNativeSingleSteps)
{
	Harness h;
	h.Start(/*native_active=*/true);
	const mjtNum paused = PauseAndSettle(h);
	EXPECT_TRUE(h.Locked([&] { return h.app->RequestSingleStep(h.app->native_ui_context()); }));
	LetPhysicsRun(h);
	EXPECT_GT(h.Locked([&] { return AppTestPeer::Time(*h.app); }), paused);
	LetPhysicsRun(h);
	const mjtNum after = h.Locked([&] { return AppTestPeer::Time(*h.app); });
	LetPhysicsRun(h);
	EXPECT_EQ(h.Locked([&] { return AppTestPeer::Time(*h.app); }), after) << "one step, then paused again";
}

TEST(StudioViewerUiContext, ActiveNativeReloadWorldHandsOffToTheHost)
{
	Harness h;
	h.Start(/*native_active=*/true);
	EXPECT_TRUE(h.app->ReloadWorldAvailable());
	EXPECT_TRUE(h.Locked([&] { return h.app->RequestReloadWorld(h.app->native_ui_context()); }));
	EXPECT_EQ(h.reload_world_calls.load(), 1);
}

TEST(StudioViewerUiContext, ReloadWorldHostFailureReachesTheLoadErrorBanner)
{
	Harness h;
	h.Start(/*native_active=*/true);
	h.reload_world_error = "world file does not parse";
	EXPECT_TRUE(h.Locked([&] { return h.app->RequestReloadWorld(h.app->native_ui_context()); }));
	EXPECT_TRUE(h.app->load_error().empty()) << "shown by the UI thread, not by the reporting thread";
	h.NativeFrames(2);
	EXPECT_EQ(h.app->load_error(), h.reload_world_error);
}

TEST(StudioViewerUiContext, ReloadWorldNeedsADescriptionBundleSession)
{
	Harness h;
	h.Start(/*native_active=*/true);
	h.reload_world_available = false;
	EXPECT_FALSE(h.app->ReloadWorldAvailable());
	EXPECT_FALSE(h.Locked([&] { return h.app->RequestReloadWorld(h.app->native_ui_context()); }));
	EXPECT_EQ(h.reload_world_calls.load(), 0);
}

// The menu is one BuildUi for native and Web: the label and its Active gate live in one place in app.cc.
TEST(StudioViewerUiContext, ReloadWorldMenuItemIsGatedOnActiveAndSession)
{
	std::ifstream in(TEST_APP_SOURCE);
	ASSERT_TRUE(in) << TEST_APP_SOURCE;
	const std::string src((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
	const std::size_t item = src.find("MenuItem(\"Reload world\"");
	ASSERT_NE(src.find("\"Reload\", \"Ctrl+L\""), std::string::npos);
	ASSERT_NE(item, std::string::npos) << "Reload world menu item";
	const std::size_t begin = src.rfind("BeginDisabled(", item);
	ASSERT_NE(begin, std::string::npos);
	const std::string gate = src.substr(begin, item - begin);
	EXPECT_NE(gate.find("MutationAllowed(ctx.may_mutate)"), std::string::npos) << gate;
	EXPECT_NE(gate.find("ReloadWorldAvailable()"), std::string::npos) << gate;
	EXPECT_NE(src.find("RequestReloadWorld(ctx)", item), std::string::npos);
}

// Host files, the host's main loop and the native window are never a Web viewer's, whatever its role: an allowing
// Web guard (as an Active Web viewer would have) must not reach them.
TEST(StudioViewerUiContext, WebRefusedHostActionsEvenWhenGuardAllows)
{
	Harness h;
	h.Start(/*native_active=*/true);
	h.web_allowed = true;
	h.StartPort();
	h.WebFrame();

	const int threads = AppTestPeer::ThreadCount(*h.app);
	ASSERT_TRUE(h.Locked([&] { return h.app->SetThreadCount(h.web, threads + 1); }))
	    << "the Web guard allows shared-state actions";

	EXPECT_FALSE(h.Locked([&] { return h.app->RequestWindowClose(h.web); }));
	EXPECT_FALSE(h.Locked([&] { return h.app->RequestQuit(h.web); }));
	EXPECT_FALSE(AppTestPeer::ShouldExit(*h.app));
	for (int kind = App::FileDialog_Load; kind < App::NumFileDialogs; ++kind) {
		EXPECT_FALSE(h.Locked([&] { return h.app->OpenFileDialog(h.web, static_cast<App::FileDialog>(kind)); }))
		    << "dialog " << kind;
		EXPECT_EQ(AppTestPeer::OpenDialog(*h.app), App::FileDialog_None) << "dialog " << kind;
	}
	ASSERT_FALSE(fs::exists(h.ini));
	EXPECT_FALSE(h.Locked([&] { return h.app->SaveConfig(h.web); }));
	EXPECT_FALSE(h.Locked([&] { return h.app->ResetConfig(h.web); }));
	EXPECT_FALSE(fs::exists(h.ini));
	const fs::path xml = h.dir / "saved.xml";
	const fs::path mjb = h.dir / "saved.mjb";
	EXPECT_FALSE(h.Locked([&] { return h.app->SaveModel(h.web, xml.string(), App::ModelFormat::kXml); }));
	EXPECT_FALSE(h.Locked([&] { return h.app->SaveModel(h.web, mjb.string(), App::ModelFormat::kMjb); }));
	EXPECT_FALSE(fs::exists(xml));
	EXPECT_FALSE(fs::exists(mjb));

	// Dear ImGui asks for the automatic save once its 5 s ini saving timer runs out after a layout change.
	const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(6500);
	while (std::chrono::steady_clock::now() < until) {
		h.WebFrame();
	}
	EXPECT_FALSE(fs::exists(h.ini)) << "automatic settings save";
	EXPECT_TRUE(h.NativeFrame()) << "the main loop keeps running";
}

// A host file dialog opened by the native viewer belongs to the native window. Opening its popup copies the last
// path into the dialog's file name, so a Web frame that drew it would show here.
TEST(StudioViewerUiContext, WebFrameNeverDrawsFileDialog)
{
	Harness h;
	h.Start(/*native_active=*/true);
	h.web_allowed = true;
	h.StartPort();
	h.WebFrame();

	h.Locked([&] { AppTestPeer::OpenDialogAsNative(*h.app, App::FileDialog_PrintModel, "/nonexistent/model.txt"); });
	for (int i = 0; i < 3; ++i) {
		h.WebFrame();
	}
	EXPECT_EQ(AppTestPeer::OpenDialog(*h.app), App::FileDialog_PrintModel);
	EXPECT_EQ(AppTestPeer::DialogFilename(*h.app), "");
	h.Locked([&] { AppTestPeer::CloseDialog(*h.app); });
}

TEST(StudioViewerUiContext, WebThemeMatchesNativeDefault)
{
	Harness h;
	h.Start(/*native_active=*/true);
	ASSERT_FALSE(fs::exists(h.ini)) << "the native theme is the default";
	EXPECT_EQ(*h.web.theme, *h.app->native_ui_context().theme);
}

TEST(StudioViewerUiContext, WebFrameLeavesNativeTimersUnchanged)
{
	Harness h;
	h.Start(/*native_active=*/true);
	h.StartPort();
	h.NativeFrame();
	const std::vector<int> before = h.Locked([&] { return AppTestPeer::TimerCounts(*h.app); });
	const int steps_before        = h.Locked([&] { return AppTestPeer::SimTimerCount(*h.app); });
	const auto deadline           = std::chrono::steady_clock::now() + std::chrono::seconds(5);
	while (h.Locked([&] { return AppTestPeer::SimTimerCount(*h.app); }) == steps_before &&
	       std::chrono::steady_clock::now() < deadline) {
		std::this_thread::sleep_for(std::chrono::milliseconds(5));
	}
	ASSERT_NE(h.Locked([&] { return AppTestPeer::SimTimerCount(*h.app); }), steps_before) << "physics steps";
	for (int i = 0; i < 3; ++i) {
		h.WebFrame();
	}
	EXPECT_EQ(h.Locked([&] { return AppTestPeer::TimerCounts(*h.app); }), before);
}

// The native viewer keeps its camera across recompiles (every ROS spawn or delete) and resets it on a model load;
// a Web viewer's camera does the same. Selection and perturb reset on every model change.
TEST(StudioViewerUiContext, WebCameraResetsWhereNativeDoes)
{
	Harness h;
	h.Start(/*native_active=*/true);
	h.StartPort();
	h.WebFrame();

	const int body = h.Locked([&] { return AppTestPeer::BodyId(*h.app, "base_link"); });
	ASSERT_GT(body, 0);
	auto move_web_camera = [&] {
		h.Locked([&] {
			h.web.camera->lookat[0] = 12.5;
			h.web.camera->distance  = 7.25;
			h.web.perturb->select   = body;
		});
	};

	move_web_camera();
	ASSERT_TRUE(h.Locked([&] { return h.app->RequestRecompile(h.app->native_ui_context()); }));
	const std::uint64_t before = AppTestPeer::ModelChange(*h.app);
	h.NativeFrames(2);
	ASSERT_GT(AppTestPeer::ModelChange(*h.app), before) << "the recompile ran";
	h.WebFrame();
	h.Locked([&] {
		EXPECT_EQ(h.web.camera->lookat[0], 12.5) << "recompile keeps the camera";
		EXPECT_EQ(h.web.camera->distance, 7.25);
		EXPECT_EQ(h.web.perturb->select, 0) << "recompile resets the perturb";
	});

	move_web_camera();
	ASSERT_TRUE(h.Locked([&] { return h.app->RequestModelLoad(h.app->native_ui_context(), TEST_MODEL_FILE); }));
	const std::uint64_t before_load = AppTestPeer::ModelChange(*h.app);
	h.NativeFrames(2);
	ASSERT_GT(AppTestPeer::ModelChange(*h.app), before_load) << "the load ran";
	h.WebFrame();
	h.Locked([&] {
		EXPECT_NE(h.web.camera->lookat[0], 12.5) << "a model load resets the camera";
		EXPECT_EQ(h.web.perturb->select, 0);
	});
}

TEST(StudioViewerUiContext, HostNumMjThreadsOverridesIni)
{
	Harness h;
	h.native_allowed = true;
	mujoco::studio::RegisterProviders();
	App::Config config;
	config.width          = 640;
	config.height         = 480;
	config.ini_path       = h.ini.string();
	config.gfx_mode       = mujoco::studio::GraphicsMode::FilamentVulkanSoftware;
	config.hide_window    = true;
	config.may_mutate     = [&] { return h.native_allowed.load(); };
	config.viewer_role    = [&] { return ViewerRoleStatus{ .active = h.native_allowed.load(), .slot_vacant = false }; };
	config.num_mj_threads = 4;
	h.app                 = std::make_unique<App>(std::move(config));
	const int available   = std::max(0, static_cast<int>(std::thread::hardware_concurrency()) - 1);
	const int expected    = available >= 4 ? 4 : (available >= 2 ? available : 0);
	EXPECT_EQ(AppTestPeer::ThreadCount(*h.app), expected);
	EXPECT_TRUE(AppTestPeer::ThreadPoolUpdatePending(*h.app));
}

// Every no-visible-UI mode resolves to the one no-display tier; a display-backed OpenGL mode stays visible.
TEST(StudioViewerUiContext, HeadlessGraphicsModesResolveToVulkanSoftware)
{
	using mujoco::studio::GraphicsMode;
	for (const char *name : { "vulkan_software", "opengl_headless", "opengl_software" }) {
		const GraphicsMode mode = mujoco::studio::GraphicsModeFromString(name, GraphicsMode::FilamentOpenGl);
		EXPECT_EQ(mode, GraphicsMode::FilamentVulkanSoftware) << name;
		EXPECT_TRUE(mujoco::studio::IsHeadless(mode)) << name;
		EXPECT_TRUE(mujoco::studio::IsSoftware(mode)) << name;
		EXPECT_TRUE(mujoco::studio::IsVulkan(mode)) << name;
	}
	EXPECT_EQ(mujoco::studio::GraphicsModeToString(GraphicsMode::FilamentVulkanSoftware), "vulkan_software");
	EXPECT_FALSE(mujoco::studio::IsHeadless(GraphicsMode::FilamentOpenGl));
	EXPECT_FALSE(mujoco::studio::IsHeadless(GraphicsMode::FilamentVulkan));
}

// Fail-loud guarantees of a host without a render backend: a visible mode is refused before any window exists, and no
// image is ever handed out. None of this needs a display or a Vulkan driver.
TEST(StudioViewerUiContext, NoRenderBackendRefusesVisibleGraphicsModeInApp)
{
	Harness h;
	mujoco::studio::RegisterProviders();
	for (const auto mode :
	     { mujoco::studio::GraphicsMode::FilamentOpenGl, mujoco::studio::GraphicsMode::FilamentVulkan }) {
		App::Config config;
		config.width          = 640;
		config.height         = 480;
		config.ini_path       = h.ini.string();
		config.gfx_mode       = mode;
		config.hide_window    = false;
		config.render_backend = false;
		EXPECT_THROW(App app(std::move(config)), std::invalid_argument) << mujoco::studio::GraphicsModeToString(mode);
	}
}

TEST(StudioViewerUiContext, NoRenderBackendRefusesVisibleGraphicsModeInLaunchStudio)
{
	ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0);
	mujoco::studio::LauncherConfig config;
	config.window_width   = 320;
	config.window_height  = 240;
	config.model_file     = TEST_MODEL_FILE;
	config.gfx_mode       = "opengl";
	config.may_mutate     = [] { return false; };
	config.viewer_role    = PassiveRole;
	config.render_backend = false;
	char arg0[]           = "studio_viewer_ui_context_test";
	char *argv[]          = { arg0, nullptr };
	EXPECT_THROW(mujoco::studio::LaunchStudio(1, argv, config), std::invalid_argument);
}

TEST(StudioViewerUiContext, RenderToTextureThrowsWithoutRenderBackend)
{
	Harness h;
	mujoco::studio::RegisterProviders();
	App::Config config;
	config.width          = 640;
	config.height         = 480;
	config.ini_path       = h.ini.string();
	config.gfx_mode       = mujoco::studio::GraphicsMode::FilamentVulkanSoftware;
	config.hide_window    = true;
	config.render_backend = false;
	App app(std::move(config));
	mjvCamera camera;
	mjv_defaultCamera(&camera);
	EXPECT_THROW(AppTestPeer::RenderToTexture(app, &camera, 8, 8), std::logic_error);
}

// A headless mode hides the native window, so the menu that picked it would vanish with no way back.
TEST(StudioViewerUiContext, GraphicsModeMenuNeverOffersAModeThatHidesTheWindow)
{
	using mujoco::studio::GraphicsMode;
	EXPECT_TRUE(mujoco::studio::GraphicsModeOfferedInVisibleMenu(GraphicsMode::FilamentOpenGl));
	EXPECT_TRUE(mujoco::studio::GraphicsModeOfferedInVisibleMenu(GraphicsMode::FilamentVulkan));
	EXPECT_FALSE(mujoco::studio::GraphicsModeOfferedInVisibleMenu(GraphicsMode::FilamentVulkanSoftware));
	EXPECT_FALSE(mujoco::studio::GraphicsModeOfferedInVisibleMenu(GraphicsMode::FilamentWebGl));

	// The menu must route every entry through that predicate.
	std::ifstream in(TEST_APP_SOURCE);
	ASSERT_TRUE(in) << TEST_APP_SOURCE;
	const std::string src((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
	const std::size_t menu = src.find("BeginMenu(\"Graphics Mode (Experimental)\")");
	ASSERT_NE(menu, std::string::npos);
	const std::size_t end = src.find("EndMenu()", menu);
	ASSERT_NE(end, std::string::npos);
	const std::string body = src.substr(menu, end - menu);
	EXPECT_NE(body.find("GraphicsModeOfferedInVisibleMenu"), std::string::npos);
	EXPECT_EQ(body.find("\"Filament Vulkan Software\""), std::string::npos);
}

TEST(StudioViewerUiContext, HeadlessWindowStaysHiddenAfterPresent)
{
	Harness h;
	h.native_allowed = true;
	mujoco::studio::RegisterProviders();
	App::Config config;
	config.width    = 640;
	config.height   = 480;
	config.ini_path = h.ini.string();
	config.gfx_mode = mujoco::studio::GraphicsMode::FilamentVulkanSoftware;
	// Headless must stay hidden even when hide_window is left false (B: headless ⇒ no UI).
	config.hide_window = false;
	config.may_mutate  = [&] { return h.native_allowed.load(); };
	config.viewer_role = [&] { return ViewerRoleStatus{ .active = h.native_allowed.load(), .slot_vacant = false }; };
	h.app              = std::make_unique<App>(std::move(config));
	h.app->LoadModelFromFile(TEST_MODEL_FILE);
	ASSERT_FALSE(h.app->load_failed()) << h.app->load_error();
	EXPECT_TRUE(AppTestPeer::SdlWindowHidden(*h.app)) << "headless create must set SDL_WINDOW_HIDDEN";
	h.NativeFrames(3);
	EXPECT_TRUE(AppTestPeer::SdlWindowHidden(*h.app)) << "Present must not map a headless window";
}

TEST(StudioViewerUiContext, PassiveNativeIgnoresWindowClose)
{
	{
		Harness h;
		h.Start(/*native_active=*/false);
		EXPECT_FALSE(h.Locked([&] { return h.app->RequestWindowClose(h.app->native_ui_context()); }));
		EXPECT_FALSE(AppTestPeer::ShouldExit(*h.app));
		EXPECT_TRUE(h.NativeFrame()) << "the main loop keeps running";
	}

	// SDL_QUIT (here from SIGINT) still ends the loop of a Passive native viewer.
	ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0);
	mujoco::studio::LauncherConfig config;
	config.window_width  = 320;
	config.window_height = 240;
	config.model_file    = TEST_MODEL_FILE;
	config.gfx_mode      = "opengl_headless";
	config.may_mutate    = [] { return false; };
	config.viewer_role   = PassiveRole;
	config.on_app_ready  = [](mujoco::studio::SimControl &) { kill(getpid(), SIGINT); };
	char arg0[]          = "studio_viewer_ui_context_test";
	char *argv[]         = { arg0, nullptr };
	EXPECT_EQ(mujoco::studio::LaunchStudio(1, argv, config), 0);
}

// The launcher tells the embedder whether the native window will show a UI once gfx mode and hide_window settled.
TEST(StudioViewerUiContext, LauncherReportsNativeUiVisibilityAfterGfxSettles)
{
	ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0);
	mujoco::studio::LauncherConfig config;
	config.window_width         = 320;
	config.window_height        = 240;
	config.model_file           = TEST_MODEL_FILE;
	config.gfx_mode             = "opengl_headless";
	config.may_mutate           = [] { return false; };
	config.viewer_role          = PassiveRole;
	int settled_calls           = 0;
	bool settled_visible        = true;
	bool app_ready              = false;
	bool settled_first          = false;
	config.on_native_ui_settled = [&](bool visible) {
		++settled_calls;
		settled_visible = visible;
		settled_first   = !app_ready;
	};
	config.on_app_ready = [&](mujoco::studio::SimControl &) {
		app_ready = true;
		kill(getpid(), SIGINT);
	};
	char arg0[]  = "studio_viewer_ui_context_test";
	char *argv[] = { arg0, nullptr };
	EXPECT_EQ(mujoco::studio::LaunchStudio(1, argv, config), 0);
	EXPECT_EQ(settled_calls, 1);
	EXPECT_FALSE(settled_visible) << "a headless host has no native UI";
	EXPECT_TRUE(settled_first) << "before the App runs";
}

// Physical consequence: a perturbation moves bodies. The step applies the perturb of whoever holds Active, under that
// viewer's live guard, and nothing for anyone else.
TEST(StudioViewerUiContext, WebActivePerturbAppliesForceUnderLease)
{
	Harness h;
	h.Start(/*native_active=*/false);
	h.web_allowed = true;
	h.web_active  = true;
	h.StartPort();
	h.WebFrame();
	h.PublishActive(ViewerUiContext::Host::kWeb);

	const int body = h.Locked([&] { return AppTestPeer::BodyId(*h.app, "base_link"); });
	ASSERT_GT(body, 0);
	h.Locked([&] { h.web.perturb->select = body; });

	const Harness::Drag drag = h.WebCtrlDrag();
	EXPECT_TRUE(drag.web_perturb_active) << "the drag must reach the Web viewer's own perturb";
	EXPECT_TRUE(drag.force_seen) << "an Active Web viewer's drag must push the body";
	h.Locked([&] { EXPECT_EQ(h.app->native_ui_context().perturb->active, 0) << "no second perturb copy"; });
}

TEST(StudioViewerUiContext, WebPerturbDeniedClearsForce)
{
	Harness h;
	h.Start(/*native_active=*/true);
	h.StartPort();
	h.WebFrame();
	const int body = h.Locked([&] { return AppTestPeer::BodyId(*h.app, "base_link"); });
	ASSERT_GT(body, 0);

	// A Web viewer that no longer holds the lease while still published as the source: the guard is asked live.
	h.PublishActive(ViewerUiContext::Host::kWeb);
	h.Locked([&] { AppTestPeer::ArmPerturb(*h.app, h.web.perturb, body); });
	EXPECT_FALSE(h.ForceSeenOver(std::chrono::milliseconds(150))) << "a denied Web viewer pushed a body";
	h.Locked([&] {
		EXPECT_EQ(h.web.perturb->active, 0) << "a denied perturb must not replay on a later grant";
		EXPECT_EQ(h.web.perturb->active2, 0);
	});

	// Positive control: the same arming pushes the body once the Web viewer is granted, so the silence above is the
	// guard's doing, not a stalled physics thread.
	h.native_allowed = false;
	h.web_allowed    = true;
	h.web_active     = true;
	h.Locked([&] { AppTestPeer::ArmPerturb(*h.app, h.web.perturb, body); });
	EXPECT_TRUE(h.ForceSeenOver(std::chrono::milliseconds(150))) << "a granted Web viewer must push the body";
	h.Locked([&] {
		h.web.perturb->active  = 0;
		h.web.perturb->active2 = 0;
	});
	h.web_allowed = false;
	h.web_active  = false;

	// A Passive Web drag never arms a perturb, whoever the published source is.
	h.PublishActive(ViewerUiContext::Host::kNative);
	h.Locked([&] { h.web.perturb->select = body; });
	const Harness::Drag drag = h.WebCtrlDrag();
	EXPECT_FALSE(drag.web_perturb_active) << "a Passive viewer must not arm a perturbation";
	EXPECT_FALSE(drag.force_seen);
}

TEST(StudioViewerUiContext, NativeActiveStillAppliesNativePerturb)
{
	Harness h;
	h.Start(/*native_active=*/true);
	const int body = h.Locked([&] { return AppTestPeer::BodyId(*h.app, "base_link"); });
	ASSERT_GT(body, 0);

	// Nothing published yet (a host without Web viewers): the native perturb applies.
	h.Locked([&] { AppTestPeer::ArmPerturb(*h.app, h.app->native_ui_context().perturb, body); });
	EXPECT_TRUE(h.ForceSeenOver(std::chrono::milliseconds(150)));

	// Published native Active: the same.
	h.Locked([&] { h.app->native_ui_context().perturb->active = 0; });
	h.PublishActive(ViewerUiContext::Host::kNative);
	h.Locked([&] { AppTestPeer::ArmPerturb(*h.app, h.app->native_ui_context().perturb, body); });
	EXPECT_TRUE(h.ForceSeenOver(std::chrono::milliseconds(150)));
}

TEST(StudioViewerUiContext, VacantActiveAppliesNoPerturb)
{
	Harness h;
	h.Start(/*native_active=*/true);
	h.StartPort();
	h.WebFrame();
	const int body = h.Locked([&] { return AppTestPeer::BodyId(*h.app, "base_link"); });
	ASSERT_GT(body, 0);

	h.PublishActive(std::nullopt);
	h.Locked([&] {
		AppTestPeer::ArmPerturb(*h.app, h.app->native_ui_context().perturb, body);
		AppTestPeer::ArmPerturb(*h.app, h.web.perturb, body);
	});
	EXPECT_FALSE(h.ForceSeenOver(std::chrono::milliseconds(150))) << "a vacant slot must apply no perturbation";
	h.Locked([&] { EXPECT_EQ(h.app->native_ui_context().perturb->active, 0) << "the native drag is dropped too"; });

	// Positive control: once a viewer is the published source the same arming pushes the body, so the silence above is
	// the vacant slot's doing, not a stalled physics thread.
	h.PublishActive(ViewerUiContext::Host::kNative);
	h.Locked([&] { AppTestPeer::ArmPerturb(*h.app, h.app->native_ui_context().perturb, body); });
	EXPECT_TRUE(h.ForceSeenOver(std::chrono::milliseconds(150))) << "a published Active viewer must push the body";
}

// Demotion by a Native steal: the Web force stops at once (the stale source is denied by its live guard), no Web
// perturb survives to replay, the Web `/state` follows Native, and Native's own perturb then applies.
TEST(StudioViewerUiContext, NativeStealStopsWebPerturbAndPayloadFollowsNative)
{
	Harness h;
	h.Start(/*native_active=*/false);
	h.web_allowed = true;
	h.web_active  = true;
	h.StartPort();
	h.WebFrame();
	h.PublishActive(ViewerUiContext::Host::kWeb);
	const int body = h.Locked([&] { return AppTestPeer::BodyId(*h.app, "base_link"); });
	ASSERT_GT(body, 0);
	h.Locked([&] { h.web.perturb->select = body; });

	const Harness::Drag before = h.WebCtrlDrag();
	ASSERT_TRUE(before.force_seen) << "precondition: the Web Active drag pushes the body";

	// Native steals Active; the launcher has not republished yet.
	h.native_allowed = true;
	h.web_allowed    = false;
	h.web_active     = false;
	EXPECT_FALSE(h.ForceSeenOver(std::chrono::milliseconds(100))) << "the demoted Web viewer kept pushing";
	h.Locked([&] { EXPECT_EQ(h.web.perturb->active, 0); });

	// Its held drag keeps arriving but arms nothing.
	const Harness::Drag after = h.WebCtrlDrag(10);
	EXPECT_FALSE(after.web_perturb_active);
	EXPECT_FALSE(after.force_seen);

	// The next launcher iteration: the /state viz source and the physics source are the same Native context.
	h.PublishActive(ViewerUiContext::Host::kNative);
	ViewerUiContext &native = h.app->native_ui_context();
	EXPECT_EQ(mujoco::studio::ResolveActiveContext(ViewerUiContext::Host::kNative, native, &h.web), &native);
	EXPECT_FALSE(h.ForceSeenOver(std::chrono::milliseconds(100)));
	h.Locked([&] { AppTestPeer::ArmPerturb(*h.app, native.perturb, body); });
	EXPECT_TRUE(h.ForceSeenOver(std::chrono::milliseconds(150))) << "Native's own perturb applies after the steal";
	h.Locked([&] { EXPECT_EQ(h.web.perturb->active, 0); });
}

// The Web perturb is reset lazily by the next Web frame, so physics can meet one that names a body the (swapped) model
// no longer has. Out-of-range ids must never reach mjv_applyPerturb*.
TEST(StudioViewerUiContext, StaleWebSelectAfterModelSwapAppliesNoForce)
{
	Harness h;
	h.Start(/*native_active=*/false);
	h.web_allowed = true;
	h.web_active  = true;
	h.StartPort();
	h.WebFrame();
	h.PublishActive(ViewerUiContext::Host::kWeb);
	const int body = h.Locked([&] { return AppTestPeer::BodyId(*h.app, "base_link"); });
	ASSERT_GT(body, 0);

	// No Web frame runs from here on, so only the step's own check can catch it.
	h.Locked([&] {
		AppTestPeer::ArmPerturb(*h.app, h.web.perturb, body);
		h.web.perturb->select = AppTestPeer::BodyCount(*h.app) + 3;
	});
	EXPECT_FALSE(h.ForceSeenOver(std::chrono::milliseconds(150))) << "a stale select pushed a body";
	h.Locked([&] {
		EXPECT_EQ(h.web.perturb->active, 0);
		EXPECT_EQ(h.web.perturb->select, 0) << "the stale perturb is reset, not kept";
	});

	// A stale flex id is as bad as a stale body id.
	h.Locked([&] {
		AppTestPeer::ArmPerturb(*h.app, h.web.perturb, body);
		h.web.perturb->flexselect = 1000;
	});
	EXPECT_FALSE(h.ForceSeenOver(std::chrono::milliseconds(150)));
	h.Locked([&] { EXPECT_EQ(h.web.perturb->active, 0); });

	// A valid perturb still applies afterwards.
	h.Locked([&] { AppTestPeer::ArmPerturb(*h.app, h.web.perturb, body); });
	EXPECT_TRUE(h.ForceSeenOver(std::chrono::milliseconds(150)));
}

// Changing the source disarms the outgoing viewer's drag at once, whatever the step timing: the next launcher
// iteration may republish before any step ran.
TEST(StudioViewerUiContext, ChangingActiveSourceDisarmsTheOutgoingPerturb)
{
	Harness h;
	h.Start(/*native_active=*/false);
	h.web_allowed = true;
	h.web_active  = true;
	h.StartPort();
	h.WebFrame();
	const int body = h.Locked([&] { return AppTestPeer::BodyId(*h.app, "base_link"); });
	ASSERT_GT(body, 0);
	ViewerUiContext &native = h.app->native_ui_context();

	// Web out, Native in: hold the physics lock so no step can run between arming and the republish.
	h.PublishActive(ViewerUiContext::Host::kWeb);
	{
		std::lock_guard<std::mutex> hold(AppTestPeer::PhysicsMutex(*h.app));
		AppTestPeer::ArmPerturb(*h.app, h.web.perturb, body);
		h.web.perturb->active2 = mjPERT_TRANSLATE;
	}
	ASSERT_NE(h.Locked([&] { return h.web.perturb->active; }), 0) << "no step ran yet: precondition";
	// The guards are never consulted by the swap itself, so allow both to prove the clear is not the deny path.
	h.native_allowed = true;
	h.PublishActive(ViewerUiContext::Host::kNative);
	h.Locked([&] {
		EXPECT_EQ(h.web.perturb->active, 0);
		EXPECT_EQ(h.web.perturb->active2, 0);
	});

	// Native out, Web in: the native drag must not stay armed either.
	h.Locked([&] { AppTestPeer::ArmPerturb(*h.app, native.perturb, body); });
	h.PublishActive(ViewerUiContext::Host::kWeb);
	h.Locked([&] {
		EXPECT_EQ(native.perturb->active, 0) << "native stayed armed after Web took over";
		EXPECT_EQ(native.perturb->active2, 0);
	});

	// Republishing the same source leaves a live drag alone.
	h.Locked([&] { AppTestPeer::ArmPerturb(*h.app, h.web.perturb, body); });
	h.PublishActive(ViewerUiContext::Host::kWeb);
	h.Locked([&] { EXPECT_NE(h.web.perturb->active, 0); });
}

// While the viewer's browser moves the camera itself (the Active holder), the host's own mouse and key handling leaves
// the camera alone; otherwise the same input moves it, so the two never move it twice.
TEST(StudioViewerUiContext, ClientDrivenWebCameraIgnoresHostMouseAndKeys)
{
	Harness h;
	h.Start(/*native_active=*/true);
	h.StartPort();
	h.WebFrame();

	const float x = kScreenWidth / 2.0f;
	const float y = kScreenHeight / 2.0f;
	auto drag     = [&](bool client_moves) {
      h.Locked([&] {
         h.web.client_moves_camera = client_moves;
         h.web.camera_idx          = mujoco::studio::kTumbleCameraIdx;
      });
      const double before = h.Locked([&] { return h.web.camera->azimuth; });
      h.WebFrame({ .mouse_x = x, .mouse_y = y });
      h.WebFrame({ .mouse_x = x, .mouse_y = y, .mouse_down = 1 });
      for (int i = 1; i <= 10; ++i) {
         h.WebFrame({ .mouse_x = x + 6.0f * i, .mouse_y = y, .mouse_down = 1 });
      }
      h.WebFrame({ .mouse_x = x + 60.0f, .mouse_y = y });
      return h.Locked([&] { return h.web.camera->azimuth; }) - before;
	};
	EXPECT_EQ(drag(/*client_moves=*/true), 0.0) << "the host orbited a camera its browser moves";
	EXPECT_NE(drag(/*client_moves=*/false), 0.0) << "the drag must orbit the camera when the host moves it";

	auto fly = [&](bool client_moves) {
		h.Locked([&] {
			h.web.client_moves_camera = client_moves;
			h.web.camera_idx          = mujoco::studio::kFreeCameraIdx;
			h.web.camera->type        = mjCAMERA_FREE;
		});
		const double before = h.Locked([&] { return h.web.camera->lookat[0] + h.web.camera->lookat[1]; });
		for (int i = 0; i < 10; ++i) {
			h.WebFrame({ .keys = { ImGuiKey_W } });
		}
		h.WebFrame();
		return h.Locked([&] { return h.web.camera->lookat[0] + h.web.camera->lookat[1]; }) - before;
	};
	EXPECT_EQ(fly(/*client_moves=*/true), 0.0) << "the host flew a camera its browser moves";
	EXPECT_NE(fly(/*client_moves=*/false), 0.0) << "W must fly the fly camera when the host moves it";
}

TEST(StudioViewerUiContext, WebInputLeavesNativeUiStateUnchanged)
{
	Harness h;
	h.Start(/*native_active=*/true);
	h.StartPort();
	h.WebFrame();

	ViewerUiContext &native = h.app->native_ui_context();
	const bool native_hull  = native.vis_options->flags[mjVIS_CONVEXHULL];
	const bool web_hull     = h.web.vis_options->flags[mjVIS_CONVEXHULL];
	ASSERT_FALSE(native.help);
	ASSERT_FALSE(native.info);

	for (ImGuiKey key : { ImGuiKey_F1, ImGuiKey_F2, ImGuiKey_H }) {
		h.WebFrame({ .keys = { key } });
		h.WebFrame();
	}

	// Double-click the base link: the Web camera looks at its middle.
	h.Locked([&] {
		h.web.camera->lookat[0] = 0;
		h.web.camera->lookat[1] = 0;
		h.web.camera->lookat[2] = 0.8;
	});
	const float x = kScreenWidth / 2.0f;
	const float y = kScreenHeight / 2.0f;
	h.WebFrame({ .mouse_x = x, .mouse_y = y });
	h.WebFrame({ .mouse_x = x, .mouse_y = y, .mouse_down = 1 });
	h.WebFrame({ .mouse_x = x, .mouse_y = y });
	h.WebFrame({ .mouse_x = x, .mouse_y = y, .mouse_down = 1 });
	h.WebFrame({ .mouse_x = x, .mouse_y = y });
	h.NativeFrames(2);

	const int base_link = h.Locked([&] { return AppTestPeer::BodyId(*h.app, "base_link"); });
	EXPECT_TRUE(h.web.help);
	EXPECT_TRUE(h.web.info);
	// The Web viewer is Passive here (native is Active): its hotkeys cannot change shared viz options either.
	EXPECT_EQ(static_cast<bool>(h.web.vis_options->flags[mjVIS_CONVEXHULL]), web_hull);
	EXPECT_EQ(h.Locked([&] { return h.web.perturb->select; }), base_link);

	EXPECT_FALSE(native.help);
	EXPECT_FALSE(native.info);
	EXPECT_EQ(static_cast<bool>(native.vis_options->flags[mjVIS_CONVEXHULL]), native_hull);
	EXPECT_EQ(h.Locked([&] { return native.perturb->select; }), 0);
	EXPECT_EQ(native.curr_element, nullptr);
}

TEST(StudioViewerUiContext, WebUiPortKeepsNativeContextsCurrentInterleaved)
{
	RegisterCountingGuiPlugin();
	Harness h;
	h.Start(/*native_active=*/true);
	ASSERT_TRUE(h.app->NativeUiContextsCurrent());
	h.StartPort();
	EXPECT_TRUE(h.app->NativeUiContextsCurrent()) << "after the port is created";

	for (int i = 0; i < 3; ++i) {
		h.WebFrame();
		EXPECT_TRUE(h.app->NativeUiContextsCurrent()) << "after Web frame " << i;
		const int before = gui_plugin_updates;
		h.NativeFrame();
		EXPECT_TRUE(h.app->NativeUiContextsCurrent()) << "after native frame " << i;
		EXPECT_EQ(gui_plugin_updates, before + 1) << "native frame " << i << " still draws";
	}

	EXPECT_THROW(h.app->BuildWebFrame(h.web), std::logic_error) << "outside DriveFrame the native contexts are current";
	ASSERT_TRUE(h.port->PushInput(Encode({})));
	EXPECT_THROW(h.port->DriveFrame([&] { h.app->BuildWebFrame(h.app->native_ui_context()); }), std::logic_error);
	EXPECT_TRUE(h.app->NativeUiContextsCurrent()) << "after a failed Web frame";
	h.NativeFrame();
}

TEST(StudioViewerUiContext, WebUiPortKeepsNativeContextsCurrentNullStart)
{
	// Created while no Dear ImGui context is current, the port must leave none current, so the App's new contexts
	// become the current ones.
	auto port = std::make_unique<WebUiPort>();
	Harness h;
	h.Start(/*native_active=*/true);
	EXPECT_TRUE(h.app->NativeUiContextsCurrent());
	h.StartPort(std::move(port));
	for (int i = 0; i < 3; ++i) {
		h.WebFrame();
		EXPECT_TRUE(h.app->NativeUiContextsCurrent()) << "after Web frame " << i;
		h.NativeFrame();
		EXPECT_TRUE(h.app->NativeUiContextsCurrent()) << "after native frame " << i;
	}
	h.port.reset();
	EXPECT_TRUE(h.app->NativeUiContextsCurrent()) << "after the port is destroyed";
	h.NativeFrame();
}

constexpr char kSpecEditorWindow[] = "Editor (\xEF\x83\x83)";

// An Active Web viewer (native Passive, as on a remote-only host) draws the GuiPlugin windows and the SpecEditor
// through the same code as the native viewer.
TEST(StudioViewerUiContext, ActiveWebFrameRunsGuiPlugins)
{
	RegisterCountingGuiPlugin();
	Harness h;
	h.Start(/*native_active=*/false);
	h.web_allowed = true;
	h.web_active  = true;
	h.StartPort();
	h.WebFrame();
	h.web.editor_panel = true;

	const int before = gui_plugin_updates;
	for (int i = 0; i < 3; ++i) {
		h.WebFrame();
	}
	EXPECT_EQ(gui_plugin_updates, before + 3) << "the plugin window is drawn in every Active Web frame";
	EXPECT_GT(h.WebFrameWindowHeight(kSpecEditorWindow), 0.0f) << "the SpecEditor window is drawn";
}

// Demotion takes the host tooling away on the next frame: the role is read fresh, never cached.
TEST(StudioViewerUiContext, DemotedWebFrameStopsRunningGuiPlugins)
{
	RegisterCountingGuiPlugin();
	Harness h;
	h.Start(/*native_active=*/false);
	h.web_allowed = true;
	h.web_active  = true;
	h.StartPort();
	h.WebFrame();
	const int active_before = gui_plugin_updates;
	h.WebFrame();
	ASSERT_EQ(gui_plugin_updates, active_before + 1);

	h.web_active  = false;
	h.web_allowed = false;
	h.WebFrame();
	h.WebFrame();
	EXPECT_EQ(gui_plugin_updates, active_before + 1);
}

// A Web viewer without Active (role or lease missing) never gets plugin windows or the SpecEditor, even when the
// other half says yes.
TEST(StudioViewerUiContext, PassiveWebFrameStillSkipsGuiPlugins)
{
	RegisterCountingGuiPlugin();
	Harness h;
	h.Start(/*native_active=*/true);
	h.StartPort();
	h.NativeFrame();
	const int after_native = gui_plugin_updates;
	ASSERT_GT(after_native, 0) << "the plugin window is open in the native viewer";

	struct Case
	{
		const char *what;
		bool role_active;
		bool guard_allows;
	};
	for (const Case c :
	     { Case{ "Passive role, guard denies", false, false }, Case{ "Passive role, guard allows", false, true },
	       Case{ "Active role, guard denies", true, false } }) {
		SCOPED_TRACE(c.what);
		h.web_active       = c.role_active;
		h.web_allowed      = c.guard_allows;
		h.web.editor_panel = true;
		for (int i = 0; i < 3; ++i) {
			h.WebFrame();
		}
		EXPECT_EQ(gui_plugin_updates, after_native);
		EXPECT_EQ(h.WebFrameWindowHeight(kSpecEditorWindow), 0.0f);
	}
}

// Unload and Quit pass the host gate for an Active Web viewer only; Unload is applied under that viewer's own lease
// (the native viewer is Passive and would deny it).
TEST(StudioViewerUiContext, ActiveWebAllowsUnloadOrQuitGate)
{
	Harness h;
	h.Start(/*native_active=*/false);
	h.StartPort();
	h.WebFrame();

	// Passive Web, or Active role without the host lease: both refused.
	EXPECT_FALSE(h.Locked([&] { return h.app->RequestUnload(h.web); }));
	h.web_active = true;
	EXPECT_FALSE(h.Locked([&] { return h.app->RequestUnload(h.web); })) << "no lease";
	EXPECT_FALSE(h.Locked([&] { return h.app->RequestQuit(h.web); })) << "no lease";
	h.web_active  = false;
	h.web_allowed = true;
	EXPECT_FALSE(h.Locked([&] { return h.app->RequestQuit(h.web); })) << "Passive role";
	EXPECT_FALSE(AppTestPeer::ShouldExit(*h.app));

	h.web_active      = true;
	const int threads = AppTestPeer::ThreadCount(*h.app);
	EXPECT_TRUE(h.Locked([&] { return h.app->SetThreadCount(h.web, threads + 1); }));
	EXPECT_TRUE(h.Locked([&] { return h.app->SelectKeyframe(h.web, -1); }));
	const std::uint64_t before = AppTestPeer::ModelChange(*h.app);
	EXPECT_TRUE(h.Locked([&] { return h.app->RequestUnload(h.web); }));
	h.NativeFrames(3);
	EXPECT_GT(AppTestPeer::ModelChange(*h.app), before) << "queued Unload applied for Active Web";

	EXPECT_TRUE(h.Locked([&] { return h.app->RequestQuit(h.web); }));
	EXPECT_TRUE(AppTestPeer::ShouldExit(*h.app));
	EXPECT_FALSE(h.Locked([&] { return h.app->RequestWindowClose(h.web); })) << "the native window stays native-only";
}

// An Unload queued by a Web viewer that loses Active before it is applied is dropped, not replayed.
TEST(StudioViewerUiContext, QueuedWebUnloadIsDroppedWhenWebLosesActive)
{
	Harness h;
	h.Start(/*native_active=*/false);
	h.StartPort();
	h.web_allowed              = true;
	h.web_active               = true;
	const std::uint64_t before = AppTestPeer::ModelChange(*h.app);
	ASSERT_TRUE(h.Locked([&] { return h.app->RequestUnload(h.web); }));
	h.web_allowed = false;
	h.NativeFrames(3);
	EXPECT_EQ(AppTestPeer::ModelChange(*h.app), before);
}

// Web never reaches the host's dialogs, screenshot, config file, PiP or Graphics Mode, even when Active. The 3D
// screenshot is client-local in the browser overlay; the host takes no still and never opens zenity.
TEST(StudioViewerUiContext, WebScreenshotDoesNotOpenHostFileDialog)
{
	Harness h;
	h.Start(/*native_active=*/false);
	h.web_allowed = true;
	h.web_active  = true;
	h.StartPort();
	h.WebFrame();

	EXPECT_FALSE(h.Locked([&] { return h.app->OpenFileDialog(h.web, App::FileDialog_SaveScreenshot); }));
	EXPECT_EQ(AppTestPeer::OpenDialog(*h.app), App::FileDialog_None);
	// Ctrl+P is the screenshot shortcut.
	for (int i = 0; i < 2; ++i) {
		h.WebFrame({ .keys = { ImGuiKey_ReservedForModCtrl, ImGuiKey_LeftCtrl, ImGuiKey_P } });
		h.WebFrame();
	}
	EXPECT_EQ(AppTestPeer::OpenDialog(*h.app), App::FileDialog_None);

	std::ifstream in(TEST_APP_SOURCE);
	ASSERT_TRUE(in) << TEST_APP_SOURCE;
	const std::string src((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
	const std::size_t item = src.find("MenuItem(\"Save Screenshot\"");
	ASSERT_NE(item, std::string::npos);
	const std::size_t gate = src.rfind("\n\t\t\tif (", item);
	ASSERT_NE(gate, std::string::npos);
	EXPECT_EQ(src.compare(gate, std::string("\n\t\t\tif (native) {").size(), "\n\t\t\tif (native) {"), 0)
	    << "Save Screenshot is a native-only File menu item";
	EXPECT_NE(src.find("if (native && tmp_.picture_in_picture) {"), std::string::npos) << "PiP is native-only";
	EXPECT_NE(src.find("if (native && ImGui::BeginMenu(\"Graphics Mode (Experimental)\"))"), std::string::npos)
	    << "Graphics Mode is native-only";
}

// Save model from a Web viewer is a browser download of bytes the host serializes: no host file dialog (zenity), no
// file the host user picks, and only an Active Web viewer may ask.
TEST(StudioViewerUiContext, WebSaveModelDoesNotUseHostZenity)
{
	Harness h;
	h.Start(/*native_active=*/false);
	h.web_allowed = true;
	h.web_active  = true;
	h.StartPort();
	h.WebFrame();
	const auto offer = [&](ViewerUiContext &ctx, App::ModelFormat format) {
		return h.Locked([&] { return h.app->OfferModelDownload(ctx, format); });
	};

	const std::size_t files_before = std::distance(fs::directory_iterator(h.dir), fs::directory_iterator{});
	EXPECT_EQ(offer(h.web, App::ModelFormat::kMjb), "http://browser.test/download");
	ASSERT_EQ(h.offers, 1);
	EXPECT_EQ(fs::path(h.offered_name).extension(), ".mjb");
	std::unique_ptr<mjModel, void (*)(mjModel *)> compiled(
	    mj_loadModelBuffer(h.offered_bytes.data(), static_cast<int>(h.offered_bytes.size())), mj_deleteModel);
	ASSERT_NE(compiled, nullptr) << "the offered bytes are the model in MJB form";
	EXPECT_EQ(compiled->nbody, h.Locked([&] { return AppTestPeer::BodyCount(*h.app); }));

	EXPECT_EQ(offer(h.web, App::ModelFormat::kXml), "http://browser.test/download");
	ASSERT_EQ(h.offers, 2);
	EXPECT_EQ(fs::path(h.offered_name).extension(), ".xml");
	char error[200] = { 0 };
	const std::string xml(reinterpret_cast<const char *>(h.offered_bytes.data()), h.offered_bytes.size());
	std::unique_ptr<mjSpec, void (*)(mjSpec *)> spec(mj_parseXMLString(xml.c_str(), nullptr, error, sizeof(error)),
	                                                 mj_deleteSpec);
	EXPECT_NE(spec, nullptr) << "the offered bytes are MJCF: " << error;

	// No host dialog, no file left behind in the temp or working dirs the host user could see.
	EXPECT_EQ(AppTestPeer::OpenDialog(*h.app), App::FileDialog_None);
	EXPECT_EQ(std::distance(fs::directory_iterator(h.dir), fs::directory_iterator{}),
	          static_cast<std::ptrdiff_t>(files_before));

	// The menu action tells the viewer's own browser to open the URL (an open-URL clipboard message).
	ASSERT_TRUE(h.port->PushInput(Encode({})));
	h.port->DriveFrame([&] {
		h.app->BuildWebFrame(h.web);
		h.Locked([&] { EXPECT_TRUE(h.app->RequestModelDownload(h.web, App::ModelFormat::kXml)); });
	});
	constexpr std::uint8_t kKindClipboard      = 5;
	constexpr std::uint16_t kClipboardOpenUrl  = 1;
	constexpr std::size_t kClipboardHeaderSize = 8;
	bool opened                                = false;
	for (const Bytes &message : h.port->TakeMessages().messages) {
		if (message.size() > kClipboardHeaderSize && std::to_integer<std::uint8_t>(message[6]) == kKindClipboard) {
			std::uint16_t flags;
			std::memcpy(&flags, message.data() + 4, sizeof(flags));
			const std::string url(reinterpret_cast<const char *>(message.data()) + kClipboardHeaderSize,
			                      message.size() - kClipboardHeaderSize);
			opened = opened || ((flags & kClipboardOpenUrl) != 0 && url == "http://browser.test/download");
		}
	}
	EXPECT_TRUE(opened) << "the browser was not told to open the download URL";
	EXPECT_EQ(h.offers, 3);

	// Refused without handing out bytes: Passive Web, a denying guard, and the native viewer (it saves through its
	// own dialog).
	const int offers = h.offers;
	h.web_active     = false;
	EXPECT_EQ(offer(h.web, App::ModelFormat::kXml), "");
	h.web_active  = true;
	h.web_allowed = false;
	EXPECT_EQ(offer(h.web, App::ModelFormat::kMjb), "");
	h.native_allowed = true;
	EXPECT_EQ(offer(h.app->native_ui_context(), App::ModelFormat::kXml), "");
	EXPECT_EQ(h.offers, offers);

	// The Web File menu offers the download, never the host dialog.
	std::ifstream in(TEST_APP_SOURCE);
	ASSERT_TRUE(in) << TEST_APP_SOURCE;
	const std::string src((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
	const std::size_t native_item = src.find("MenuItem(\"Save XML\"");
	ASSERT_NE(native_item, std::string::npos);
	const std::size_t web_item = src.find("MenuItem(\"Save XML\"", native_item + 1);
	ASSERT_NE(web_item, std::string::npos) << "Active Web needs its own Save XML item";
	const std::string web_branch = src.substr(web_item, 400);
	EXPECT_NE(web_branch.find("RequestModelDownload("), std::string::npos);
	EXPECT_EQ(web_branch.find("OpenFileDialog("), std::string::npos) << "a Web save must not reach a host dialog";
}

// A model a Web viewer dropped loads through the same guarded request as any load.
TEST(StudioViewerUiContext, DroppedModelLoadFollowsTheViewersRole)
{
	Harness h;
	h.Start(/*native_active=*/false);
	h.web_allowed = true;
	h.web_active  = true;
	h.StartPort();
	h.WebFrame();
	const fs::path other = h.dir / "dropped.xml";
	{
		std::ofstream(other) << "<mujoco model=\"dropped\"><worldbody><body name=\"only\"><geom size=\"0.1\"/>"
		                        "</body></worldbody></mujoco>";
	}
	const std::uint64_t before = AppTestPeer::ModelChange(*h.app);

	h.web_allowed = false;
	EXPECT_FALSE(h.app->RequestDroppedModelLoad(h.web, other.string())) << "a Passive viewer cannot load";
	EXPECT_FALSE(AppTestPeer::LoadPending(*h.app));
	EXPECT_THROW(h.app->RequestDroppedModelLoad(h.app->native_ui_context(), other.string()), std::logic_error);

	// The conversion step (a URDF is composed and compiled) must not run for a viewer the guard refuses.
	int prepared       = 0;
	const auto prepare = [&](std::string uploaded) {
		++prepared;
		return uploaded;
	};
	EXPECT_FALSE(h.app->RequestDroppedModelLoad(h.web, other.string(), prepare));
	EXPECT_EQ(prepared, 0) << "no conversion for a refused viewer";

	h.web_allowed = true;
	EXPECT_FALSE(h.app->RequestDroppedModelLoad(h.web, other.string(), [](std::string) { return std::string{}; }))
	    << "a refused conversion loads nothing";
	EXPECT_FALSE(AppTestPeer::LoadPending(*h.app));
	EXPECT_TRUE(h.app->RequestDroppedModelLoad(h.web, other.string(), prepare));
	EXPECT_EQ(prepared, 1);
	EXPECT_TRUE(AppTestPeer::LoadPending(*h.app));
	h.NativeFrames(2);
	EXPECT_GT(AppTestPeer::ModelChange(*h.app), before);
	EXPECT_GE(AppTestPeer::BodyId(*h.app, "only"), 0) << "the dropped model replaced the loaded one";
}

// Host files and the host settings file stay out of reach of an Active Web viewer.
TEST(StudioViewerUiContext, ActiveWebKeepsPermanentDenials)
{
	Harness h;
	h.Start(/*native_active=*/false);
	h.web_allowed = true;
	h.web_active  = true;
	h.StartPort();
	h.WebFrame();

	for (int kind = App::FileDialog_Load; kind < App::NumFileDialogs; ++kind) {
		EXPECT_FALSE(h.Locked([&] { return h.app->OpenFileDialog(h.web, static_cast<App::FileDialog>(kind)); }))
		    << "dialog " << kind;
	}
	EXPECT_EQ(AppTestPeer::OpenDialog(*h.app), App::FileDialog_None);
	ASSERT_FALSE(fs::exists(h.ini));
	EXPECT_FALSE(h.Locked([&] { return h.app->SaveConfig(h.web); }));
	EXPECT_FALSE(h.Locked([&] { return h.app->ResetConfig(h.web); }));
	const fs::path xml = h.dir / "saved.xml";
	const fs::path mjb = h.dir / "saved.mjb";
	EXPECT_FALSE(h.Locked([&] { return h.app->SaveModel(h.web, xml.string(), App::ModelFormat::kXml); }));
	EXPECT_FALSE(h.Locked([&] { return h.app->SaveModel(h.web, mjb.string(), App::ModelFormat::kMjb); }));
	EXPECT_FALSE(fs::exists(xml));
	EXPECT_FALSE(fs::exists(mjb));

	// Dear ImGui asks for the automatic save once its 5 s ini saving timer runs out after a layout change; the
	// Active Web frame lays out plugin windows and the editor too.
	h.web.editor_panel = true;
	const auto until   = std::chrono::steady_clock::now() + std::chrono::milliseconds(6500);
	while (std::chrono::steady_clock::now() < until) {
		h.WebFrame();
	}
	EXPECT_FALSE(fs::exists(h.ini)) << "automatic settings save from an Active Web frame";
}

// The Filament GuiPlugin window is the scene editor: with the plugin active, the native frame must fill it from the
// App's own scene (an empty window means the plugin's update never reached the renderer).
TEST(StudioViewerUiContext, FilamentGuiPluginUpdatePopulatesEditor)
{
	bool found      = false;
	bool was_active = false;
	mujoco::studio::ForEachPlugin<mujoco::studio::GuiPlugin>([&](auto *gui) {
		if (std::string(gui->name) == "Filament") {
			found       = true;
			was_active  = gui->active;
			gui->active = true;
		}
	});
	ASSERT_TRUE(found) << "the Filament GuiPlugin is registered";

	{
		Harness h;
		h.Start(/*native_active=*/true);
		h.NativeFrames(3);
		EXPECT_GT(h.app->NativeWindowContentHeight("Filament"), 0.0f) << "Filament editor window is empty";
	}

	mujoco::studio::ForEachPlugin<mujoco::studio::GuiPlugin>([&](auto *gui) {
		if (std::string(gui->name) == "Filament") {
			gui->active = was_active;
		}
	});
}

// Toolbar on + collision geom group 2 hidden (ADR-0012) for both Web-owned and App-native options.
TEST(StudioDisplayDefaults, ToolbarOnAndCollisionGeomGroupHidden)
{
	mjvOption stock;
	mjv_defaultOption(&stock);
	ASSERT_NE(stock.geomgroup[2], 0) << "MuJoCo still enables geom group 2 by default";

	Harness h;
	EXPECT_TRUE(h.web.toolbar);
	EXPECT_EQ(h.web.vis_options->geomgroup[2], 0);
	EXPECT_EQ(h.web.vis_options->geomgroup[0], stock.geomgroup[0]);
	EXPECT_EQ(h.web.vis_options->geomgroup[1], stock.geomgroup[1]);

	h.Start(/*native_active=*/true);
	ViewerUiContext &native = h.app->native_ui_context();
	EXPECT_TRUE(native.toolbar);
	EXPECT_EQ(native.vis_options->geomgroup[2], 0);
	EXPECT_EQ(native.vis_options->geomgroup[0], stock.geomgroup[0]);
	EXPECT_EQ(native.vis_options->geomgroup[1], stock.geomgroup[1]);
}

} // namespace
