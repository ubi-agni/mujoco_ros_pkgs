// Equality constraint get/set through MiddlewareCore on a real Studio App with the mujoco_ros adapter attached.
// Element changes go through the spec, values through the live model; a request that cannot be applied changes
// nothing.

#include <gtest/gtest.h>

#include <mujoco/mujoco.h>
#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/plugin_adapter.hpp>
#include <mujoco_nexus/rendering/render_backend_interface.hpp>
#include <mujoco_nexus/studio/studio_adapter.hpp>
#include <mujoco_nexus/studio/studio_control_backend.hpp>
#include <studio/app.h>
#include <studio/hal/graphics_mode.h>
#include <studio/io/resources.h>
#include <studio/launcher.h>
#include <studio/sim/step_control.h>
#include <studio/ux/viewer_role.h>

#include <unistd.h>

#include <array>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <future>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace mujoco::studio {

struct AppTestPeer
{
	static void Pause(App &app) { app.step_control_.SetPauseState(StepControl::PauseState::kNormalPaused); }
	static mjModel *Model(App &app) { return app.model(); }
	static mjData *Data(App &app) { return app.data(); }
};

} // namespace mujoco::studio

namespace {

namespace fs = std::filesystem;
using mujoco::studio::App;
using mujoco::studio::AppTestPeer;
using mujoco::studio::ViewerRoleStatus;
using mujoco_nexus::EqConstraintEdit;

// "weld" glues box to arm, "tie" couples the hinges, "pull" couples two tendons, "pin" connects the arms.
constexpr char kModelXml[] = R"(<mujoco><option timestep="0.002"/><worldbody>
<body name="box" pos="0 0 1"><freejoint name="box_free"/>
  <geom name="box_geom" type="box" size="0.1 0.1 0.1" mass="2"/></body>
<body name="arm" pos="1 0 0"><joint name="hinge" type="hinge" axis="0 1 0"/>
  <geom name="link" type="capsule" size="0.05 0.2" mass="1"/></body>
<body name="arm2" pos="2 0 0"><joint name="hinge2" type="hinge" axis="0 1 0"/>
  <geom name="link2" type="capsule" size="0.05 0.2" mass="1"/></body>
</worldbody>
<tendon><fixed name="t1"><joint joint="hinge" coef="1"/></fixed><fixed name="t2"><joint joint="hinge2" coef="1"/></fixed></tendon>
<equality>
  <weld name="weld" body1="box" body2="arm" torquescale="2" solref="0.03 1.1"/>
  <joint name="tie" joint1="hinge" joint2="hinge2" polycoef="0 1 0 0 0"/>
  <tendon name="pull" tendon1="t1" tendon2="t2" polycoef="0 1 0 0 0"/>
  <connect name="pin" body1="arm" body2="arm2" anchor="0 0 0.1"/>
</equality></mujoco>)";

struct NoConfig final : mujoco_nexus::middleware::IConfigSource
{
	std::optional<bool> GetBool(const std::string &) const override { return std::nullopt; }
	std::optional<int> GetInt(const std::string &) const override { return std::nullopt; }
	std::optional<double> GetDouble(const std::string &) const override { return std::nullopt; }
	std::optional<std::string> GetString(const std::string &) const override { return std::nullopt; }
	std::optional<std::vector<std::string>> GetStringList(const std::string &) const override { return std::nullopt; }
};

struct NullClock final : mujoco_nexus::middleware::ITimePublisher
{
	void PublishSimTime(mjtNum) override {}
};

struct NoPlugins : mujoco_nexus::IPluginAdapterFactory
{
	std::vector<std::unique_ptr<mujoco_nexus::IPluginAdapter>> CreateAdapters() override { return {}; }
};

class StudioEqConstraint : public ::testing::Test
{
protected:
	void SetUp() override
	{
		ASSERT_EQ(setenv("HOME", TEST_STUDIO_HOME, 1), 0);
		static int counter = 0;
		dir_               = fs::temp_directory_path() /
		       ("studio_eq_constraint_" + std::to_string(getpid()) + "_" + std::to_string(counter++));
		fs::create_directories(dir_);
		std::ofstream(dir_ / "model.xml") << kModelXml;

		core_.AttachPorts(no_config_, clock_);
		core_.AttachPluginFactory(factory_);
		adapter_ = std::make_unique<mujoco_nexus::studio::StudioAdapter>(core_, backend_, offscreen_, false);

		mujoco::studio::RegisterProviders();
		App::Config config;
		config.width       = 640;
		config.height      = 480;
		config.ini_path    = (dir_ / "studio.ini").string();
		config.gfx_mode    = mujoco::studio::GraphicsMode::FilamentVulkanSoftware;
		config.hide_window = true;
		config.may_mutate  = [] { return true; };
		config.viewer_role = [] { return ViewerRoleStatus{ .active = true, .slot_vacant = false }; };
		app_               = std::make_unique<App>(std::move(config));
		backend_.AttachSimControl(app_->sim_control());
		app_->LoadModelFromFile((dir_ / "model.xml").string());
		ASSERT_FALSE(app_->load_failed()) << app_->load_error();
		AppTestPeer::Pause(*app_);
		Frames(3);
	}

	void TearDown() override
	{
		// Close() drops SimControl; keep adapter alive until App joins its physics thread.
		adapter_->Shutdown();
		app_.reset();
		adapter_.reset();
		offscreen_.Shutdown();
		fs::remove_all(dir_);
	}

	void Frames(int n)
	{
		for (int i = 0; i < n; ++i) {
			app_->Update();
			app_->BuildGui();
			app_->Render();
		}
	}

	// Core calls wait for Studio, and Studio only runs here, so the request goes off-thread while frames run.
	template <typename Request>
	auto Run(Request request)
	{
		auto pending = std::async(std::launch::async, std::move(request));
		for (int i = 0; i < 2000 && pending.wait_for(std::chrono::milliseconds(1)) != std::future_status::ready; ++i) {
			Frames(1);
		}
		return pending.get();
	}

	void SetEq(const EqConstraintEdit &edit)
	{
		Run([&] { core_.SetEqConstraint(edit, ""); });
	}
	mujoco_nexus::EqConstraint GetEq(const std::string &name)
	{
		return Run([&] { return core_.GetEqConstraint(name, ""); });
	}

	mjModel *model() { return AppTestPeer::Model(*app_); }
	mjData *data() { return AppTestPeer::Data(*app_); }
	int Id(mjtObj type, const char *name) { return mj_name2id(model(), type, name); }
	int QposAdr(const char *joint) { return model()->jnt_qposadr[Id(mjOBJ_JOINT, joint)]; }
	int DofAdr(const char *joint) { return model()->jnt_dofadr[Id(mjOBJ_JOINT, joint)]; }

	fs::path dir_;
	NoConfig no_config_;
	NullClock clock_;
	NoPlugins factory_;
	mujoco_nexus::studio::StudioControlBackend backend_{ /*eval_mode=*/false };
	mujoco_nexus::middleware::MiddlewareCore core_{ backend_ };
	mujoco_nexus::rendering::OffscreenHost offscreen_{ mujoco_nexus::rendering::CreateDisabledRenderBackend() };
	std::unique_ptr<mujoco_nexus::studio::StudioAdapter> adapter_;
	std::unique_ptr<App> app_;
};

TEST_F(StudioEqConstraint, GetReportsLegacyFieldMeanings)
{
	const auto weld = GetEq("weld");
	EXPECT_EQ(weld.type, mjEQ_WELD);
	EXPECT_TRUE(weld.active);
	EXPECT_EQ(weld.element1, "box");
	EXPECT_EQ(weld.element2, "arm");
	EXPECT_EQ(weld.torquescale, 2.0);
	EXPECT_EQ(weld.solver_params[5], 0.03);
	EXPECT_EQ(weld.solver_params[6], 1.1);
	for (int i = 0; i < 7; ++i) {
		EXPECT_EQ(weld.relpose[static_cast<std::size_t>(i)], model()->eq_data[10 * 0 + 3 + i]);
	}

	const auto tie = GetEq("tie");
	EXPECT_EQ(tie.type, mjEQ_JOINT);
	EXPECT_EQ(tie.element1, "hinge");
	EXPECT_EQ(tie.element2, "hinge2");
	EXPECT_EQ(tie.polycoef[1], 1.0);

	const auto pull = GetEq("pull");
	EXPECT_EQ(pull.type, mjEQ_TENDON);
	EXPECT_EQ(pull.element1, "t1");
	EXPECT_EQ(pull.element2, "t2");

	const auto pin = GetEq("pin");
	EXPECT_EQ(pin.type, mjEQ_CONNECT);
	EXPECT_EQ(pin.anchor[2], 0.1);
	EXPECT_EQ(pin.element2, "arm2");
}

TEST_F(StudioEqConstraint, SetEqParametersRoundTrip)
{
	const mjModel *first_model = model();

	EqConstraintEdit weld;
	weld.name          = "weld";
	weld.type          = mjEQ_WELD;
	weld.active        = false;
	weld.solver_params = std::array<double, 7>{ 0.8, 0.9, 0.002, 0.4, 3.0, 0.05, 0.9 };
	weld.torquescale   = 5.0;
	weld.anchor        = std::array<double, 3>{ 0.1, 0.2, 0.3 };
	weld.relpose       = std::array<double, 7>{ 0.0, 0.0, 0.5, 1.0, 0.0, 0.0, 0.0 };
	SetEq(weld);
	EXPECT_EQ(model(), first_model) << "values are written in place";
	const auto got = GetEq("weld");
	EXPECT_FALSE(got.active);
	EXPECT_EQ(got.solver_params, *weld.solver_params);
	EXPECT_EQ(got.torquescale, 5.0);
	EXPECT_EQ(got.anchor, *weld.anchor);
	EXPECT_EQ(got.relpose, *weld.relpose);
	EXPECT_EQ(model()->eq_data[mjNEQDATA - 1], 0.0) << "an explicit relpose must not be re-derived";

	EqConstraintEdit tie;
	tie.name     = "tie";
	tie.type     = mjEQ_JOINT;
	tie.polycoef = std::array<double, 5>{ 0.1, 2.0, 0.0, 0.0, 0.0 };
	SetEq(tie);
	EXPECT_EQ(GetEq("tie").polycoef, *tie.polycoef);

	EqConstraintEdit pin;
	pin.name   = "pin";
	pin.type   = mjEQ_CONNECT;
	pin.anchor = std::array<double, 3>{ 0.0, 0.0, 0.2 };
	SetEq(pin);
	EXPECT_EQ(GetEq("pin").anchor, *pin.anchor);

	// An element change recompiles; what was written before must survive it.
	EqConstraintEdit rename;
	rename.name     = "weld";
	rename.type     = mjEQ_WELD;
	rename.element2 = "arm2";
	SetEq(rename);
	EXPECT_NE(model(), first_model) << "an element change recompiles";
	const auto renamed = GetEq("weld");
	EXPECT_EQ(renamed.element1, "box");
	EXPECT_EQ(renamed.element2, "arm2");
	EXPECT_FALSE(renamed.active) << "the active flag survives the recompile";
	EXPECT_EQ(renamed.solver_params, *weld.solver_params);
	EXPECT_EQ(renamed.relpose, *weld.relpose);
	EXPECT_EQ(renamed.torquescale, 5.0);
	EXPECT_EQ(GetEq("tie").polycoef, *tie.polycoef);
	EXPECT_EQ(GetEq("pin").anchor, *pin.anchor);

	// Elements and values together: the spec stage first, the values on the model that follows.
	EqConstraintEdit both;
	both.name        = "weld";
	both.type        = mjEQ_WELD;
	both.element2    = "arm";
	both.active      = true;
	both.torquescale = 7.0;
	SetEq(both);
	const auto last = GetEq("weld");
	EXPECT_EQ(last.element2, "arm");
	EXPECT_TRUE(last.active);
	EXPECT_EQ(last.torquescale, 7.0);
}

TEST_F(StudioEqConstraint, UnknownEqFailsLoud)
{
	const mjModel *before = model();
	EqConstraintEdit edit;
	edit.name   = "nothing";
	edit.type   = mjEQ_WELD;
	edit.active = true;
	EXPECT_THROW(SetEq(edit), std::invalid_argument);
	EXPECT_THROW(GetEq("nothing"), std::invalid_argument);
	EXPECT_THROW(GetEq(""), std::invalid_argument);
	EXPECT_EQ(model(), before);
}

TEST_F(StudioEqConstraint, InvalidRequestChangesNothing)
{
	const mjModel *before_model = model();
	const std::vector<double> before_data(model()->eq_data, model()->eq_data + model()->neq * mjNEQDATA);
	const std::vector<double> before_solref(model()->eq_solref, model()->eq_solref + model()->neq * mjNREF);
	const std::vector<int> before_obj(model()->eq_obj2id, model()->eq_obj2id + model()->neq);

	EqConstraintEdit base;
	base.name = "weld";
	base.type = mjEQ_WELD;

	auto wrong_type   = base;
	wrong_type.type   = mjEQ_JOINT;
	wrong_type.active = false;
	EXPECT_THROW(SetEq(wrong_type), std::invalid_argument);

	auto unknown_element     = base;
	unknown_element.active   = false;
	unknown_element.element2 = "no_body";
	EXPECT_THROW(SetEq(unknown_element), std::invalid_argument) << "legacy only warned; a bad element is refused";

	auto wrong_kind_element     = base;
	wrong_kind_element.element1 = "hinge"; // a joint is no body
	EXPECT_THROW(SetEq(wrong_kind_element), std::invalid_argument);

	auto polycoef_on_weld     = base;
	polycoef_on_weld.polycoef = std::array<double, 5>{ 1, 0, 0, 0, 0 };
	EXPECT_THROW(SetEq(polycoef_on_weld), std::invalid_argument);

	auto relpose_on_connect    = base;
	relpose_on_connect.name    = "pin";
	relpose_on_connect.type    = mjEQ_CONNECT;
	relpose_on_connect.relpose = std::array<double, 7>{ 0, 0, 0, 1, 0, 0, 0 };
	EXPECT_THROW(SetEq(relpose_on_connect), std::invalid_argument);

	auto bad_quat    = base;
	bad_quat.relpose = std::array<double, 7>{ 0, 0, 0, 0, 0, 0, 0 };
	EXPECT_THROW(SetEq(bad_quat), std::invalid_argument);

	auto nan_params          = base;
	nan_params.solver_params = std::array<double, 7>{ 0.9, 0.95, 0.001, 0.5, 2.0, std::nan(""), 1.0 };
	EXPECT_THROW(SetEq(nan_params), std::invalid_argument);

	// A valid value next to a bad element: the value must not land.
	auto mixed        = base;
	mixed.torquescale = 9.0;
	mixed.element1    = "no_body";
	EXPECT_THROW(SetEq(mixed), std::invalid_argument);

	EXPECT_THROW(SetEq(base), std::invalid_argument) << "a request that asks for nothing is a client bug";

	EXPECT_EQ(model(), before_model);
	for (std::size_t i = 0; i < before_data.size(); ++i) {
		EXPECT_EQ(model()->eq_data[i], before_data[i]) << "eq_data " << i;
	}
	for (std::size_t i = 0; i < before_solref.size(); ++i) {
		EXPECT_EQ(model()->eq_solref[i], before_solref[i]);
	}
	for (std::size_t i = 0; i < before_obj.size(); ++i) {
		EXPECT_EQ(model()->eq_obj2id[i], before_obj[i]);
	}
	EXPECT_TRUE(GetEq("weld").active);
}

} // namespace
