// Round-trip checks for the vendored browser state payload codec.

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>

#include "state_payload.h"

namespace {

namespace studio = mujoco::studio;

constexpr char kTinyModel[] = R"(
<mujoco>
  <worldbody>
    <geom type="plane" size="1 1 0.1"/>
    <body pos="0 0 1">
      <freejoint/>
      <geom type="box" size="0.1 0.1 0.1"/>
    </body>
  </worldbody>
</mujoco>)";

struct ModelDeleter
{
	void operator()(mjModel *m) const { mj_deleteModel(m); }
};
struct DataDeleter
{
	void operator()(mjData *d) const { mj_deleteData(d); }
};

std::unique_ptr<mjModel, ModelDeleter> CompileTinyModel()
{
	char error[1024] = "";
	mjSpec *spec     = mj_parseXMLString(kTinyModel, nullptr, error, sizeof(error));
	EXPECT_NE(spec, nullptr) << error;
	if (spec == nullptr)
		return nullptr;
	std::unique_ptr<mjModel, ModelDeleter> model(mj_compile(spec, nullptr));
	EXPECT_NE(model, nullptr) << mjs_getError(spec);
	mj_deleteSpec(spec);
	return model;
}

TEST(WebPayload, ModelBundleRoundTrip)
{
	auto model = CompileTinyModel();
	ASSERT_NE(model, nullptr);

	std::vector<std::string> unreadable;
	const std::vector<std::byte> bundle = studio::SerializeModelBundle(model.get(), &unreadable);
	EXPECT_TRUE(unreadable.empty());

	studio::ModelBundleView view;
	ASSERT_TRUE(studio::ParseModelBundle(bundle.data(), bundle.size(), &view));
	EXPECT_TRUE(view.resources.empty());
	ASSERT_GT(view.mjb_size, 0u);

	std::unique_ptr<mjModel, ModelDeleter> loaded(mj_loadModelBuffer(view.mjb, static_cast<int>(view.mjb_size)));
	ASSERT_NE(loaded, nullptr);
	EXPECT_EQ(loaded->nq, model->nq);
	EXPECT_EQ(loaded->nbody, model->nbody);
	EXPECT_EQ(loaded->ngeom, model->ngeom);
}

TEST(WebPayload, StatePayloadRoundTrip)
{
	auto model = CompileTinyModel();
	ASSERT_NE(model, nullptr);
	std::unique_ptr<mjData, DataDeleter> data(mj_makeData(model.get()));
	ASSERT_NE(data, nullptr);
	for (int i = 0; i < 5; ++i)
		mj_step(model.get(), data.get());

	const int spec = mjSTATE_INTEGRATION;
	std::vector<mjtNum> state(mj_stateSize(model.get(), spec));
	mj_getState(model.get(), data.get(), state.data(), spec);

	mjvCamera camera;
	mjv_defaultCamera(&camera);
	mjvPerturb perturb;
	mjv_defaultPerturb(&perturb);
	mjvOption vis_options;
	mjv_defaultOption(&vis_options);
	std::vector<uint8_t> render_flags(mjNRNDFLAG, 1);
	studio::ViewerInputState input;
	input.camera_generation = 7;

	constexpr uint32_t kCrc = 0xDEADBEEF;
	const std::vector<std::byte> payload =
	    studio::SerializeStatePayload(kCrc, spec, state.data(), state.size() * sizeof(mjtNum), camera, perturb,
	                                  vis_options, model->opt, model->vis, model->stat, render_flags, nullptr, 0, input);

	studio::StatePayloadView view;
	ASSERT_TRUE(studio::ParseStatePayload(payload.data(), payload.size(), &view));
	EXPECT_EQ(view.model_crc32, kCrc);
	EXPECT_EQ(view.physics_spec, spec);
	ASSERT_EQ(view.physics_bytes, state.size() * sizeof(mjtNum));
	EXPECT_EQ(std::memcmp(view.physics, state.data(), view.physics_bytes), 0);
	ASSERT_NE(view.render_state, nullptr);
	EXPECT_EQ(view.viewer_input.camera_generation, 7u);

	studio::RenderStateView render;
	studio::ParseRenderState(view.render_state, &render);
	EXPECT_EQ(render.camera.type, camera.type);
	EXPECT_EQ(render.render_flags[0], 1);
}

TEST(WebPayload, MalformedPayloadRejected)
{
	auto model = CompileTinyModel();
	ASSERT_NE(model, nullptr);
	std::unique_ptr<mjData, DataDeleter> data(mj_makeData(model.get()));
	const int spec = mjSTATE_INTEGRATION;
	std::vector<mjtNum> state(mj_stateSize(model.get(), spec));
	mj_getState(model.get(), data.get(), state.data(), spec);

	mjvCamera camera;
	mjv_defaultCamera(&camera);
	mjvPerturb perturb;
	mjv_defaultPerturb(&perturb);
	mjvOption vis_options;
	mjv_defaultOption(&vis_options);
	const std::vector<std::byte> good =
	    studio::SerializeStatePayload(1, spec, state.data(), state.size() * sizeof(mjtNum), camera, perturb, vis_options,
	                                  model->opt, model->vis, model->stat, {}, nullptr, 0, {});
	ASSERT_GT(good.size(), sizeof(studio::StatePayloadHeader));

	studio::StatePayloadView view;
	ASSERT_TRUE(studio::ParseStatePayload(good.data(), good.size(), &view));

	std::vector<std::byte> bad_magic = good;
	bad_magic[0]                     = std::byte{ 0 };
	EXPECT_FALSE(studio::ParseStatePayload(bad_magic.data(), bad_magic.size(), &view));

	studio::StatePayloadView truncated_view;
	EXPECT_FALSE(studio::ParseStatePayload(good.data(), good.size() - 1, &truncated_view));
}

} // namespace
