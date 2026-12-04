#include <gtest/gtest.h>

#include <mujoco/mujoco.h>
#include <studio/ux/gui_spec.h>
#include <studio/ux/interaction.h>

#include <fstream>
#include <sstream>
#include <string>

namespace {

using mujoco::studio::ElementDisplayName;
using mujoco::studio::InitPerturb;
using mujoco::studio::IsElementInModel;
using mujoco::studio::IsPerturbSelectionValid;
using mujoco::studio::MovePerturb;
using mujoco::studio::ResetPerturbForModelChange;
using mujoco::studio::SelectParentPerturb;

constexpr char kOneBody[] = R"(<mujoco><worldbody>
  <body name="a"><joint type="hinge"/><geom size="0.1"/></body>
</worldbody></mujoco>)";

constexpr char kThreeBodies[] = R"(<mujoco><worldbody>
  <body name="a"><joint type="hinge"/><geom size="0.1"/></body>
  <body name="b" pos="1 0 0"><joint type="hinge"/><geom size="0.1"/></body>
  <body name="c" pos="2 0 0"><joint type="hinge"/><geom size="0.1"/></body>
</worldbody></mujoco>)";

mjSpec *ParseSpec(const char *xml)
{
	char err[512] = "";
	mjSpec *spec  = mj_parseXMLString(xml, nullptr, err, sizeof(err));
	if (spec == nullptr) {
		ADD_FAILURE() << err;
	}
	return spec;
}

// Repro: Studio Body Tree used `std::string label = *mjs_getName(el)`, which
// interprets libmujoco's opaque mjString as std::string and segfaults on named
// bodies (Explorer click / tree paint).
TEST(StudioIdBounds, ElementDisplayNameReadsNamedBodyWithoutCrash)
{
	mjSpec *spec = ParseSpec(kOneBody);
	ASSERT_NE(spec, nullptr);
	mjsElement *named = mjs_findBody(spec, "a")->element;
	ASSERT_NE(named, nullptr);
	EXPECT_EQ(ElementDisplayName(named), "a");
	mjsElement *world = mjs_findBody(spec, "world")->element;
	ASSERT_NE(world, nullptr);
	EXPECT_EQ(ElementDisplayName(world), "world");
	mj_deleteSpec(spec);
}

// SpecEditor Body Tree click opens ElementSpecGui → FIELD(info). Dereferencing
// that mjString* as std::string segfaults on release libmujoco; mjs_getString
// is the required read path (same ABI rule as ElementDisplayName).
TEST(StudioIdBounds, BodyInfoFieldReadableViaMjsGetString)
{
	mjSpec *spec = ParseSpec(kOneBody);
	ASSERT_NE(spec, nullptr);
	mjsBody *body = mjs_findBody(spec, "a");
	ASSERT_NE(body, nullptr);
	ASSERT_NE(body->info, nullptr);
	const char *info = mjs_getString(body->info);
	ASSERT_NE(info, nullptr);
	EXPECT_FALSE(std::string(info).empty());
	mjs_setString(body->info, "patched");
	EXPECT_STREQ(mjs_getString(body->info), "patched");
	mj_deleteSpec(spec);
}

// SpecEditorGui must mirror SpecExplorerGui: bail when there is no active Spec.
// Host description loads arrive as .mjb → Reset() leaves GetActiveSpec() null;
// expanding Body Tree then called mjs_firstElement(nullptr) (gdb: SIGSEGV).
TEST(StudioIdBounds, SpecEditorGuiGuardsNullActiveSpec)
{
	std::ifstream in(TEST_STUDIO_APP_SOURCE);
	ASSERT_TRUE(in.good()) << TEST_STUDIO_APP_SOURCE;
	std::stringstream ss;
	ss << in.rdbuf();
	const std::string src = ss.str();
	const auto editor_fn  = src.find("void App::SpecEditorGui");
	ASSERT_NE(editor_fn, std::string::npos);
	const auto editor_end   = src.find("\nvoid App::", editor_fn + 1);
	const auto editor_limit = editor_end == std::string::npos ? src.size() : editor_end;
	const auto editor_guard = src.find("GetActiveSpec() == nullptr", editor_fn);
	ASSERT_NE(editor_guard, std::string::npos);
	EXPECT_LT(editor_guard, editor_limit) << "null-Spec guard must be inside SpecEditorGui";
	const auto no_spec_msg = src.find("No mjSpec loaded.", editor_fn);
	ASSERT_NE(no_spec_msg, std::string::npos);
	EXPECT_LT(no_spec_msg, editor_limit);
}

TEST(StudioIdBounds, SpecOnlyElementIsNotInModel)
{
	mjSpec *spec = ParseSpec(kOneBody);
	ASSERT_NE(spec, nullptr);
	mjModel *model = mj_compile(spec, nullptr);
	ASSERT_NE(model, nullptr);

	mjsElement *compiled = mjs_findBody(spec, "a")->element;
	ASSERT_GE(mjs_getId(compiled), 0);
	EXPECT_TRUE(IsElementInModel(model, compiled));

	mjsElement *fresh = mjs_addBody(mjs_findBody(spec, "world"), nullptr)->element;
	ASSERT_EQ(mjs_getId(fresh), -1);
	EXPECT_FALSE(IsElementInModel(model, fresh));

	mj_deleteModel(model);
	mj_deleteSpec(spec);
}

TEST(StudioIdBounds, ElementFromLargerModelIsNotInSmallerModel)
{
	mjSpec *big   = ParseSpec(kThreeBodies);
	mjSpec *small = ParseSpec(kOneBody);
	ASSERT_NE(big, nullptr);
	ASSERT_NE(small, nullptr);
	mjModel *big_m   = mj_compile(big, nullptr);
	mjModel *small_m = mj_compile(small, nullptr);
	ASSERT_NE(big_m, nullptr);
	ASSERT_NE(small_m, nullptr);

	mjsElement *c = mjs_findBody(big, "c")->element;
	ASSERT_GE(mjs_getId(c), small_m->nbody);
	EXPECT_TRUE(IsElementInModel(big_m, c));
	EXPECT_FALSE(IsElementInModel(small_m, c));

	mj_deleteModel(big_m);
	mj_deleteModel(small_m);
	mj_deleteSpec(big);
	mj_deleteSpec(small);
}

TEST(StudioIdBounds, StalePerturbSelectionIsRejectedOnSmallerModel)
{
	mjSpec *spec = ParseSpec(kOneBody);
	ASSERT_NE(spec, nullptr);
	mjModel *model = mj_compile(spec, nullptr);
	ASSERT_NE(model, nullptr);
	mjData *data = mj_makeData(model);
	mj_forward(model, data);

	mjvCamera cam;
	mjv_defaultFreeCamera(model, &cam);

	// A body id that was valid in a larger, previously loaded model.
	mjvPerturb pert;
	mjv_defaultPerturb(&pert);
	pert.select = model->nbody;

	InitPerturb(model, data, &cam, &pert, mjPERT_TRANSLATE);
	EXPECT_EQ(pert.active, 0);
	EXPECT_EQ(pert.select, 0);

	pert.select = model->nbody;
	MovePerturb(model, data, &cam, &pert, mjMOUSE_MOVE_H_REL, 0.1, 0.1);
	EXPECT_EQ(pert.select, 0);

	mj_deleteData(data);
	mj_deleteModel(model);
	mj_deleteSpec(spec);
}

// Mirrors the runtime-edit path: a selected body is deleted and the live model
// is recompiled in place, so the selection id now exceeds nbody.
struct ShrunkModel
{
	mjSpec *spec   = nullptr;
	mjModel *model = nullptr;
	mjData *data   = nullptr;
	~ShrunkModel()
	{
		mj_deleteData(data);
		mj_deleteModel(model);
		mj_deleteSpec(spec);
	}
};

void BuildShrunkModel(ShrunkModel &s, mjvPerturb *pert)
{
	s.spec = ParseSpec(kThreeBodies);
	ASSERT_NE(s.spec, nullptr);
	s.model = mj_compile(s.spec, nullptr);
	ASSERT_NE(s.model, nullptr);
	s.data = mj_makeData(s.model);
	mj_forward(s.model, s.data);

	mjv_defaultPerturb(pert);
	pert->select = mjs_getId(mjs_findBody(s.spec, "c")->element);
	ASSERT_EQ(pert->select, 3);
	ASSERT_TRUE(IsPerturbSelectionValid(s.model, *pert));

	ASSERT_EQ(mjs_delete(s.spec, mjs_findBody(s.spec, "c")->element), 0);
	ASSERT_EQ(mj_recompile(s.spec, nullptr, s.model, s.data), 0);
	ASSERT_EQ(s.model->nbody, 3);
}

TEST(StudioIdBounds, RecompileShrinkLeavesSelectionOutOfRange)
{
	ShrunkModel s;
	mjvPerturb pert;
	ASSERT_NO_FATAL_FAILURE(BuildShrunkModel(s, &pert));
	EXPECT_FALSE(IsPerturbSelectionValid(s.model, pert)) << "precondition: selection is stale after the shrink";

	ResetPerturbForModelChange(&pert);
	EXPECT_EQ(pert.select, 0);
	EXPECT_EQ(pert.active, 0);
	EXPECT_TRUE(IsPerturbSelectionValid(s.model, pert));
}

TEST(StudioIdBounds, ModelChangeResetsValidSelectionToo)
{
	// A still-in-range id may now name a different body after ids shift.
	mjvPerturb pert;
	mjv_defaultPerturb(&pert);
	pert.select     = 2;
	pert.active     = mjPERT_TRANSLATE;
	pert.flexselect = 1;
	pert.skinselect = 1;

	ResetPerturbForModelChange(&pert);
	EXPECT_EQ(pert.select, 0);
	EXPECT_EQ(pert.active, 0);
	EXPECT_EQ(pert.flexselect, -1);
	EXPECT_EQ(pert.skinselect, -1);
}

TEST(StudioIdBounds, SelectParentRejectsStaleSelection)
{
	ShrunkModel s;
	mjvPerturb pert;
	ASSERT_NO_FATAL_FAILURE(BuildShrunkModel(s, &pert));
	pert.active = mjPERT_TRANSLATE;
	pert.scale  = 7;

	SelectParentPerturb(s.model, pert);

	// body_parentid[select] must not be read for a stale id; the whole perturb
	// is reset instead, which also clears fields the parent walk never touches.
	mjvPerturb fresh;
	mjv_defaultPerturb(&fresh);
	EXPECT_EQ(pert.select, 0);
	EXPECT_EQ(pert.active, 0);
	EXPECT_EQ(pert.scale, fresh.scale);
}

TEST(StudioIdBounds, SelectParentMovesToParentBody)
{
	mjSpec *spec = ParseSpec(kThreeBodies);
	ASSERT_NE(spec, nullptr);
	mjModel *model = mj_compile(spec, nullptr);
	ASSERT_NE(model, nullptr);

	mjvPerturb pert;
	mjv_defaultPerturb(&pert);
	pert.select = 2;
	SelectParentPerturb(model, pert);
	EXPECT_EQ(pert.select, 0) << "parent of a top-level body is the world";

	mj_deleteModel(model);
	mj_deleteSpec(spec);
}

// App needs a GL context, so its load paths cannot run here: pin that both the
// initial load and the in-place recompile reset the perturb through the helper.
TEST(StudioIdBounds, AppResetsPerturbOnLoadAndRecompile)
{
	std::ifstream in(TEST_STUDIO_APP_SOURCE);
	ASSERT_TRUE(in.good()) << TEST_STUDIO_APP_SOURCE;
	std::stringstream ss;
	ss << in.rdbuf();
	const std::string src = ss.str();
	auto count            = [&](const std::string &needle) {
      int n = 0;
      for (auto pos = src.find(needle); pos != std::string::npos; pos = src.find(needle, pos + 1)) {
         ++n;
      }
      return n;
	};
	EXPECT_EQ(count("ResetPerturbForModelChange(&perturb_)"), 2) << "OnModelLoaded and RecompileModel";
	EXPECT_EQ(count("ResetPerturbForModelChange(ctx.perturb)"), 1) << "a Web viewer's own perturb";
	EXPECT_EQ(count("SelectParentPerturb(model(), *ctx.perturb)"), 1);
}

} // namespace
