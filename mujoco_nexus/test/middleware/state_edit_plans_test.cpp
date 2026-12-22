#include <gtest/gtest.h>

#include "state_edit_plans.hpp"

#include <mujoco/mujoco.h>

#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

// The planners are pure: they read an mjModel and return what the physics thread must apply, so these tests need no
// MiddlewareCore, backend or physics thread.
namespace mujoco_nexus::middleware::detail {
namespace {

constexpr const char *kXml = R"(
<mujoco>
  <worldbody>
    <body name="box" pos="0 0 1">
      <freejoint name="box_free"/>
      <geom name="box_geom" type="box" size="0.1 0.1 0.1" mass="1"/>
    </body>
    <body name="arm" pos="1 0 0">
      <joint name="arm_joint" type="hinge" axis="0 0 1"/>
      <geom name="arm_geom" type="sphere" size="0.1" mass="1"/>
    </body>
    <body name="other" pos="2 0 0">
      <joint name="other_joint" type="hinge" axis="0 0 1"/>
      <geom name="other_geom" type="sphere" size="0.1" mass="1"/>
    </body>
  </worldbody>
  <equality>
    <weld name="weld_eq" body1="arm" body2="other"/>
    <connect name="connect_eq" body1="arm" body2="other" anchor="0 0 0"/>
    <joint name="joint_eq" joint1="arm_joint" joint2="other_joint"/>
  </equality>
</mujoco>)";

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

class StateEditPlans : public ::testing::Test
{
protected:
	void SetUp() override
	{
		char error[1000] = "";
		mjSpec *spec     = mj_parseXMLString(kXml, nullptr, error, sizeof(error));
		ASSERT_NE(spec, nullptr) << error;
		model_.reset(mj_compile(spec, nullptr));
		mj_deleteSpec(spec);
		ASSERT_NE(model_, nullptr);
	}

	const mjModel &Model() const { return *model_; }

	struct Deleter
	{
		void operator()(mjModel *m) const { mj_deleteModel(m); }
	};
	std::unique_ptr<mjModel, Deleter> model_;
};

TEST_F(StateEditPlans, BodyRequestWithNoFieldIsRefused)
{
	BodyStateEdit edit;
	edit.body = "box";
	EXPECT_THROW(PlanBodyState(Model(), edit), std::invalid_argument);
}

TEST_F(StateEditPlans, BodyUnknownNameIsRefused)
{
	BodyStateEdit edit;
	edit.body = "nope";
	edit.mass = 2.0;
	EXPECT_THROW(PlanBodyState(Model(), edit), std::invalid_argument);
}

TEST_F(StateEditPlans, BodyNamedByItsGeomResolvesToTheParentBody)
{
	BodyStateEdit edit;
	edit.body           = "box_geom";
	edit.mass           = 2.0;
	const BodyPlan plan = PlanBodyState(Model(), edit);
	ASSERT_EQ(plan.batch.body_edits.size(), 1u);
	EXPECT_EQ(plan.batch.body_edits[0].body, "box");
	EXPECT_FALSE(plan.writes_data);
}

TEST_F(StateEditPlans, BodyPoseWritesDataAndQueuesNoBatch)
{
	BodyStateEdit edit;
	edit.body           = "box";
	edit.pose           = std::array<double, 7>{ 0, 0, 2, 1, 0, 0, 0 };
	const BodyPlan plan = PlanBodyState(Model(), edit);
	EXPECT_TRUE(plan.writes_data);
	EXPECT_TRUE(plan.batch.body_edits.empty());
}

TEST_F(StateEditPlans, BodyPoseOnABodyWithoutAFreeJointIsRefused)
{
	BodyStateEdit edit;
	edit.body = "arm";
	edit.pose = std::array<double, 7>{ 0, 0, 2, 1, 0, 0, 0 };
	EXPECT_THROW(PlanBodyState(Model(), edit), std::invalid_argument);
}

TEST_F(StateEditPlans, BodyPoseNeedsFiniteValuesAndANonZeroQuaternion)
{
	BodyStateEdit edit;
	edit.body = "box";
	edit.pose = std::array<double, 7>{ kNaN, 0, 0, 1, 0, 0, 0 };
	EXPECT_THROW(PlanBodyState(Model(), edit), std::invalid_argument);
	edit.pose = std::array<double, 7>{ 0, 0, 0, 0, 0, 0, 0 };
	EXPECT_THROW(PlanBodyState(Model(), edit), std::invalid_argument);
}

TEST_F(StateEditPlans, BodyNonFiniteTwistIsRefused)
{
	BodyStateEdit edit;
	edit.body  = "box";
	edit.twist = std::array<double, 6>{ 0, 0, 0, 0, 0, kNaN };
	EXPECT_THROW(PlanBodyState(Model(), edit), std::invalid_argument);
}

TEST_F(StateEditPlans, BodyNegativeMassIsRefusedByTheSharedBatchValidation)
{
	BodyStateEdit edit;
	edit.body = "box";
	edit.mass = -1.0;
	EXPECT_THROW(PlanBodyState(Model(), edit), std::invalid_argument);
}

TEST_F(StateEditPlans, GeomRequestWithNoFieldIsRefused)
{
	GeomPropertiesEdit edit;
	edit.geom = "box_geom";
	EXPECT_THROW(PlanGeomProperties(Model(), edit), std::invalid_argument);
}

TEST_F(StateEditPlans, GeomUnknownNameIsRefused)
{
	GeomPropertiesEdit edit;
	edit.geom     = "nope";
	edit.friction = std::array<double, 3>{ 1, 0.1, 0.1 };
	EXPECT_THROW(PlanGeomProperties(Model(), edit), std::invalid_argument);
}

TEST_F(StateEditPlans, GeomFrictionAndMassNeedNoSpecEdit)
{
	GeomPropertiesEdit edit;
	edit.geom           = "arm_geom";
	edit.friction       = std::array<double, 3>{ 1, 0.1, 0.1 };
	edit.body_mass      = 3.0;
	const GeomPlan plan = PlanGeomProperties(Model(), edit);
	EXPECT_EQ(plan.batch.geom_edits.size(), 1u);
	EXPECT_EQ(plan.batch.body_edits.size(), 1u);
	EXPECT_FALSE(plan.spec_edit);
}

TEST_F(StateEditPlans, GeomTypeChangeNeedsASpecEdit)
{
	GeomPropertiesEdit edit;
	edit.geom = "arm_geom";
	edit.type = mjGEOM_BOX;
	EXPECT_TRUE(static_cast<bool>(PlanGeomProperties(Model(), edit).spec_edit));
}

TEST_F(StateEditPlans, GeomUnchangedTypeAndSizeNeedNoSpecEdit)
{
	GeomPropertiesEdit edit;
	edit.geom = "arm_geom";
	edit.type = mjGEOM_SPHERE;
	edit.size = std::array<double, 3>{ Model().geom_size[3 * mj_name2id(&Model(), mjOBJ_GEOM, "arm_geom")], 0, 0 };
	EXPECT_FALSE(static_cast<bool>(PlanGeomProperties(Model(), edit).spec_edit));
}

TEST_F(StateEditPlans, GeomNonPrimitiveTypeIsRefused)
{
	GeomPropertiesEdit edit;
	edit.geom = "arm_geom";
	edit.type = mjGEOM_MESH;
	EXPECT_THROW(PlanGeomProperties(Model(), edit), std::invalid_argument);
}

TEST_F(StateEditPlans, GeomNegativeOrNonFiniteSizeIsRefused)
{
	GeomPropertiesEdit edit;
	edit.geom = "arm_geom";
	edit.size = std::array<double, 3>{ -1, 0, 0 };
	EXPECT_THROW(PlanGeomProperties(Model(), edit), std::invalid_argument);
	edit.size = std::array<double, 3>{ kNaN, 0, 0 };
	EXPECT_THROW(PlanGeomProperties(Model(), edit), std::invalid_argument);
}

TEST_F(StateEditPlans, EqRequestWithNoFieldIsRefused)
{
	EqConstraintEdit edit;
	edit.name = "weld_eq";
	edit.type = mjEQ_WELD;
	EXPECT_THROW(PlanEqConstraint(Model(), edit), std::invalid_argument);
}

TEST_F(StateEditPlans, EqUnknownNameIsRefused)
{
	EqConstraintEdit edit;
	edit.name   = "nope";
	edit.type   = mjEQ_WELD;
	edit.active = false;
	EXPECT_THROW(PlanEqConstraint(Model(), edit), std::invalid_argument);
}

TEST_F(StateEditPlans, EqTypeMismatchIsRefusedNotReinterpreted)
{
	EqConstraintEdit edit;
	edit.name   = "weld_eq";
	edit.type   = mjEQ_CONNECT;
	edit.active = false;
	EXPECT_THROW(PlanEqConstraint(Model(), edit), std::invalid_argument);
}

TEST_F(StateEditPlans, EqActiveFlagWritesValuesWithoutASpecEdit)
{
	EqConstraintEdit edit;
	edit.name         = "weld_eq";
	edit.type         = mjEQ_WELD;
	edit.active       = false;
	const EqPlan plan = PlanEqConstraint(Model(), edit);
	EXPECT_TRUE(plan.writes_values);
	EXPECT_FALSE(plan.spec_edit);
}

TEST_F(StateEditPlans, EqFieldsOfAnotherTypeAreRefused)
{
	EqConstraintEdit edit;
	edit.name        = "joint_eq";
	edit.type        = mjEQ_JOINT;
	edit.torquescale = 1.0;
	EXPECT_THROW(PlanEqConstraint(Model(), edit), std::invalid_argument);

	edit          = {};
	edit.name     = "weld_eq";
	edit.type     = mjEQ_WELD;
	edit.polycoef = std::array<double, 5>{ 0, 1, 0, 0, 0 };
	EXPECT_THROW(PlanEqConstraint(Model(), edit), std::invalid_argument);
}

TEST_F(StateEditPlans, EqNonFiniteValuesAreRefused)
{
	EqConstraintEdit edit;
	edit.name        = "weld_eq";
	edit.type        = mjEQ_WELD;
	edit.torquescale = kNaN;
	EXPECT_THROW(PlanEqConstraint(Model(), edit), std::invalid_argument);
}

TEST_F(StateEditPlans, EqRenamingAnElementNeedsASpecEditAndTheSameNameDoesNot)
{
	EqConstraintEdit edit;
	edit.name     = "weld_eq";
	edit.type     = mjEQ_WELD;
	edit.element1 = "other";
	EXPECT_TRUE(static_cast<bool>(PlanEqConstraint(Model(), edit).spec_edit));
	edit.element1 = "arm";
	EXPECT_FALSE(static_cast<bool>(PlanEqConstraint(Model(), edit).spec_edit));
	edit.element1 = "no_such_body";
	EXPECT_THROW(PlanEqConstraint(Model(), edit), std::invalid_argument);
}

} // namespace
} // namespace mujoco_nexus::middleware::detail
