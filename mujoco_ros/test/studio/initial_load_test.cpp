#include <gtest/gtest.h>

#include <mujoco/mujoco.h>
#include <mujoco_nexus/studio/initial_load.hpp>

#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>

namespace {

using mujoco_nexus::DescriptionBundle;
using mujoco_nexus::DescriptionSource;
using mujoco_nexus::studio::InitialLoad;
using mujoco_nexus::studio::ResolveInitialLoad;

std::string Resource(const std::string &name)
{
	return std::string(TEST_RESOURCES_DIR) + "/" + name;
}

DescriptionBundle BundleFor(const std::string &urdf_path)
{
	DescriptionBundle bundle;
	bundle.urdf.kind = DescriptionSource::Kind::kFile;
	bundle.urdf.path = urdf_path;
	// The fixtures' root links are massless, which only compiles with a fixed base.
	bundle.base_mode = mujoco_nexus::BaseMode::kFixed;
	return bundle;
}

struct ModelDeleter
{
	void operator()(mjModel *m) const { mj_deleteModel(m); }
};

// Loads the composed temp file Studio would load; removes it afterwards.
class ComposedModel
{
public:
	explicit ComposedModel(const InitialLoad &load) : path_(load.temp_file)
	{
		model_.reset(mj_loadModel(load.model_file.c_str(), nullptr));
	}
	~ComposedModel() { std::remove(path_.c_str()); }
	mjModel *get() const { return model_.get(); }

private:
	std::string path_;
	std::unique_ptr<mjModel, ModelDeleter> model_;
};

} // namespace

TEST(InitialLoad, NoBundleAndNoModelfileSelectsEmptyScene)
{
	const InitialLoad load = ResolveInitialLoad("", std::nullopt);
	EXPECT_TRUE(load.model_file.empty());
	EXPECT_TRUE(load.temp_file.empty());
}

TEST(InitialLoad, ModelfileWithoutBundleIsLoadedByStudioAsIs)
{
	const std::string world = Resource("minimal_world.xml");
	const InitialLoad load  = ResolveInitialLoad(world, std::nullopt);
	EXPECT_EQ(load.model_file, world);
	EXPECT_TRUE(load.temp_file.empty());
}

TEST(InitialLoad, BundleWithEmptyModelfileComposesIntoDefaultWorld)
{
	const InitialLoad load = ResolveInitialLoad("", BundleFor(Resource("two_link_robot.urdf")));
	ASSERT_FALSE(load.model_file.empty());
	EXPECT_EQ(load.model_file, load.temp_file);
	ComposedModel composed(load);
	ASSERT_NE(composed.get(), nullptr);
	EXPECT_GE(mj_name2id(composed.get(), mjOBJ_GEOM, "ground_plane"), 0) << "default_world ground missing";
	EXPECT_GE(mj_name2id(composed.get(), mjOBJ_JOINT, "joint_1"), 0) << "robot joint missing";
}

TEST(InitialLoad, BundleWithModelfileComposesIntoThatWorldNotDefaultWorld)
{
	const InitialLoad load =
	    ResolveInitialLoad(Resource("minimal_world.xml"), BundleFor(Resource("two_link_robot.urdf")));
	ComposedModel composed(load);
	ASSERT_NE(composed.get(), nullptr);
	EXPECT_GE(mj_name2id(composed.get(), mjOBJ_JOINT, "joint_1"), 0);
	EXPECT_LT(mj_name2id(composed.get(), mjOBJ_GEOM, "ground_plane"), 0) << "default_world must not be implied";
}

TEST(InitialLoad, ConversionFailureThrowsInsteadOfEmptyScene)
{
	EXPECT_THROW(ResolveInitialLoad("", BundleFor(Resource("does_not_exist.urdf"))), std::runtime_error);
}

TEST(InitialLoad, UnparsableWorldWithBundleThrows)
{
	EXPECT_THROW(ResolveInitialLoad(Resource("does_not_exist_world.xml"), BundleFor(Resource("two_link_robot.urdf"))),
	             std::runtime_error);
}

TEST(InitialLoad, TopicSourceIsRejectedLoudly)
{
	DescriptionBundle bundle;
	bundle.urdf.kind  = DescriptionSource::Kind::kTopic;
	bundle.urdf.topic = "robot_description";
	EXPECT_THROW(ResolveInitialLoad("", bundle), std::runtime_error);
}
