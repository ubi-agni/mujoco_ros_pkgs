#include <gtest/gtest.h>

#include <mujoco/mujoco.h>
#include <mujoco_nexus/description_text_inject.hpp>
#include <mujoco_nexus/studio/initial_load.hpp>

#include <unistd.h>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

namespace {

using mujoco_nexus::DescriptionBundle;
using mujoco_nexus::DescriptionSource;
using mujoco_nexus::studio::InitialLoad;
using mujoco_nexus::studio::ResolveInitialLoad;

struct ModelDeleter
{
	void operator()(mjModel *m) const { mj_deleteModel(m); }
};

std::string ReadAll(const std::string &path)
{
	std::ifstream in(path, std::ios::binary);
	std::ostringstream text;
	text << in.rdbuf();
	return text.str();
}

class DescriptionPrepare : public ::testing::Test
{
protected:
	void SetUp() override
	{
		mujoco_nexus::ClearDescriptionTextInjectHandlersForTest();
		urdf_dir_ = std::filesystem::temp_directory_path() / ("description_prepare_test_" + std::to_string(::getpid()));
		std::filesystem::create_directories(urdf_dir_);
		urdf_path_ = (urdf_dir_ / "robot.urdf").string();
		std::ofstream(urdf_path_) << ReadAll(std::string(TEST_RESOURCES_DIR) + "/two_link_robot.urdf");
	}
	void TearDown() override
	{
		mujoco_nexus::ClearDescriptionTextInjectHandlersForTest();
		std::filesystem::remove_all(urdf_dir_);
	}

	DescriptionBundle Bundle() const
	{
		DescriptionBundle bundle;
		bundle.urdf.kind = DescriptionSource::Kind::kFile;
		bundle.urdf.path = urdf_path_;
		bundle.base_mode = mujoco_nexus::BaseMode::kFixed;
		return bundle;
	}

	std::filesystem::path urdf_dir_;
	std::string urdf_path_;
};

} // namespace

TEST_F(DescriptionPrepare, FileUrdfRunsRegisteredUrdfInjectBeforeConvert)
{
	std::string seen;
	mujoco_nexus::RegisterUrdfInjectHandler([&seen](std::string text) {
		seen                   = text;
		const std::string from = "joint_1";
		for (size_t pos = text.find(from); pos != std::string::npos; pos = text.find(from, pos)) {
			text.replace(pos, from.size(), "injected_joint");
		}
		return text;
	});

	const InitialLoad load = ResolveInitialLoad("", Bundle());
	std::unique_ptr<mjModel, ModelDeleter> model(mj_loadModel(load.model_file.c_str(), nullptr));
	std::remove(load.temp_file.c_str());

	EXPECT_NE(seen.find("joint_1"), std::string::npos) << "handler must see the on-disk URDF text";
	ASSERT_NE(model, nullptr);
	EXPECT_GE(mj_name2id(model.get(), mjOBJ_JOINT, "injected_joint"), 0);
	EXPECT_LT(mj_name2id(model.get(), mjOBJ_JOINT, "joint_1"), 0);
	for (const auto &entry : std::filesystem::directory_iterator(urdf_dir_)) {
		EXPECT_EQ(entry.path().filename().string(), "robot.urdf") << "temp description left behind";
	}
}

TEST_F(DescriptionPrepare, InjectThrowAbortsBeforeTempMjb)
{
	mujoco_nexus::RegisterUrdfInjectHandler([](std::string) -> std::string { throw std::runtime_error("inject boom"); });

	try {
		ResolveInitialLoad("", Bundle());
		FAIL() << "expected the inject failure to propagate";
	} catch (const std::runtime_error &e) {
		EXPECT_NE(std::string(e.what()).find("inject boom"), std::string::npos);
	}
	for (const auto &entry : std::filesystem::directory_iterator(urdf_dir_)) {
		EXPECT_EQ(entry.path().filename().string(), "robot.urdf");
	}
}

namespace {

void ReplaceAll(std::string &text, const std::string &from, const std::string &to)
{
	for (size_t pos = text.find(from); pos != std::string::npos; pos = text.find(from, pos + to.size())) {
		text.replace(pos, from.size(), to);
	}
}

} // namespace

TEST_F(DescriptionPrepare, BundleLoadCarriesPostInjectTextsAndAttachPrefix)
{
	mujoco_nexus::RegisterUrdfInjectHandler([](std::string text) {
		ReplaceAll(text, "joint_1", "injected_joint");
		return text;
	});
	mujoco_nexus::RegisterSrdfInjectHandler([](std::string text) { return text + "<!-- injected -->"; });
	const std::string srdf_path = (urdf_dir_ / "robot.srdf").string();
	std::ofstream(srdf_path) << ReadAll(std::string(TEST_RESOURCES_DIR) + "/two_link_robot.srdf");
	DescriptionBundle bundle = Bundle();
	bundle.srdf.emplace();
	bundle.srdf->kind    = DescriptionSource::Kind::kFile;
	bundle.srdf->path    = srdf_path;
	bundle.attach_prefix = "r0_";

	const InitialLoad load = ResolveInitialLoad("", bundle);
	std::remove(load.temp_file.c_str());

	ASSERT_NE(load.description, nullptr);
	EXPECT_NE(load.description->urdf_text.find("injected_joint"), std::string::npos);
	EXPECT_EQ(load.description->urdf_text.find("joint_1"), std::string::npos) << "the snapshot is post-inject";
	ASSERT_TRUE(load.description->srdf_text.has_value());
	EXPECT_EQ(*load.description->srdf_text,
	          ReadAll(std::string(TEST_RESOURCES_DIR) + "/two_link_robot.srdf") + "<!-- injected -->");
	EXPECT_EQ(load.description->attach_prefix, "r0_");
}

TEST_F(DescriptionPrepare, BundleWithoutSrdfHasNoSrdfText)
{
	const InitialLoad load = ResolveInitialLoad("", Bundle());
	std::remove(load.temp_file.c_str());

	ASSERT_NE(load.description, nullptr);
	EXPECT_FALSE(load.description->srdf_text.has_value());
	EXPECT_TRUE(load.description->attach_prefix.empty());
}

TEST_F(DescriptionPrepare, PlainMjcfOrNothingHasNoDescription)
{
	EXPECT_EQ(ResolveInitialLoad("", std::nullopt).description, nullptr);
	EXPECT_EQ(ResolveInitialLoad(std::string(TEST_RESOURCES_DIR) + "/minimal_world.xml", std::nullopt).description,
	          nullptr);
}

TEST_F(DescriptionPrepare, RobotCacheHitStillCarriesTheSameSnapshot)
{
	const InitialLoad first = ResolveInitialLoad("", Bundle());
	std::remove(first.temp_file.c_str());
	ASSERT_TRUE(first.world_reload.has_value());
	ASSERT_TRUE(std::filesystem::exists(first.world_reload->robot_cache_path));

	// Same robot, so the converter finds the entry the first load wrote.
	const InitialLoad second = ResolveInitialLoad("", Bundle());
	std::remove(second.temp_file.c_str());
	ASSERT_TRUE(second.world_reload.has_value());
	EXPECT_EQ(second.world_reload->robot_cache_path, first.world_reload->robot_cache_path)
	    << "the second load must be served from the first one's robot cache entry";

	ASSERT_NE(first.description, nullptr);
	ASSERT_NE(second.description, nullptr);
	EXPECT_EQ(second.description->urdf_text, first.description->urdf_text);
	EXPECT_EQ(second.description->srdf_text, first.description->srdf_text);
	EXPECT_EQ(second.description->attach_prefix, first.description->attach_prefix);
}
