#include <gtest/gtest.h>

#include <mujoco/mujoco.h>
#include <mujoco_ros/description_text_inject.hpp>
#include <mujoco_ros/studio/initial_load.hpp>

#include <unistd.h>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

namespace {

using mujoco_ros::DescriptionBundle;
using mujoco_ros::DescriptionSource;
using mujoco_ros::studio::InitialLoad;
using mujoco_ros::studio::ResolveInitialLoad;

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
		mujoco_ros::ClearDescriptionTextInjectHandlersForTest();
		urdf_dir_ = std::filesystem::temp_directory_path() / ("description_prepare_test_" + std::to_string(::getpid()));
		std::filesystem::create_directories(urdf_dir_);
		urdf_path_ = (urdf_dir_ / "robot.urdf").string();
		std::ofstream(urdf_path_) << ReadAll(std::string(TEST_RESOURCES_DIR) + "/two_link_robot.urdf");
	}
	void TearDown() override
	{
		mujoco_ros::ClearDescriptionTextInjectHandlersForTest();
		std::filesystem::remove_all(urdf_dir_);
	}

	DescriptionBundle Bundle() const
	{
		DescriptionBundle bundle;
		bundle.urdf.kind = DescriptionSource::Kind::kFile;
		bundle.urdf.path = urdf_path_;
		bundle.base_mode = mujoco_ros::BaseMode::kFixed;
		return bundle;
	}

	std::filesystem::path urdf_dir_;
	std::string urdf_path_;
};

} // namespace

TEST_F(DescriptionPrepare, FileUrdfRunsRegisteredUrdfInjectBeforeConvert)
{
	std::string seen;
	mujoco_ros::RegisterUrdfInjectHandler([&seen](std::string text) {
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
	mujoco_ros::RegisterUrdfInjectHandler([](std::string) -> std::string { throw std::runtime_error("inject boom"); });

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
