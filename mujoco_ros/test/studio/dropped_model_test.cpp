#include <gtest/gtest.h>

#include <mujoco/mujoco.h>
#include <mujoco_nexus/description_text_inject.hpp>
#include <mujoco_nexus/studio/dropped_model.hpp>

#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

namespace {

namespace fs = std::filesystem;
using mujoco_nexus::DescriptionBundle;
using mujoco_nexus::studio::DroppedModelLoad;
using mujoco_nexus::studio::PrepareDroppedModel;

struct ModelDeleter
{
	void operator()(mjModel *m) const { mj_deleteModel(m); }
};

std::string ReadAll(const fs::path &path)
{
	std::ifstream in(path, std::ios::binary);
	std::ostringstream text;
	text << in.rdbuf();
	return text.str();
}

class DroppedModel : public ::testing::Test
{
protected:
	void SetUp() override
	{
		mujoco_nexus::ClearDescriptionTextInjectHandlersForTest();
		dir_ = fs::temp_directory_path() / ("dropped_model_test_" + std::to_string(::getpid()));
		fs::remove_all(dir_);
		fs::create_directories(dir_);
		const fs::path resources(TEST_RESOURCES_DIR);
		std::ofstream(dir_ / "robot.urdf") << ReadAll(resources / "two_link_robot.urdf");
	}
	void TearDown() override
	{
		mujoco_nexus::ClearDescriptionTextInjectHandlersForTest();
		fs::remove_all(dir_);
	}

	DescriptionBundle Options() const
	{
		DescriptionBundle options;
		options.base_mode = mujoco_nexus::BaseMode::kFixed;
		return options;
	}

	std::unique_ptr<mjModel, ModelDeleter> Load(const DroppedModelLoad &load) const
	{
		char error[500] = { 0 };
		std::unique_ptr<mjModel, ModelDeleter> model(mj_loadModel(load.model_file.c_str(), nullptr));
		if (!model) {
			std::unique_ptr<mjSpec, void (*)(mjSpec *)> spec(
			    mj_parseXML(load.model_file.c_str(), nullptr, error, sizeof(error)), mj_deleteSpec);
			if (spec) {
				model.reset(mj_compile(spec.get(), nullptr));
			}
		}
		return model;
	}

	fs::path dir_;
};

} // namespace

TEST_F(DroppedModel, MjcfLoadsAsUploaded)
{
	std::ofstream(dir_ / "m.xml") << "<mujoco/>";
	const DroppedModelLoad load = PrepareDroppedModel((dir_ / "m.xml").string(), Options());
	EXPECT_EQ(load.model_file, (dir_ / "m.xml").string());
	EXPECT_TRUE(load.temp_file.empty());
}

TEST_F(DroppedModel, UrdfIsComposedWithItsSrdf)
{
	const DroppedModelLoad plain = PrepareDroppedModel((dir_ / "robot.urdf").string(), Options());
	ASSERT_FALSE(plain.temp_file.empty()) << "a URDF must be converted, not handed to the plain URDF loader";
	const auto plain_model = Load(plain);
	ASSERT_NE(plain_model, nullptr);
	EXPECT_GE(mj_name2id(plain_model.get(), mjOBJ_JOINT, "joint_1"), 0) << "the robot is in the model";
	const int plain_exclusions = plain_model->nexclude;
	EXPECT_EQ(plain.model_file, plain.temp_file);
	fs::remove(plain.temp_file);

	std::ofstream(dir_ / "robot.srdf") << ReadAll(fs::path(TEST_RESOURCES_DIR) / "two_link_robot.srdf");
	const DroppedModelLoad with_srdf = PrepareDroppedModel((dir_ / "robot.urdf").string(), Options());
	const auto model                 = Load(with_srdf);
	ASSERT_NE(model, nullptr);
	EXPECT_GT(model->nexclude, plain_exclusions) << "the SRDF next to the URDF disables its collision pair";
	fs::remove(with_srdf.temp_file);
	for (const auto &entry : fs::directory_iterator(dir_)) {
		const std::string name = entry.path().filename().string();
		EXPECT_TRUE(name == "robot.urdf" || name == "robot.srdf") << "temp description left behind: " << name;
	}
}

TEST_F(DroppedModel, SrdfIsChosenByStemOrFailsWhenAmbiguous)
{
	const std::string srdf = ReadAll(fs::path(TEST_RESOURCES_DIR) / "two_link_robot.srdf");
	std::ofstream(dir_ / "a.srdf") << srdf;
	std::ofstream(dir_ / "b.srdf") << srdf;
	EXPECT_THROW(PrepareDroppedModel((dir_ / "robot.urdf").string(), Options()), std::runtime_error)
	    << "two SRDFs and none named like the URDF is ambiguous";
	std::ofstream(dir_ / "robot.srdf") << srdf;
	const DroppedModelLoad load = PrepareDroppedModel((dir_ / "robot.urdf").string(), Options());
	EXPECT_FALSE(load.temp_file.empty());
	fs::remove(load.temp_file);
}

TEST_F(DroppedModel, BrokenUrdfThrows)
{
	std::ofstream(dir_ / "bad.urdf") << "<robot name=\"bad\"><link name=\"a\"/><joint";
	EXPECT_THROW(PrepareDroppedModel((dir_ / "bad.urdf").string(), Options()), std::runtime_error);
	EXPECT_THROW(PrepareDroppedModel((dir_ / "missing.urdf").string(), Options()), std::runtime_error);
}
