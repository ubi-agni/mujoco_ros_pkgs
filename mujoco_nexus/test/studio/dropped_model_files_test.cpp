#include <gtest/gtest.h>

#include "studio/dropped_model_files.hpp"

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>

namespace {

using mujoco_nexus::studio::DroppedModelFiles;
namespace fs = std::filesystem;

class DroppedModelFilesTest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		char pattern[] = "/tmp/mjr_dropped_XXXXXX";
		ASSERT_NE(mkdtemp(pattern), nullptr);
		dir_ = pattern;
	}
	void TearDown() override { fs::remove_all(dir_); }

	std::string Make(const std::string &name)
	{
		const std::string path = (dir_ / name).string();
		std::ofstream(path) << "model";
		return path;
	}

	fs::path dir_;
};

TEST_F(DroppedModelFilesTest, KeepsTheLoadedFileAndItsReplacementButNotAnOlderOne)
{
	DroppedModelFiles files;
	const auto first  = Make("first.xml");
	const auto second = Make("second.xml");
	const auto third  = Make("third.xml");

	files.Adopt(first);
	EXPECT_TRUE(fs::exists(first));
	files.Adopt(second);
	EXPECT_TRUE(fs::exists(first)) << "a replacement that fails to load must leave the loaded model's file";
	EXPECT_TRUE(fs::exists(second));
	files.Adopt(third);
	EXPECT_FALSE(fs::exists(first));
	EXPECT_TRUE(fs::exists(second));
	EXPECT_TRUE(fs::exists(third));
	EXPECT_EQ(files.older(), second);
	EXPECT_EQ(files.newest(), third);
}

TEST_F(DroppedModelFilesTest, ADropThatNeededNoConversionChangesNothing)
{
	DroppedModelFiles files;
	const auto only = Make("only.xml");
	files.Adopt(only);
	files.Adopt("");
	EXPECT_TRUE(fs::exists(only));
	EXPECT_EQ(files.newest(), only);
	EXPECT_TRUE(files.older().empty());
}

TEST_F(DroppedModelFilesTest, TheDestructorRemovesWhatIsStillHeld)
{
	const auto first  = Make("a.xml");
	const auto second = Make("b.xml");
	{
		DroppedModelFiles files;
		files.Adopt(first);
		files.Adopt(second);
	}
	EXPECT_FALSE(fs::exists(first));
	EXPECT_FALSE(fs::exists(second));
}

TEST_F(DroppedModelFilesTest, AMissingFileIsNotAnError)
{
	DroppedModelFiles files;
	files.Adopt((dir_ / "never_written.xml").string());
	files.Adopt((dir_ / "also_missing.xml").string());
	files.Adopt((dir_ / "third_missing.xml").string());
	SUCCEED();
}

} // namespace
