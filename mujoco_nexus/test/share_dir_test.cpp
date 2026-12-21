#include <gtest/gtest.h>

#include <mujoco_nexus/share_dir.hpp>

#include <cstdlib>
#include <optional>
#include <string>
#include <filesystem>
#include <fstream>
#include <stdexcept>

namespace fs = std::filesystem;

namespace {

class ScopedEnv
{
public:
	ScopedEnv(const char *name, const char *value) : name_(name)
	{
		if (const char *old = std::getenv(name)) {
			old_ = old;
		}
		setenv(name, value, 1);
	}
	~ScopedEnv()
	{
		if (old_) {
			setenv(name_, old_->c_str(), 1);
		} else {
			unsetenv(name_);
		}
	}

private:
	const char *name_;
	std::optional<std::string> old_;
};

TEST(NexusShareDir, FindsTheDataWithoutAnyRosIndex)
{
	const auto share = mujoco_nexus::NexusShareDir();
	ASSERT_TRUE(share.has_value());
	EXPECT_TRUE(fs::exists(*share / "assets" / "default_world.xml"));
}

TEST(NexusShareDir, EnvOverrideWins)
{
	const fs::path dir = fs::temp_directory_path() / "mjr_share_dir_test";
	fs::create_directories(dir / "assets");
	std::ofstream(dir / "assets" / "default_world.xml") << "<mujoco/>";
	ScopedEnv env("MJR_NEXUS_SHARE", dir.c_str());
	EXPECT_EQ(mujoco_nexus::NexusShareDir(), dir);
	fs::remove_all(dir);
}

TEST(NexusShareDir, EnvOverrideWithoutDataIsAnError)
{
	ScopedEnv env("MJR_NEXUS_SHARE", "/nonexistent/share");
	EXPECT_THROW(mujoco_nexus::NexusShareDir(), std::runtime_error);
}

} // namespace
