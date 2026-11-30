#include <gtest/gtest.h>

#include <stdexcept>
#include <string>

#include "render/filament/core/feature_level.h"

namespace {

using mujoco::ParseFilamentFeatureLevelEnv;

TEST(ParseFilamentFeatureLevelEnv, UnsetMapsToMaxTier)
{
	EXPECT_EQ(ParseFilamentFeatureLevelEnv(nullptr), 3);
}

TEST(ParseFilamentFeatureLevelEnv, EmptyMapsToMaxTier)
{
	EXPECT_EQ(ParseFilamentFeatureLevelEnv(""), 3);
}

TEST(ParseFilamentFeatureLevelEnv, ValidDigits)
{
	EXPECT_EQ(ParseFilamentFeatureLevelEnv("0"), 0);
	EXPECT_EQ(ParseFilamentFeatureLevelEnv("1"), 1);
	EXPECT_EQ(ParseFilamentFeatureLevelEnv("2"), 2);
	EXPECT_EQ(ParseFilamentFeatureLevelEnv("3"), 3);
}

TEST(ParseFilamentFeatureLevelEnv, InvalidThrows)
{
	const char *invalid[] = { "4", "-1", "abc", " 1", "01", "2a" };
	for (const char *value : invalid) {
		EXPECT_THROW(
		    {
			    try {
				    ParseFilamentFeatureLevelEnv(value);
			    } catch (const std::invalid_argument &e) {
				    EXPECT_NE(std::string(e.what()).find("MUJOCO_FILAMENT_FEATURE_LEVEL"), std::string::npos);
				    EXPECT_NE(std::string(e.what()).find(value), std::string::npos);
				    throw;
			    }
		    },
		    std::invalid_argument)
		    << "value=" << value;
	}
}

} // namespace
