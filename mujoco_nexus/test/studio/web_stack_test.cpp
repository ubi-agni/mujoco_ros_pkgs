#include <gtest/gtest.h>

#include "studio/web_stack.hpp"

#include <mujoco_nexus/studio/viewer_registry.hpp>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>

namespace {

using mujoco_nexus::studio::ViewerRegistry;
using mujoco_nexus::studio::WebStack;
namespace fs = std::filesystem;

class WebStackTest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		char pattern[] = "/tmp/mjr_web_stack_XXXXXX";
		ASSERT_NE(mkdtemp(pattern), nullptr);
		root_ = pattern;
		Write(root_ / "dist" / "index.html", R"(const assetsToPrefetch = [ "pbr.filamat" ];)");
		Write(root_ / "dist" / "web_client.wasm", "wasm");
		Write(root_ / "assets" / "pbr.filamat", "pbr");
		options_.enable     = true;
		options_.port       = 0;
		options_.dist_dir   = (root_ / "dist").string();
		options_.assets_dir = (root_ / "assets").string();
	}
	void TearDown() override { fs::remove_all(root_); }

	static void Write(const fs::path &path, const std::string &text)
	{
		fs::create_directories(path.parent_path());
		std::ofstream(path) << text;
	}

	fs::path root_;
	mujoco_nexus::studio::web::WebViewerOptions options_;
	ViewerRegistry viewers_;
};

TEST_F(WebStackTest, StartsOnAFreePortAndStopsCleanly)
{
	WebStack stack(options_, viewers_);
	EXPECT_GT(stack.listener().Port(), 0);
	EXPECT_NO_THROW(stack.ThrowIfFailed());
	EXPECT_EQ(stack.Stop(), nullptr);
}

TEST_F(WebStackTest, AListenerThatCannotStartThrowsFromTheConstructor)
{
	WebStack first(options_, viewers_);
	options_.port = first.listener().Port();
	EXPECT_ANY_THROW(WebStack(options_, viewers_)) << "the port is taken";
	EXPECT_EQ(first.Stop(), nullptr);
}

TEST_F(WebStackTest, MissingClientFilesFailTheStart)
{
	fs::remove_all(root_ / "dist");
	EXPECT_ANY_THROW(WebStack(options_, viewers_));
}

} // namespace
