// Checks how the web viewer locates the browser client and the Studio assets: a fake python3 first on PATH stands in
// for the pip packages, so no real package is needed.

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <sstream>
#include <stdexcept>
#include <string>

#include <gtest/gtest.h>

#include <mujoco_nexus/studio/web/asset_probe.hpp>

namespace {

namespace fs = std::filesystem;
using mujoco_nexus::studio::web::ParseAssetsToPrefetch;
using mujoco_nexus::studio::web::ResolveClientAssets;

constexpr char kHint[] = "pip install mujoco-studio==4.1.0 mujoco-studio-wasm==4.1.0";

// The real index.html lists file names with brackets, so the parser must not stop at the first ']'.
constexpr char kIndexHtml[] = R"(<script>
  onRuntimeInitialized: async () => {
    const assetsToPrefetch = [
      "Font[wght].ttf",
      "pbr.filamat",
    ];
  }
</script>)";

void WriteFile(const fs::path &path, const std::string &content)
{
	fs::create_directories(path.parent_path());
	std::ofstream(path, std::ios::binary) << content;
}

class WebAssetProbe : public ::testing::Test
{
protected:
	void SetUp() override
	{
		char pattern[] = "/tmp/mjr_web_probe_XXXXXX";
		ASSERT_NE(mkdtemp(pattern), nullptr);
		root_                  = pattern;
		pip_dist_              = MakeDist(root_ / "pip_wasm" / "dist");
		pip_studio_            = root_ / "pip_studio";
		pip_assets_            = MakeAssets(pip_studio_ / "assets");
		const char *p          = std::getenv("PATH");
		old_path_              = p ? p : "";
		const std::string path = (root_ / "bin").string() + ":" + old_path_;
		setenv("PATH", path.c_str(), 1);
		const char *overlay = std::getenv("MUJOCO_ROS_WEB_CLIENT_INDEX");
		had_overlay_env_    = overlay != nullptr;
		old_overlay_env_    = overlay ? overlay : "";
		// Keep stock pip index unless a test opts into the packaged overlay.
		setenv("MUJOCO_ROS_WEB_CLIENT_INDEX", "-", 1);
		FakePython("4.1.0", "4.1.0");
	}

	void TearDown() override
	{
		setenv("PATH", old_path_.c_str(), 1);
		if (had_overlay_env_) {
			setenv("MUJOCO_ROS_WEB_CLIENT_INDEX", old_overlay_env_.c_str(), 1);
		} else {
			unsetenv("MUJOCO_ROS_WEB_CLIENT_INDEX");
		}
		fs::remove_all(root_);
	}

	static fs::path MakeDist(const fs::path &dir)
	{
		WriteFile(dir / "index.html", kIndexHtml);
		WriteFile(dir / "web_client.wasm", "wasm");
		return dir;
	}

	static fs::path MakeAssets(const fs::path &dir)
	{
		WriteFile(dir / "Font[wght].ttf", "font");
		WriteFile(dir / "pbr.filamat", "pbr");
		return dir;
	}

	// An empty version makes that package's import fail like a missing package.
	void FakePython(const std::string &wasm_version, const std::string &studio_version)
	{
		auto body = [](const std::string &version, const fs::path &dir) {
			if (version.empty()) {
				return std::string("echo \"ModuleNotFoundError: No module named x\" >&2; exit 1");
			}
			return "echo version=" + version + "; echo 'dir=" + dir.string() + "'";
		};
		const fs::path script = root_ / "bin" / "python3";
		WriteFile(script, "#!/bin/sh\ncase \"$*\" in\n*mujoco_studio_wasm*) " + body(wasm_version, pip_dist_) +
		                      " ;;\n*mujoco.studio*) " + body(studio_version, pip_studio_) + " ;;\n*) exit 2 ;;\nesac\n");
		fs::permissions(script, fs::perms::owner_all);
	}

	fs::path root_, pip_dist_, pip_studio_, pip_assets_;
	std::string old_path_;
	std::string old_overlay_env_;
	bool had_overlay_env_ = false;
};

void ExpectThrowWith(const std::function<void()> &call, const std::string &needle)
{
	try {
		call();
		ADD_FAILURE() << "no exception; expected one mentioning '" << needle << "'";
	} catch (const std::runtime_error &e) {
		EXPECT_NE(std::string(e.what()).find(needle), std::string::npos) << e.what();
	}
}

TEST_F(WebAssetProbe, PipPackagesLocated)
{
	const auto assets = ResolveClientAssets("", "");
	EXPECT_EQ(fs::path(assets.dist_dir), pip_dist_);
	EXPECT_EQ(assets.dist_version, "4.1.0");
	EXPECT_EQ(fs::path(assets.assets_dir), pip_assets_);
	EXPECT_EQ(assets.assets_version, "4.1.0");
}

TEST_F(WebAssetProbe, DistOverrideWins)
{
	const fs::path dist = MakeDist(root_ / "my_dist");
	const auto assets   = ResolveClientAssets(dist.string(), "");
	EXPECT_EQ(fs::path(assets.dist_dir), dist);
	EXPECT_TRUE(assets.dist_version.empty());
	EXPECT_EQ(fs::path(assets.assets_dir), pip_assets_);

	FakePython("", "4.1.0");
	EXPECT_EQ(fs::path(ResolveClientAssets(dist.string(), "").dist_dir), dist) << "an override needs no package";
}

TEST_F(WebAssetProbe, IndexOverlayStagesPipDist)
{
	constexpr char kOverlay[] = R"(<script>
  onRuntimeInitialized: async () => {
    const assetsToPrefetch = [
      "Font[wght].ttf",
      "pbr.filamat",
    ];
  }
  function saveLocalScreenshot() {}
</script>)";
	const fs::path overlay    = root_ / "overlay_index.html";
	WriteFile(overlay, kOverlay);
	WriteFile(pip_dist_ / "web_client.js", "js");
	WriteFile(pip_dist_ / "favicon.ico", "ico");
	setenv("MUJOCO_ROS_WEB_CLIENT_INDEX", overlay.string().c_str(), 1);

	const auto assets = ResolveClientAssets("", "");
	EXPECT_NE(fs::path(assets.dist_dir), pip_dist_);
	EXPECT_EQ(assets.dist_version, "4.1.0");
	EXPECT_TRUE(fs::equivalent(fs::path(assets.dist_dir) / "web_client.wasm", pip_dist_ / "web_client.wasm"));
	std::ifstream in(fs::path(assets.dist_dir) / "index.html");
	ASSERT_TRUE(in);
	std::ostringstream staged;
	staged << in.rdbuf();
	EXPECT_NE(staged.str().find("saveLocalScreenshot"), std::string::npos);
	EXPECT_EQ(fs::path(assets.assets_dir), pip_assets_);
}

TEST_F(WebAssetProbe, AssetsOverrideWins)
{
	const fs::path dir = MakeAssets(root_ / "my_assets");
	const auto assets  = ResolveClientAssets("", dir.string());
	EXPECT_EQ(fs::path(assets.assets_dir), dir);
	EXPECT_TRUE(assets.assets_version.empty());
	EXPECT_EQ(fs::path(assets.dist_dir), pip_dist_);

	FakePython("4.1.0", "");
	EXPECT_EQ(fs::path(ResolveClientAssets("", dir.string()).assets_dir), dir) << "an override needs no package";
}

TEST_F(WebAssetProbe, WrongWasmVersionThrows)
{
	FakePython("4.0.0", "4.1.0");
	ExpectThrowWith([] { ResolveClientAssets("", ""); }, "4.0.0");
	ExpectThrowWith([] { ResolveClientAssets("", ""); }, kHint);
}

TEST_F(WebAssetProbe, WrongStudioVersionThrows)
{
	FakePython("4.1.0", "4.0.0");
	ExpectThrowWith([] { ResolveClientAssets("", ""); }, "4.0.0");
	ExpectThrowWith([] { ResolveClientAssets("", ""); }, kHint);
}

TEST_F(WebAssetProbe, MissingWasmPackageThrowsWithHint)
{
	FakePython("", "4.1.0");
	ExpectThrowWith([] { ResolveClientAssets("", ""); }, "mujoco-studio-wasm");
	ExpectThrowWith([] { ResolveClientAssets("", ""); }, kHint);
}

TEST_F(WebAssetProbe, MissingStudioPackageThrowsWithHint)
{
	FakePython("4.1.0", "");
	ExpectThrowWith([] { ResolveClientAssets("", ""); }, "mujoco-studio");
	ExpectThrowWith([] { ResolveClientAssets("", ""); }, kHint);

	fs::remove_all(pip_assets_);
	FakePython("4.1.0", "4.1.0");
	ExpectThrowWith([] { ResolveClientAssets("", ""); }, kHint);
}

TEST_F(WebAssetProbe, OverrideMissingFilesThrows)
{
	const fs::path dist   = MakeDist(root_ / "my_dist");
	const fs::path assets = MakeAssets(root_ / "my_assets");
	EXPECT_NO_THROW(ResolveClientAssets(dist.string(), assets.string()));

	ExpectThrowWith([&] { ResolveClientAssets((root_ / "nowhere").string(), assets.string()); }, "nowhere");

	fs::remove(dist / "web_client.wasm");
	ExpectThrowWith([&] { ResolveClientAssets(dist.string(), assets.string()); }, "web_client.wasm");
	MakeDist(dist);

	// The expected asset names come from the dist index.html, not from a list in the code.
	fs::remove(assets / "Font[wght].ttf");
	ExpectThrowWith([&] { ResolveClientAssets(dist.string(), assets.string()); }, "Font[wght].ttf");
	WriteFile(dist / "index.html", R"(const assetsToPrefetch = [ "pbr.filamat" ];)");
	EXPECT_NO_THROW(ResolveClientAssets(dist.string(), assets.string()));

	WriteFile(dist / "index.html", "<html></html>");
	ExpectThrowWith([&] { ResolveClientAssets(dist.string(), assets.string()); }, "assetsToPrefetch");
}

TEST(WebAssetProbeParse, AssetsToPrefetchList)
{
	EXPECT_EQ(ParseAssetsToPrefetch(kIndexHtml), (std::vector<std::string>{ "Font[wght].ttf", "pbr.filamat" }));
	EXPECT_THROW(ParseAssetsToPrefetch("const assetsToPrefetch = [ \"a\", b ];"), std::runtime_error);
	EXPECT_THROW(ParseAssetsToPrefetch("const assetsToPrefetch = [ \"a\""), std::runtime_error);
	EXPECT_THROW(ParseAssetsToPrefetch("const assetsToPrefetch = [];"), std::runtime_error);
}

} // namespace
