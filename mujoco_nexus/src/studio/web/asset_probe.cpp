#include <mujoco_nexus/studio/web/asset_probe.hpp>

#include <sys/wait.h>

#include <cctype>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <optional>
#include <sstream>
#include <stdexcept>

#if MJR_ROS_VERSION == ROS_1
#include <ros/package.h>
#else
#include <ament_index_cpp/get_package_share_directory.hpp>
#endif

namespace mujoco_nexus::studio::web {

namespace {

namespace fs = std::filesystem;

constexpr char kInstallHint[] = "pip install mujoco-studio==4.1.0 mujoco-studio-wasm==4.1.0";
constexpr char kOverlayEnv[]  = "MUJOCO_ROS_WEB_CLIENT_INDEX";

// Single-quoted for /bin/sh, so the scripts use double quotes only.
constexpr char kWasmProbe[]   = "import mujoco_studio_wasm as m; print(\"version=\" + m.__version__); "
                                "print(\"dir=\" + m.DIST_DIR)";
constexpr char kStudioProbe[] = "import os, mujoco.studio as s; print(\"version=\" + s.__version__); "
                                "print(\"dir=\" + os.path.dirname(s.__file__))";

struct Located
{
	std::string version;
	std::string dir;
};

std::string Hint()
{
	return std::string(". Install the browser client with: ") + kInstallHint;
}

/// Runs `script` with python3 from PATH and reads the "version=" and "dir=" lines it prints.
Located Probe(const std::string &package, const char *script)
{
	const std::string command = std::string("python3 -c '") + script + "' 2>&1";
	FILE *pipe                = popen(command.c_str(), "r");
	if (pipe == nullptr) {
		throw std::runtime_error("cannot run python3 to locate pip package " + package + ": " + std::strerror(errno) +
		                         Hint());
	}
	std::string output;
	char chunk[4096];
	std::size_t n = 0;
	while ((n = std::fread(chunk, 1, sizeof(chunk), pipe)) > 0) {
		if (output.size() < (64u << 10)) {
			output.append(chunk, n);
		}
	}
	const int status = pclose(pipe);
	if (status == -1 || !WIFEXITED(status) || WEXITSTATUS(status) != 0) {
		throw std::runtime_error("python3 cannot import pip package " + package + " (" + output.substr(0, 512) + ")" +
		                         Hint());
	}

	Located located;
	std::istringstream lines(output);
	for (std::string line; std::getline(lines, line);) {
		if (line.rfind("version=", 0) == 0) {
			located.version = line.substr(8);
		} else if (line.rfind("dir=", 0) == 0) {
			located.dir = line.substr(4);
		}
	}
	if (located.version.empty() || located.dir.empty()) {
		throw std::runtime_error("unexpected output from python3 locating pip package " + package + ": " +
		                         output.substr(0, 512) + Hint());
	}
	if (located.version != kWebClientVersion) {
		throw std::runtime_error("pip package " + package + " is version " + located.version + ", the web viewer needs " +
		                         kWebClientVersion + Hint());
	}
	return located;
}

/// `hint` is appended for directories located through pip.
void RequireFiles(const fs::path &dir, const std::vector<std::string> &names, const std::string &what,
                  const std::string &hint)
{
	std::error_code ec;
	if (!fs::is_directory(dir, ec)) {
		throw std::runtime_error("web viewer " + what + " directory " + dir.string() + " does not exist" + hint);
	}
	std::string missing;
	for (const std::string &name : names) {
		if (!fs::is_regular_file(dir / name, ec)) {
			missing += (missing.empty() ? "" : ", ") + name;
		}
	}
	if (!missing.empty()) {
		throw std::runtime_error("web viewer " + what + " directory " + dir.string() + " lacks " + missing + hint);
	}
}

std::string ReadFile(const fs::path &path)
{
	std::ifstream in(path, std::ios::binary);
	std::ostringstream content;
	content << in.rdbuf();
	if (!in) {
		throw std::runtime_error("cannot read " + path.string());
	}
	return content.str();
}

std::optional<fs::path> ExistingFile(const fs::path &path)
{
	std::error_code ec;
	if (fs::is_regular_file(path, ec)) {
		return path;
	}
	return std::nullopt;
}

/// Packaged overlay of stock index.html (client-local screenshot). Env wins, then share, then build-tree default.
/// Set `MUJOCO_ROS_WEB_CLIENT_INDEX=-` to keep the stock pip index (tests / opt-out).
std::optional<fs::path> FindIndexOverlay()
{
	if (const char *env = std::getenv(kOverlayEnv); env != nullptr) {
		if (env[0] == '\0' || std::strcmp(env, "-") == 0) {
			return std::nullopt;
		}
		if (auto path = ExistingFile(env)) {
			return path;
		}
		throw std::runtime_error(std::string(kOverlayEnv) + " does not point at a readable index.html: " + env);
	}
	try {
#if MJR_ROS_VERSION == ROS_1
		const std::string share = ros::package::getPath("mujoco_nexus");
		if (!share.empty()) {
			if (auto path = ExistingFile(fs::path(share) / "web_client" / "index.html")) {
				return path;
			}
		}
#else
		if (auto path = ExistingFile(fs::path(ament_index_cpp::get_package_share_directory("mujoco_nexus")) /
		                             "web_client" / "index.html")) {
			return path;
		}
#endif
	} catch (const std::exception &) {
		// Share not on the index yet (unit tests, plain CMake); fall through to the compile-time path.
	}
#ifdef MJR_WEB_CLIENT_INDEX_DEFAULT
	if (auto path = ExistingFile(MJR_WEB_CLIENT_INDEX_DEFAULT)) {
		return path;
	}
#endif
	return std::nullopt;
}

void LinkOrCopy(const fs::path &from, const fs::path &to)
{
	std::error_code ec;
	fs::remove(to, ec);
	fs::create_symlink(from, to, ec);
	if (!ec) {
		return;
	}
	fs::copy_file(from, to, fs::copy_options::overwrite_existing);
}

/// Pip dist + overlay index → cache dir the listener can serve as a normal dist_dir.
fs::path StageClientDist(const fs::path &pip_dist, const fs::path &overlay_index)
{
	const auto stamp     = fs::file_size(overlay_index);
	const fs::path stage = fs::temp_directory_path() / "mujoco_ros_web_client" /
	                       (std::string(kWebClientVersion) + "-" + std::to_string(stamp));
	fs::create_directories(stage);
	for (const char *name : { "web_client.wasm", "web_client.js", "favicon.ico" }) {
		const fs::path src = pip_dist / name;
		std::error_code ec;
		if (fs::is_regular_file(src, ec)) {
			LinkOrCopy(src, stage / name);
		}
	}
	fs::copy_file(overlay_index, stage / "index.html", fs::copy_options::overwrite_existing);
	return stage;
}

} // namespace

std::vector<std::string> ParseAssetsToPrefetch(const std::string &index_html)
{
	const std::string key = "assetsToPrefetch";
	auto malformed  = [] { return std::runtime_error("malformed assetsToPrefetch list in the client index.html"); };
	auto skip_space = [&](std::size_t pos) {
		while (pos < index_html.size() && std::isspace(static_cast<unsigned char>(index_html[pos]))) {
			++pos;
		}
		return pos;
	};

	for (std::size_t at = index_html.find(key); at != std::string::npos; at = index_html.find(key, at + 1)) {
		std::size_t pos = skip_space(at + key.size());
		if (pos >= index_html.size() || index_html[pos] != '=') {
			continue;
		}
		pos = skip_space(pos + 1);
		if (pos >= index_html.size() || index_html[pos] != '[') {
			continue;
		}
		// File names may contain brackets ("Font[wght].ttf"), so the list is read as quoted strings.
		std::vector<std::string> names;
		for (pos = skip_space(pos + 1);; pos = skip_space(pos)) {
			if (pos >= index_html.size()) {
				throw malformed();
			}
			const char c = index_html[pos];
			if (c == ']') {
				break;
			}
			if (c == ',') {
				++pos;
				continue;
			}
			if (c != '"' && c != '\'') {
				throw malformed();
			}
			const std::size_t end = index_html.find(c, pos + 1);
			if (end == std::string::npos) {
				throw malformed();
			}
			names.push_back(index_html.substr(pos + 1, end - pos - 1));
			pos = end + 1;
		}
		if (names.empty()) {
			throw malformed();
		}
		return names;
	}
	throw std::runtime_error("the client index.html has no assetsToPrefetch list");
}

ClientAssets ResolveClientAssets(const std::string &dist_override, const std::string &assets_override)
{
	ClientAssets assets;
	std::string dist_hint;
	if (dist_override.empty()) {
		const Located wasm  = Probe("mujoco-studio-wasm", kWasmProbe);
		assets.dist_version = wasm.version;
		dist_hint           = Hint();
		if (const auto overlay = FindIndexOverlay()) {
			assets.dist_dir = StageClientDist(wasm.dir, *overlay).string();
		} else {
			assets.dist_dir = wasm.dir;
		}
	} else {
		assets.dist_dir = dist_override;
	}
	RequireFiles(assets.dist_dir, { "index.html", "web_client.wasm" }, "client", dist_hint);
	const std::vector<std::string> expected = ParseAssetsToPrefetch(ReadFile(fs::path(assets.dist_dir) / "index.html"));

	std::string assets_hint;
	if (assets_override.empty()) {
		const Located studio  = Probe("mujoco-studio", kStudioProbe);
		assets.assets_dir     = (fs::path(studio.dir) / "assets").string();
		assets.assets_version = studio.version;
		assets_hint           = Hint();
	} else {
		assets.assets_dir = assets_override;
	}
	RequireFiles(assets.assets_dir, expected, "assets", assets_hint);
	return assets;
}

} // namespace mujoco_nexus::studio::web
