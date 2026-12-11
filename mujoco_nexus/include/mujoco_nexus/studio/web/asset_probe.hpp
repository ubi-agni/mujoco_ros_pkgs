#pragma once

#include <string>
#include <vector>

namespace mujoco_nexus::studio::web {

/// The one MuJoCo version the browser client, its assets and the server protocol share.
inline constexpr char kWebClientVersion[] = "4.0.1";

/// Where the web viewer's browser client and its Studio assets are served from.
struct ClientAssets
{
	/// Holds index.html and web_client.wasm, served at `/`.
	std::string dist_dir;
	/// `__version__` of pip `mujoco-studio-wasm`; empty when `dist_dir` was overridden.
	std::string dist_version;
	/// Holds the fonts, materials and IBL the client fetches from `/assets/`.
	std::string assets_dir;
	/// `__version__` of pip `mujoco-studio`; empty when `assets_dir` was overridden.
	std::string assets_version;
};

/**
 * @brief Locates the browser client (`dist_dir`) and the Studio assets (`assets_dir`).
 *
 * An empty override runs `python3` from `PATH` once to print the pip package's directory and version
 * (`mujoco_studio_wasm.DIST_DIR`; the `mujoco.studio` package dir plus `/assets`), which must be kWebClientVersion.
 * When the packaged `web_client/index.html` overlay is present (or `MUJOCO_ROS_WEB_CLIENT_INDEX` points at one), the
 * pip dist is staged into a cache dir with that overlay so browsers get client-local screenshot without forking wasm.
 * A non-empty override is used as is (caller owns the full tree; no overlay). Either way the dist dir must hold
 * index.html and web_client.wasm, and the assets dir every file the dist index.html lists in `assetsToPrefetch`.
 * Throws std::runtime_error otherwise; errors about a missing or wrong package carry the pip install hint.
 */
ClientAssets ResolveClientAssets(const std::string &dist_override, const std::string &assets_override);

/// The `assetsToPrefetch` file names of a client index.html. Throws std::runtime_error when the list is missing or
/// malformed.
std::vector<std::string> ParseAssetsToPrefetch(const std::string &index_html);

} // namespace mujoco_nexus::studio::web
