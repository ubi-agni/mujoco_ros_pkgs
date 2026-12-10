#include <mujoco_nexus/studio/dropped_model.hpp>

#include <mujoco_nexus/studio/description_prepare.hpp>

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace mujoco_nexus::studio {

namespace {

namespace fs = std::filesystem;

bool HasExtension(const fs::path &path, const std::string &extension)
{
	std::string lower = path.extension().string();
	std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char c) { return std::tolower(c); });
	return lower == extension;
}

std::string ReadFile(const fs::path &path)
{
	std::ifstream in(path, std::ios::binary);
	if (!in) {
		throw std::runtime_error("Dropped model: cannot read '" + path.string() + "'");
	}
	std::ostringstream bytes;
	bytes << in.rdbuf();
	return bytes.str();
}

/// The SRDF a dropped URDF travels with: `<stem>.srdf`, else the only `.srdf` in its directory.
std::optional<fs::path> FindSrdf(const fs::path &urdf)
{
	std::vector<fs::path> srdfs;
	for (const auto &entry : fs::directory_iterator(urdf.parent_path())) {
		if (entry.is_regular_file() && HasExtension(entry.path(), ".srdf")) {
			srdfs.push_back(entry.path());
		}
	}
	for (const fs::path &srdf : srdfs) {
		if (srdf.stem() == urdf.stem()) {
			return srdf;
		}
	}
	if (srdfs.size() > 1) {
		throw std::runtime_error("Dropped model: several SRDF files sit next to '" + urdf.filename().string() +
		                         "' and none is named like it");
	}
	return srdfs.empty() ? std::nullopt : std::optional<fs::path>(srdfs.front());
}

} // namespace

DroppedModelLoad PrepareDroppedModel(const std::string &model_file, const DescriptionBundle &options)
{
	const fs::path path(model_file);
	if (!HasExtension(path, ".urdf")) {
		return { model_file, {} };
	}
	ResolvedDescriptionTexts texts;
	texts.urdf_text = ReadFile(path);
	if (const std::optional<fs::path> srdf = FindSrdf(path)) {
		texts.srdf_text = ReadFile(*srdf);
	}
	texts.base_dir         = path.parent_path().string();
	const InitialLoad load = ConvertResolvedDescription("", texts, options);
	return { load.model_file, load.temp_file };
}

} // namespace mujoco_nexus::studio
