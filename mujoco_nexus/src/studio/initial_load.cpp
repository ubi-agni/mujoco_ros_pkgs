#include <mujoco_nexus/studio/initial_load.hpp>

#include <mujoco_nexus/studio/description_prepare.hpp>

#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace mujoco_nexus::studio {

namespace {

std::string ReadFile(const std::string &path, const char *what)
{
	std::ifstream in(path, std::ios::binary);
	if (!in) {
		throw std::runtime_error(std::string("Initial load: failed to read ") + what + " '" + path + "'");
	}
	std::ostringstream text;
	text << in.rdbuf();
	return text.str();
}

std::string FilePath(const DescriptionSource &source, const char *what)
{
	if (source.kind != DescriptionSource::Kind::kFile) {
		throw std::runtime_error(std::string("Initial load: the ") + what +
		                         " must be a file; topic sources need a middleware flavor");
	}
	return source.path;
}

} // namespace

InitialLoad ResolveInitialLoad(const std::string &modelfile, const std::optional<DescriptionBundle> &bundle)
{
	if (!bundle.has_value()) {
		return { modelfile, "", std::nullopt };
	}

	const std::string urdf = FilePath(bundle->urdf, "URDF");
	const std::string srdf = bundle->srdf.has_value() ? FilePath(*bundle->srdf, "SRDF") : "";

	ResolvedDescriptionTexts texts;
	texts.urdf_text = ReadFile(urdf, "URDF");
	if (!srdf.empty()) {
		texts.srdf_text = ReadFile(srdf, "SRDF");
	}
	const std::filesystem::path urdf_dir = std::filesystem::path(urdf).parent_path();
	texts.base_dir                       = urdf_dir.empty() ? "." : urdf_dir.string();
	return ConvertResolvedDescription(modelfile, texts, *bundle);
}

} // namespace mujoco_nexus::studio
