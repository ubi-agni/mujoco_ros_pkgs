#include <mujoco_nexus/studio/web/drop_store.hpp>

#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <map>
#include <stdexcept>
#include <string_view>
#include <system_error>
#include <utility>

namespace mujoco_nexus::studio::web {

namespace {

namespace fs = std::filesystem;

constexpr std::string_view kModelExtensions[] = { ".xml", ".urdf", ".mjb", ".mjz", ".zip" };

bool HasModelExtension(const std::string &name)
{
	std::string lower(name);
	std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char c) { return std::tolower(c); });
	return std::any_of(std::begin(kModelExtensions), std::end(kModelExtensions), [&](std::string_view extension) {
		return lower.size() >= extension.size() &&
		       lower.compare(lower.size() - extension.size(), extension.size(), extension) == 0;
	});
}

std::vector<std::string> Split(const std::string &name)
{
	std::vector<std::string> parts;
	std::size_t start = 0;
	for (;;) {
		const std::size_t slash = name.find('/', start);
		parts.push_back(name.substr(start, slash == std::string::npos ? slash : slash - start));
		if (slash == std::string::npos) {
			return parts;
		}
		start = slash + 1;
	}
}

} // namespace

/// The names come from a browser: they must stay inside the drop directory.
void DropStore::ValidateName(const std::string &name)
{
	if (name.find('\0') != std::string::npos || name.find('\\') != std::string::npos) {
		throw std::invalid_argument("dropped file name '" + name + "' has a backslash or NUL");
	}
	for (const std::string &part : Split(name)) {
		if (part.empty() || part == "." || part == "..") {
			throw std::invalid_argument("dropped file name '" + name + "' is empty, absolute or leaves the drop");
		}
	}
}

namespace {

/// Same choice as the stock viewer's `_pick_drop_root`.
std::optional<std::string> PickRoot(const std::vector<std::string> &names)
{
	std::vector<std::string> candidates;
	std::copy_if(names.begin(), names.end(), std::back_inserter(candidates), HasModelExtension);
	if (candidates.empty()) {
		return std::nullopt;
	}
	if (candidates.size() == 1) {
		return candidates.front();
	}
	const auto depth = [](const std::string &name) { return std::count(name.begin(), name.end(), '/'); };
	const auto shallowest =
	    depth(*std::min_element(candidates.begin(), candidates.end(),
	                            [&](const std::string &a, const std::string &b) { return depth(a) < depth(b); }));
	std::vector<std::string> shallow;
	std::copy_if(candidates.begin(), candidates.end(), std::back_inserter(shallow),
	             [&](const std::string &name) { return depth(name) == shallowest; });
	std::sort(shallow.begin(), shallow.end());
	for (const std::string &name : shallow) {
		const std::vector<std::string> parts = Split(name);
		if (parts.size() > 1 && fs::path(parts.back()).stem() == parts[parts.size() - 2]) {
			return name;
		}
	}
	for (const std::string &name : shallow) {
		if (Split(name).back() == "scene.xml") {
			return name;
		}
	}
	return shallow.front();
}

void RemoveTree(const fs::path &dir)
{
	if (!dir.empty()) {
		std::error_code ignored;
		fs::remove_all(dir, ignored);
	}
}

} // namespace

DropStore::~DropStore()
{
	RemoveTree(pending_dir_);
	RemoveTree(taken_dir_);
	RemoveTree(older_dir_);
}

void DropStore::Commit(const std::vector<DroppedFile> &files)
{
	// Later frames of one name replace earlier ones, as in the stock viewer.
	std::map<std::string, const DroppedFile *> by_name;
	for (const DroppedFile &file : files) {
		ValidateName(file.name);
		by_name[file.name] = &file;
	}
	std::vector<std::string> names;
	for (const auto &entry : by_name) {
		names.push_back(entry.first);
	}
	const std::optional<std::string> root = PickRoot(names);
	if (!root) {
		throw std::invalid_argument("the drop holds no model file (.xml, .urdf, .mjb, .mjz or .zip)" +
		                            std::string(names.empty() ? "" : "; an SRDF needs its URDF in the same drop"));
	}

	std::string pattern = (fs::temp_directory_path() / "mujoco_ros_drop_XXXXXX").string();
	if (::mkdtemp(pattern.data()) == nullptr) {
		throw std::runtime_error("cannot create a temp directory for the dropped files: " +
		                         std::error_code(errno, std::generic_category()).message());
	}
	const fs::path dir(pattern);
	try {
		for (const auto &[name, file] : by_name) {
			const fs::path target = dir / name;
			fs::create_directories(target.parent_path());
			std::ofstream out(target, std::ios::binary);
			out.write(reinterpret_cast<const char *>(file->bytes.data()),
			          static_cast<std::streamsize>(file->bytes.size()));
			out.close();
			if (!out) {
				throw std::runtime_error("cannot write the dropped file '" + target.string() + "'");
			}
		}
	} catch (...) {
		RemoveTree(dir);
		throw;
	}

	const std::lock_guard<std::mutex> lock(mutex_);
	// A drop nobody took is superseded; the directories of taken drops outlive their replacement (see TakeRoot).
	RemoveTree(pending_dir_);
	pending_dir_ = dir;
	root_        = (dir / *root).string();
}

std::optional<std::string> DropStore::TakeRoot()
{
	const std::lock_guard<std::mutex> lock(mutex_);
	if (!root_) {
		return std::nullopt;
	}
	// The model loaded so far keeps its files: the new one may be refused or fail to compile.
	RemoveTree(older_dir_);
	older_dir_ = std::move(taken_dir_);
	taken_dir_ = std::move(pending_dir_);
	pending_dir_.clear();
	return std::exchange(root_, std::nullopt);
}

} // namespace mujoco_nexus::studio::web
