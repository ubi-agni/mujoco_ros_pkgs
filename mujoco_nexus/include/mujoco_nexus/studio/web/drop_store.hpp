#pragma once

#include <cstddef>
#include <filesystem>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace mujoco_nexus::studio::web {

/// One file of a browser drop: the path relative to the dropped folder (forward slashes) and its bytes.
struct DroppedFile
{
	std::string name;
	std::vector<std::byte> bytes;
};

/**
 * @brief Holds the files of the newest model drop in a private temp directory and names the model file to load.
 *
 * The root model is picked like the stock viewer does: the only `.xml .urdf .mjb .mjz .zip` file wins; otherwise
 * among those at the shallowest depth the one named after its folder, then `scene.xml`, then the first by name.
 * An SRDF travels with its URDF and is never the root. The directory of the drop whose root was last taken stays
 * until the next drop's root is taken, so a model that is still loaded (or whose replacement failed to load) can
 * reload; older directories are removed, and the destructor removes the rest. Thread-safe.
 */
class DropStore
{
public:
	DropStore() = default;
	~DropStore();
	DropStore(const DropStore &)            = delete;
	DropStore &operator=(const DropStore &) = delete;

	/// Throws std::invalid_argument for a name that is empty, absolute, escapes the drop (`..`) or holds a backslash
	/// or NUL. Commit applies it to every file; callers can apply it as each file arrives.
	static void ValidateName(const std::string &name);

	/// Writes `files` below a fresh temp directory and makes the root model the one `TakeRoot` returns, replacing the
	/// previous drop. Throws std::invalid_argument for an empty, absolute or escaping name (`..`), a name with a
	/// backslash or NUL, or when no file is a loadable model; std::runtime_error when the disk write fails. Nothing
	/// is replaced when it throws.
	void Commit(const std::vector<DroppedFile> &files);

	/// The path of the root model of the newest drop, once; nullopt when none is waiting.
	std::optional<std::string> TakeRoot();

private:
	std::mutex mutex_;
	// Drop being delivered, the drop whose root was last taken, and the one before it.
	std::filesystem::path pending_dir_;
	std::filesystem::path taken_dir_;
	std::filesystem::path older_dir_;
	std::optional<std::string> root_;
};

} // namespace mujoco_nexus::studio::web
