#pragma once

#include <cstdio>
#include <string>
#include <utility>

namespace mujoco_nexus::studio {

/**
 * The converted models of the two newest dropped URDFs: the loaded one and its replacement. A replacement that fails
 * to load leaves the loaded model's file, so a file is removed only once two newer ones exist. Everything still held is
 * removed on destruction. Only the thread that loads dropped models touches it.
 */
class DroppedModelFiles
{
public:
	DroppedModelFiles()                                     = default;
	DroppedModelFiles(const DroppedModelFiles &)            = delete;
	DroppedModelFiles &operator=(const DroppedModelFiles &) = delete;
	~DroppedModelFiles()
	{
		Remove(older_);
		Remove(newest_);
	}

	/// Takes ownership of the converted file of a dropped model. An empty path (the drop needed no conversion) changes
	/// nothing.
	void Adopt(std::string temp_file)
	{
		if (temp_file.empty()) {
			return;
		}
		Remove(older_);
		older_  = std::move(newest_);
		newest_ = std::move(temp_file);
	}

	const std::string &newest() const { return newest_; }
	const std::string &older() const { return older_; }

private:
	static void Remove(const std::string &path)
	{
		if (!path.empty()) {
			std::remove(path.c_str());
		}
	}

	std::string older_;
	std::string newest_;
};

} // namespace mujoco_nexus::studio
