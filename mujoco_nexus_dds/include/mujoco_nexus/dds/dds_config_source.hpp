#pragma once

#include <mujoco_nexus/middleware/i_config_source.hpp>
#include <mujoco_nexus/model_edit_batch.hpp>

#include <map>
#include <optional>
#include <string>
#include <vector>

namespace mujoco_nexus::dds {

/// The DDS flavor's startup configuration: flat `key=value` pairs, the keys named as on the ROS parameter server
/// (`eval_mode`, `initial_joint_states.<joint>`, ...). Values are parsed on read; a value that does not parse as the
/// requested type reads as unset. Lists and joint values are comma-separated.
class DdsConfigSource final : public middleware::IConfigSource
{
public:
	DdsConfigSource() = default;
	explicit DdsConfigSource(std::map<std::string, std::string> values) : values_(std::move(values)) {}

	void Set(const std::string &key, const std::string &value) { values_[key] = value; }
	bool Has(const std::string &key) const { return values_.count(key) != 0; }

	std::optional<bool> GetBool(const std::string &key) const override;
	std::optional<int> GetInt(const std::string &key) const override;
	std::optional<double> GetDouble(const std::string &key) const override;
	std::optional<std::string> GetString(const std::string &key) const override;
	std::optional<std::vector<std::string>> GetStringList(const std::string &key) const override;

	/// `initial_joint_states.<joint>` and `initial_joint_velocities.<joint>`, as the ROS flavor reads them. Throws
	/// std::invalid_argument naming the key whose value is not a list of numbers.
	InitialJointStates ReadInitialJointStates() const;

private:
	std::map<std::string, std::string> values_;
};

} // namespace mujoco_nexus::dds
