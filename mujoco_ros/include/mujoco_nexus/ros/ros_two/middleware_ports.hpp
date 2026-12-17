#pragma once

#include <mujoco_nexus/middleware/i_config_source.hpp>

#include <rclcpp/rclcpp.hpp>

#include <optional>
#include <string>
#include <vector>

namespace mujoco_nexus::ros::ros_two {

/// ROS 2 flavor adapter for the IConfigSource port: reads the server node parameters.
/// Flavor-private; the Core only sees the port.
class RosConfigSource final : public mujoco_nexus::middleware::IConfigSource
{
public:
	explicit RosConfigSource(rclcpp::Node &node) : node_(node) {}

	std::optional<bool> GetBool(const std::string &key) const override
	{
		return Read<bool>(key, rclcpp::ParameterType::PARAMETER_BOOL,
		                  [](const rclcpp::Parameter &p) { return p.as_bool(); });
	}
	std::optional<int> GetInt(const std::string &key) const override
	{
		return Read<int>(key, rclcpp::ParameterType::PARAMETER_INTEGER,
		                 [](const rclcpp::Parameter &p) { return static_cast<int>(p.as_int()); });
	}
	std::optional<double> GetDouble(const std::string &key) const override
	{
		rclcpp::Parameter param;
		if (!node_.get_parameter(key, param)) {
			return std::nullopt;
		}
		if (param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
			return static_cast<double>(param.as_int());
		}
		if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
			return param.as_double();
		}
		return std::nullopt;
	}
	std::optional<std::string> GetString(const std::string &key) const override
	{
		return Read<std::string>(key, rclcpp::ParameterType::PARAMETER_STRING,
		                         [](const rclcpp::Parameter &p) { return p.as_string(); });
	}
	std::optional<std::vector<std::string>> GetStringList(const std::string &key) const override
	{
		return Read<std::vector<std::string>>(key, rclcpp::ParameterType::PARAMETER_STRING_ARRAY,
		                                      [](const rclcpp::Parameter &p) { return p.as_string_array(); });
	}

private:
	template <typename T, typename Extract>
	std::optional<T> Read(const std::string &key, rclcpp::ParameterType type, Extract &&extract) const
	{
		rclcpp::Parameter param;
		if (!node_.get_parameter(key, param) || param.get_type() != type) {
			return std::nullopt;
		}
		return extract(param);
	}

	rclcpp::Node &node_;
};

} // namespace mujoco_nexus::ros::ros_two
