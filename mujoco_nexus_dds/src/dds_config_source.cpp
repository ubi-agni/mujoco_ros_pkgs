#include <mujoco_nexus/dds/dds_config_source.hpp>

#include <cmath>
#include <exception>
#include <stdexcept>

namespace mujoco_nexus::dds {

namespace {

std::vector<std::string> SplitList(const std::string &value)
{
	std::vector<std::string> items;
	std::string::size_type begin = 0;
	while (begin <= value.size()) {
		const auto end = value.find(',', begin);
		items.push_back(value.substr(begin, end == std::string::npos ? std::string::npos : end - begin));
		if (end == std::string::npos) {
			break;
		}
		begin = end + 1;
	}
	return items;
}

std::map<std::string, std::vector<double>> ReadJointValues(const std::map<std::string, std::string> &values,
                                                           const std::string &prefix)
{
	std::map<std::string, std::vector<double>> joints;
	for (auto it = values.lower_bound(prefix); it != values.end() && it->first.rfind(prefix, 0) == 0; ++it) {
		std::vector<double> numbers;
		for (const auto &item : SplitList(it->second)) {
			try {
				std::size_t consumed = 0;
				numbers.push_back(std::stod(item, &consumed));
				if (consumed != item.size()) {
					throw std::invalid_argument(item);
				}
			} catch (const std::exception &) {
				throw std::invalid_argument(it->first + " must be a comma-separated list of numbers, got '" + it->second +
				                            "'");
			}
		}
		joints[it->first.substr(prefix.size())] = std::move(numbers);
	}
	return joints;
}

} // namespace

std::optional<bool> DdsConfigSource::GetBool(const std::string &key) const
{
	const auto value = GetString(key);
	if (!value) {
		return std::nullopt;
	}
	if (*value == "true" || *value == "1") {
		return true;
	}
	if (*value == "false" || *value == "0") {
		return false;
	}
	return std::nullopt;
}

std::optional<int> DdsConfigSource::GetInt(const std::string &key) const
{
	const auto value = GetString(key);
	if (!value) {
		return std::nullopt;
	}
	try {
		std::size_t consumed = 0;
		const int parsed     = std::stoi(*value, &consumed);
		return consumed == value->size() ? std::optional<int>(parsed) : std::nullopt;
	} catch (const std::exception &) {
		return std::nullopt;
	}
}

std::optional<double> DdsConfigSource::GetDouble(const std::string &key) const
{
	const auto value = GetString(key);
	if (!value) {
		return std::nullopt;
	}
	try {
		std::size_t consumed = 0;
		const double parsed  = std::stod(*value, &consumed);
		return consumed == value->size() && std::isfinite(parsed) ? std::optional<double>(parsed) : std::nullopt;
	} catch (const std::exception &) {
		return std::nullopt;
	}
}

std::optional<std::string> DdsConfigSource::GetString(const std::string &key) const
{
	const auto it = values_.find(key);
	return it == values_.end() ? std::nullopt : std::optional<std::string>(it->second);
}

std::optional<std::vector<std::string>> DdsConfigSource::GetStringList(const std::string &key) const
{
	const auto value = GetString(key);
	if (!value) {
		return std::nullopt;
	}
	return value->empty() ? std::vector<std::string>{} : SplitList(*value);
}

InitialJointStates DdsConfigSource::ReadInitialJointStates() const
{
	InitialJointStates states;
	states.positions  = ReadJointValues(values_, "initial_joint_states.");
	states.velocities = ReadJointValues(values_, "initial_joint_velocities.");
	return states;
}

} // namespace mujoco_nexus::dds
