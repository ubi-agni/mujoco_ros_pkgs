/*********************************************************************
 * Software License Agreement (BSD 3-Clause License)
 *
 *  Copyright (c) 2022-2026, Bielefeld University
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of Bielefeld University nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/

/* Authors: David P. Leins*/

#include <mujoco_nexus/ros/ros_one/plugin_utils.hpp>

#include <utility>

namespace mujoco_nexus::ros::plugin_utils {

namespace {

std::unique_ptr<pluginlib::ClassLoader<MujocoPlugin>> plugin_loader_ptr_;
int plugin_loader_refcount_ = 0;

class FailedPluginAdapter final : public IPluginAdapter
{
public:
	FailedPluginAdapter(std::string name, std::string type, std::string error)
	    : name_(std::move(name)), type_(std::move(type)), error_(std::move(error))
	{
	}

	const std::string &Name() const override { return name_; }
	const std::string &Type() const override { return type_; }
	bool Load(const mjModel *, mjData *, std::string &error) override
	{
		error = error_;
		return false;
	}
	void Control(const mjModel *, mjData *) override {}
	void Passive(const mjModel *, mjData *) override {}
	void Render(const mjModel *, mjData *, mjvScene *) override {}
	void LastStage(const mjModel *, mjData *) override {}
	void Reset() override {}
	void GeometryChanged(const mjModel *, mjData *, int) override {}
	PluginStat Statistics() const override { return { name_, type_ }; }

private:
	std::string name_;
	std::string type_;
	std::string error_;
};

} // namespace

bool ParsePlugins(const ::ros::NodeHandle *nh, XmlRpc::XmlRpcValue &plugin_config_rpc)
{
	std::string param_path;
	if (nh->searchParam(MUJOCO_PLUGIN_PARAM_NAME, param_path) ||
	    ::ros::param::search(MUJOCO_PLUGIN_PARAM_NAME, param_path)) {
		ROS_DEBUG_STREAM_NAMED("mujoco_ros_pluginloader", "Found MujocoPlugins param under " << param_path);
	} else {
		ROS_INFO_NAMED("mujoco_ros_pluginloader", "No plugins to load listed in parameter server!");
		return false;
	}

	ROS_DEBUG_NAMED("mujoco_ros_plugin_loader", "Initializing plugin loader ... ");

	nh->getParam(param_path, plugin_config_rpc);

	if (plugin_config_rpc.getType() != XmlRpc::XmlRpcValue::TypeArray) {
		ROS_ERROR_STREAM_NAMED("mujoco_ros_plugin_loader", "Error while parsing MujocoPlugins rosparam: wrong type.");
		ROS_DEBUG_STREAM_NAMED("mujoco_ros_plugin_loader", "MujocoPlugins rosparam should be of type '"
		                                                       << XmlRpc::XmlRpcValue::TypeArray << "', but got type '"
		                                                       << plugin_config_rpc.getType() << "' (yaml array)!");
		return false;
	}
	return true;
}

RosPluginAdapterFactory::RosPluginAdapterFactory(ros_one::RosServerContext &context) : context_(context)
{
	InitPluginLoader();
}

RosPluginAdapterFactory::~RosPluginAdapterFactory()
{
	UnloadPluginloader();
}

std::vector<std::unique_ptr<IPluginAdapter>> RosPluginAdapterFactory::CreateAdapters()
{
	std::vector<std::unique_ptr<IPluginAdapter>> adapters;
	XmlRpc::XmlRpcValue config;
	if (!ParsePlugins(&context_.node_handle(), config)) {
		return adapters;
	}

	for (int index = 0; index < config.size(); ++index) {
		const std::string name = "plugin_" + std::to_string(index);
		if (config[index].getType() != XmlRpc::XmlRpcValue::TypeStruct || !config[index].hasMember("type")) {
			adapters.emplace_back(std::make_unique<FailedPluginAdapter>(
			    name, "", "ROS 1 plugin configuration entry must be a struct with a type"));
			continue;
		}

		const std::string type = static_cast<std::string>(config[index]["type"]);
		try {
			auto plugin = MujocoPluginPtr(plugin_loader_ptr_->createUnmanagedInstance(type));
			plugin->Init(config[index], context_.node_handle().getNamespace(), context_);
			adapters.emplace_back(std::make_unique<RosPluginAdapter>(std::move(plugin)));
		} catch (const pluginlib::PluginlibException &ex) {
			adapters.emplace_back(std::make_unique<FailedPluginAdapter>(name, type, ex.what()));
		}
	}
	return adapters;
}

void InitPluginLoader()
{
	// Refcount: overlapping factory lifetimes (e.g. unique_ptr reassignment constructs the new server before
	// destroying the old) must not replace/destroy the ClassLoader while plugins of another factory still use it.
	if (plugin_loader_refcount_ == 0) {
		// NOLINTBEGIN(clang-analyzer-optin.cplusplus.VirtualCall)
		plugin_loader_ptr_ = std::make_unique<pluginlib::ClassLoader<mujoco_nexus::ros::MujocoPlugin>>(
		    "mujoco_ros", "mujoco_nexus::ros::MujocoPlugin");
		// NOLINTEND(clang-analyzer-optin.cplusplus.VirtualCall)
	}
	++plugin_loader_refcount_;
}

void UnloadPluginloader()
{
	if (plugin_loader_refcount_ == 0) {
		return;
	}
	if (--plugin_loader_refcount_ == 0) {
		plugin_loader_ptr_.reset();
	}
}

} // namespace mujoco_nexus::ros::plugin_utils
