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

/* Authors: David P. Leins */

#include <pybind11/pybind11.h>
#include <py_binding_tools/ros_msg_typecasters.h>

#include <memory>

#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_ros_mocap/mocap_plugin.hpp>

namespace py = pybind11;

namespace mujoco_nexus::ros::python::mocap {
namespace {

struct MocapPluginHandle
{
	explicit MocapPluginHandle(mujoco_nexus::PluginHandle handle) : handle(std::move(handle)) {}
	mujoco_nexus::PluginHandle handle;
};

std::shared_ptr<MocapPluginHandle> Bind(const py::object &plugin)
{
	auto handle = py::cast<mujoco_nexus::PluginHandle>(plugin);
	if (handle.Type() != "mujoco_nexus_ros_mocap/MocapPlugin") {
		throw py::type_error("plugin is not a MocapPlugin");
	}
	return std::make_shared<MocapPluginHandle>(std::move(handle));
}

void SetLastMocapState(MocapPluginHandle &handle, const mujoco_nexus::ros::mocap::MocapState &state)
{
	handle.handle.WithBackend<mujoco_nexus::ros::mocap::MocapPlugin>([&state](auto &plugin) {
		if (!plugin.SetLastMocapState(state)) {
			throw py::value_error("invalid MocapState");
		}
	});
}

} // namespace

PYBIND11_MODULE(pymujoco_ros_mocap, module)
{
	py::module_::import("_mujoco_nexus_ros");

	py::class_<MocapPluginHandle, std::shared_ptr<MocapPluginHandle>>(module, "MocapPlugin")
	    .def("get_current_mocaps_as_msg",
	         [](const MocapPluginHandle &handle) {
		         return handle.handle.WithBackend<mujoco_nexus::ros::mocap::MocapPlugin>(
		             [](const auto &plugin) { return plugin.GetCurrentMocapsAsMsg(); });
	         })
	    .def_property(
	        "mocap_state",
	        [](const MocapPluginHandle &handle) {
		        return handle.handle.WithBackend<mujoco_nexus::ros::mocap::MocapPlugin>(
		            [](const auto &plugin) { return plugin.GetLastMocapState(); });
	        },
	        &SetLastMocapState)
	    .def("__repr__", [](const MocapPluginHandle &plugin) {
		    return "<MocapPlugin name='" + plugin.handle.Name() + "' type='" + plugin.handle.Type() + "'>";
	    });

	module.def("bind", &Bind, py::arg("plugin"));
}

} // namespace mujoco_nexus::ros::python::mocap
