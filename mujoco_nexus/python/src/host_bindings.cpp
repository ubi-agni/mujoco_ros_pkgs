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

#include <mujoco_nexus/python/host.hpp>

#include <mujoco_nexus/description_converter.hpp>

namespace mujoco_nexus::python {
namespace {

class TempMjbFileGuard
{
public:
	explicit TempMjbFileGuard(const std::string &path) : path_(path) {}
	~TempMjbFileGuard() { std::remove(path_.c_str()); }

private:
	const std::string &path_;
};

} // namespace

void DefineLoadModelFromDescription(py::module_ &module, mujoco_nexus::PackageResolver resolver)
{
	module.def(
	    "load_model_from_description",
	    [resolver = std::move(resolver)](const std::string &urdf_path, const std::string &srdf_path,
	                                     bool generate_actuators, const std::string &attach_prefix) {
		    mujoco_nexus::MeshPrepOptions mesh_options;
		    mesh_options.package_resolver = resolver;
		    std::string tmp_path = mujoco_nexus::SaveDescriptionToTempMjb(urdf_path, srdf_path, nullptr, mesh_options,
		                                                                  generate_actuators, attach_prefix);
		    TempMjbFileGuard tmp_file_guard(tmp_path);
		    py::object mujoco_module = py::module_::import("mujoco");
		    py::object model         = mujoco_module.attr("MjModel").attr("from_binary_path")(tmp_path);
		    py::object data          = mujoco_module.attr("MjData")(model);
		    return py::make_tuple(model, data);
	    },
	    py::arg("urdf_path"), py::arg("srdf_path"), py::arg("generate_actuators") = false,
	    py::arg("attach_prefix") = std::string(""),
	    "Derive a compiled MuJoCo model+data from URDF/SRDF, with no simulation required. "
	    "Set generate_actuators to derive native MuJoCo actuators from ros2_control command interfaces. "
	    "Set attach_prefix to namespace composed model names.");
}

void InitHostCommon(py::module_ &module)
{
	py::class_<PhysicsLock>(module, "_PhysicsLock", py::module_local())
	    .def("__enter__",
	         [](const PhysicsLock &lock) {
		         lock.Enter();
		         return lock;
	         })
	    .def("__exit__", [](const PhysicsLock &lock, const py::object &, const py::object &, const py::object &) {
		    lock.Exit();
		    return false;
	    });

	py::class_<BatchEditContext>(module, "_BatchEdit", py::module_local())
	    .def("__enter__",
	         [](const BatchEditContext &batch) {
		         batch.Enter();
		         return batch;
	         })
	    .def("__exit__", [](const BatchEditContext &batch, const py::object &type, const py::object &,
	                        const py::object &) { return batch.Exit(type); });

	py::class_<LiveView>(module, "_LiveView", py::module_local())
	    .def("__getattr__", &LiveView::Get)
	    .def("__setattr__", &LiveView::Set)
	    .def("__dir__", [](const LiveView &view) { return ViewFieldNames(view.kind); });

	py::class_<SimInfo>(module, "_SimInfo", py::module_local())
	    .def_readonly("model_path", &SimInfo::model_path)
	    .def_readonly("model_valid", &SimInfo::model_valid)
	    .def_readonly("paused", &SimInfo::paused)
	    .def_readonly("pending_sim_steps", &SimInfo::pending_sim_steps)
	    .def_readonly("rt_setting", &SimInfo::rt_setting)
	    .def("__repr__", [](const SimInfo &info) {
		    return "<SimInfo model_path='" + info.model_path + "' model_valid=" + (info.model_valid ? "true" : "false") +
		           " paused=" + (info.paused ? "true" : "false") + ">";
	    });
}

} // namespace mujoco_nexus::python
