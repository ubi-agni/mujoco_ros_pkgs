/*********************************************************************
 * Software License Agreement (BSD 3-Clause License)
 *
 *  Copyright (c) 2022-2026, Bielefeld University
 *  Copyright (c) 2026, Neura Robotics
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
 *   * Neither the name of Bielefeld University nor Neura Robotics nor the names of their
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

#include <mujoco_nexus/python/bindings.hpp>

#include <mujoco_nexus/plugin_adapter.hpp>
#include <mujoco_nexus/runtime_options.hpp>

#include <string>

namespace mujoco_nexus::python {
void InitEnvStructs(py::module_ &module)
{
	py::class_<RuntimeOptionsSnapshot>(module, "RuntimeOptionsSnapshot", py::module_local())
	    .def_readonly("integrator", &RuntimeOptionsSnapshot::integrator)
	    .def_readonly("cone", &RuntimeOptionsSnapshot::cone)
	    .def_readonly("jacobian", &RuntimeOptionsSnapshot::jacobian)
	    .def_readonly("solver", &RuntimeOptionsSnapshot::solver)
	    .def_readonly("timestep", &RuntimeOptionsSnapshot::timestep)
	    .def_readonly("iterations", &RuntimeOptionsSnapshot::iterations)
	    .def_readonly("tolerance", &RuntimeOptionsSnapshot::tolerance)
	    .def_readonly("ls_iterations", &RuntimeOptionsSnapshot::ls_iterations)
	    .def_readonly("ls_tolerance", &RuntimeOptionsSnapshot::ls_tolerance)
	    .def_readonly("noslip_iterations", &RuntimeOptionsSnapshot::noslip_iterations)
	    .def_readonly("noslip_tolerance", &RuntimeOptionsSnapshot::noslip_tolerance)
	    .def_readonly("ccd_iterations", &RuntimeOptionsSnapshot::ccd_iterations)
	    .def_readonly("ccd_tolerance", &RuntimeOptionsSnapshot::ccd_tolerance)
	    .def_readonly("sdf_iterations", &RuntimeOptionsSnapshot::sdf_iterations)
	    .def_readonly("sdf_initpoints", &RuntimeOptionsSnapshot::sdf_initpoints)
	    .def_readonly("density", &RuntimeOptionsSnapshot::density)
	    .def_readonly("viscosity", &RuntimeOptionsSnapshot::viscosity)
	    .def_readonly("impratio", &RuntimeOptionsSnapshot::impratio)
	    .def_readonly("margin", &RuntimeOptionsSnapshot::margin)
	    .def_readonly("gravity", &RuntimeOptionsSnapshot::gravity)
	    .def_readonly("wind", &RuntimeOptionsSnapshot::wind)
	    .def_readonly("magnetic", &RuntimeOptionsSnapshot::magnetic)
	    .def_readonly("solimp", &RuntimeOptionsSnapshot::solimp)
	    .def_readonly("solref", &RuntimeOptionsSnapshot::solref)
	    .def_readonly("friction", &RuntimeOptionsSnapshot::friction)
	    .def_readonly("constraint_disabled", &RuntimeOptionsSnapshot::constraint_disabled)
	    .def_readonly("equality_disabled", &RuntimeOptionsSnapshot::equality_disabled)
	    .def_readonly("frictionloss_disabled", &RuntimeOptionsSnapshot::frictionloss_disabled)
	    .def_readonly("limit_disabled", &RuntimeOptionsSnapshot::limit_disabled)
	    .def_readonly("contact_disabled", &RuntimeOptionsSnapshot::contact_disabled)
	    .def_readonly("passive_disabled", &RuntimeOptionsSnapshot::passive_disabled)
	    .def_readonly("gravity_disabled", &RuntimeOptionsSnapshot::gravity_disabled)
	    .def_readonly("clampctrl_disabled", &RuntimeOptionsSnapshot::clampctrl_disabled)
	    .def_readonly("warmstart_disabled", &RuntimeOptionsSnapshot::warmstart_disabled)
	    .def_readonly("filterparent_disabled", &RuntimeOptionsSnapshot::filterparent_disabled)
	    .def_readonly("actuation_disabled", &RuntimeOptionsSnapshot::actuation_disabled)
	    .def_readonly("refsafe_disabled", &RuntimeOptionsSnapshot::refsafe_disabled)
	    .def_readonly("sensor_disabled", &RuntimeOptionsSnapshot::sensor_disabled)
	    .def_readonly("midphase_disabled", &RuntimeOptionsSnapshot::midphase_disabled)
	    .def_readonly("eulerdamp_disabled", &RuntimeOptionsSnapshot::eulerdamp_disabled)
	    .def_readonly("override_contacts", &RuntimeOptionsSnapshot::override_contacts)
	    .def_readonly("energy", &RuntimeOptionsSnapshot::energy)
	    .def_readonly("fwd_inv", &RuntimeOptionsSnapshot::fwd_inv)
	    .def_readonly("inv_discrete", &RuntimeOptionsSnapshot::inv_discrete)
	    .def_readonly("multiccd", &RuntimeOptionsSnapshot::multiccd)
	    .def_readonly("island", &RuntimeOptionsSnapshot::island)
	    .def("__eq__", [](const RuntimeOptionsSnapshot &lhs, const RuntimeOptionsSnapshot &rhs) { return lhs == rhs; })
	    .def("__repr__", [](const RuntimeOptionsSnapshot &options) {
		    return "<RuntimeOptionsSnapshot timestep=" + std::to_string(options.timestep) +
		           " iterations=" + std::to_string(options.iterations) + ">";
	    });

	py::class_<PluginStat>(module, "_PluginStat", py::module_local())
	    .def_readonly("name", &PluginStat::name)
	    .def_readonly("type", &PluginStat::type)
	    .def_readonly("load_time", &PluginStat::load_time)
	    .def_readonly("reset_time", &PluginStat::reset_time)
	    .def_readonly("ema_steptime_control", &PluginStat::ema_steptime_control)
	    .def_readonly("ema_steptime_passive", &PluginStat::ema_steptime_passive)
	    .def_readonly("ema_steptime_render", &PluginStat::ema_steptime_render)
	    .def_readonly("ema_steptime_last_stage", &PluginStat::ema_steptime_last_stage)
	    .def("__repr__",
	         [](const PluginStat &stat) { return "<PluginStat name='" + stat.name + "' type='" + stat.type + "'>"; });
}

} // namespace mujoco_nexus::python
