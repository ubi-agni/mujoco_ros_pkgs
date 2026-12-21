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
 *   * Neither the name of Bielefeld University nor Neura Robotics nor
 *     the names of their contributors may be used to endorse or promote
 *     products derived from this software without specific prior written
 *     permission.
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

#pragma once

#include <mujoco_nexus/glb_visual_prep.hpp>

#include <mujoco_nexus/package_resolver.hpp>

#include <filesystem>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace mujoco_nexus {

struct MeshPrepResult
{
	std::string working_urdf;
	std::map<std::string, std::string> basename_to_dir;
	std::set<std::string> rewritten_collision_mesh_basenames;
	std::vector<GlbVisualBinding> glb_visual_bindings;
};

struct MeshPrepOptions
{
	bool convert_ascii_stl = false;
	/// Resolves `package://` mesh URIs. Unset refuses them.
	PackageResolver package_resolver;
};

/// `resolver` is only consulted for `package://` URIs; without one they throw std::runtime_error.
std::filesystem::path NormalizeMeshUri(const std::string &uri,
                                       const std::optional<std::filesystem::path> &urdf_file_parent,
                                       const PackageResolver &resolver = {});

MeshPrepResult PrepareUrdfMeshes(const std::string &urdf_text,
                                 const std::optional<std::filesystem::path> &urdf_file_parent,
                                 const MeshPrepOptions &options = {});

} // namespace mujoco_nexus
