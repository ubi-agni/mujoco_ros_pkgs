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

#include <map>
#include <string>
#include <utility>
#include <vector>

#include <mujoco/mujoco.h>

#include <mujoco_nexus/description_bundle.hpp>
#include <mujoco_nexus/extended_params.hpp>
#include <mujoco_nexus/mesh_uri_prep.hpp>

namespace mujoco_nexus {

// Output of ConvertDescription: a standalone robot mjSpec (no scene
// knowledge -- attachment failure) plus the raw, joint-keyed Extended Params
// (extension metadata). Caller owns `spec` and must mj_deleteSpec() it.
//
// `basename_to_dir` mirrors MeshPrepResult::basename_to_dir: the VFS used to
// parse `spec` is deleted before ConvertDescription returns (mj_parseXMLString
// only needs the VFS to *parse*), but mj_compile() also resolves mesh assets
// by basename lookup and needs its own VFS. Callers that intend to
// mj_compile() this spec (or a spec it gets attached into) must rebuild a VFS
// from this map -- see CompileWithMeshVfs() -- rather than passing nullptr,
// or basename-only mesh URIs will fail to resolve on disk.
struct ConversionResult
{
	mjSpec *spec;
	ExtendedParamsByJoint extended_params;
	std::map<std::string, std::string> basename_to_dir;
	std::vector<GlbVisualBinding> glb_visual_bindings;
};

// Ordered list of ros2_control command_interface names ("position"/"velocity"/"effort") requested
// for one joint, keyed by joint name. Order within the vector is document order (matters for
// deterministic actuator-creation order, not for correctness).
using JointCommandInterfaces = std::map<std::string, std::vector<std::string>>;

// Reads every <ros2_control><joint name="..."><command_interface name="..."/></joint> entry from
// raw URDF text (not the compiled mjSpec -- mj_parseXMLString's URDF importer does not preserve
// unknown tags like <ros2_control>). Generic to ros2_control's own vocabulary; agnostic to who
// authored the block. Throws std::runtime_error on a <joint> missing "name" or a
// <command_interface> missing "name" -- never silently skips a malformed entry.
JointCommandInterfaces ParseRos2ControlCommandInterfaces(const std::string &urdf_text);

// Reads every <joint><mimic joint="..."/> tag from raw URDF text, returning
// follower-joint-name -> driver-joint-name. Used to reject a mimic follower
// that <ros2_control> also claims. The physical coupling itself (multiplier
// + offset) is realized by ApplyMimicEqualityConstraints, not by this
// function. Throws std::runtime_error if a <mimic> or its parent <joint>
// has a missing, empty, or whitespace-only required "joint"/"name" attribute,
// a follower has multiple <mimic> children, or URDF repeats a follower name.
std::map<std::string, std::string> ParseMimicFollowers(const std::string &urdf_text);

// Reads every <joint><mimic joint="..." multiplier="..." offset="..."/> tag
// from raw URDF text and finalizes the mjEQ_JOINT <equality> that MuJoCo's
// URDF importer (>= 3.13) already created per follower: it is named
// `<follower>_mimic_eq` and its offset/multiplier rewritten from the parsed
// tag, so the follower's qpos is constrained to multiplier*driver_qpos +
// offset. No second equality is added. Chained mimics (a follower whose
// driver is itself a follower) work: each pair has its own equality. Call this unconditionally -- mimic
// coupling is a property of the URDF, not of whether ros2_control actuators
// are generated. Throws std::runtime_error under the same conditions as
// ParseMimicFollowers, plus if a follower or driver joint name from a
// <mimic> tag does not exist in `spec`, or if `spec` does not contain exactly
// one matching joint equality (the importer failed to emit it).
void ApplyMimicEqualityConstraints(mjSpec *spec, const std::string &urdf_text);

// Reads every <joint><friction ds="..."/> tag from raw URDF text, returning
// joint-name -> ds (dry friction coefficient). MuJoCo's own URDF importer
// ignores the ROS <friction> extension, so without this call the tag would
// have no effect on the compiled model. A <joint> whose <friction> lacks a
// usable "ds" attribute is skipped with a warning -- the other attributes
// (vd/k1/k2/k3) are decay-rate/stiffness terms of the ROS bristle contact
// model with no MuJoCo friction-cone analog and are deliberately ignored.
// Returns an empty map when no joint carries a usable friction tag; never
// throws for this tag.
std::map<std::string, double> ParseUrdfJointFriction(const std::string &urdf_text);

// Post-parse pass: for each joint returned by ParseUrdfJointFriction, sets
// every geom of the joint's child body to fric = [ds, ds*0.005, ds*0.0001]
// -- MuJoCo's conventional slide/spin/roll ratio scaled by the author's ds.
// Called from ConvertDescription after parse. A joint missing from the spec
// is skipped with a warning.
void ApplyUrdfJointFriction(mjSpec *robot_spec, const std::map<std::string, double> &ds_by_joint);

// Builds a scratch mjVFS from `basename_to_dir`, compiles `spec` against it,
// deletes the VFS, and returns the resulting mjModel* (nullptr on failure,
// mirroring mj_compile's own contract -- use mjs_getError(spec) for details).
// An empty `basename_to_dir` is equivalent to mj_compile(spec, nullptr).
// Caller owns the returned mjModel* and must mj_deleteModel() it.
mjModel *CompileWithMeshVfs(mjSpec *spec, const std::map<std::string, std::string> &basename_to_dir);

// Post-parse pass: visual geoms (contype==0 && conaffinity==0) → group 1;
// all others → group 2. Called from ConvertDescription after parse.
void AssignRobotGeomGroups(mjSpec *robot_spec);

// Post-parse pass: add MuJoCo textures/materials for GLB visual meshes.
void ApplyGlbVisualMaterials(mjSpec *robot_spec, const std::vector<GlbVisualBinding> &bindings);

// Options controlling where and how a converted robot is composed into a
// world. Empty robot_root_body means "infer the robot's root body from the
// spec"; empty world_frame means "attach directly to worldbody". The default
// "spawn_frame" preserves the legacy policy: use it when present, otherwise
// fall back to worldbody.
struct ComposeOptions
{
	std::string prefix      = ""; // Callers needing multi-robot namespacing pass one explicitly.
	std::string world_frame = "spawn_frame";
	std::string robot_root_body;
	BaseMode base_mode = BaseMode::kFixed;
	const mjtNum *pos  = nullptr;
	const mjtNum *quat = nullptr;
};

// Derives a standalone robot mjSpec from URDF (+ optional SRDF
// disable_collisions, + optional Extended Params) in one call. Sets
// spec->strippath = 1 explicitly; do not rely on any MuJoCo version's
// URDF-import default. Never attaches into a world; that
// is the caller's job via ComposeIntoWorld. Throws
// std::runtime_error on any parse or compile failure -- never silently
// drops data.
ConversionResult ConvertDescription(const std::string &urdf_path, const std::string &srdf_path,
                                    const MeshPrepOptions &mesh_options = {}, bool generate_actuators = false,
                                    ConverterExtensionContext *extension_context = nullptr);

// Attaches robot_spec's root body into world_spec at options.world_frame
// (frame first, then body), or directly to worldbody when options.world_frame
// is empty. Empty options.robot_root_body infers the robot's root body from
// the spec. options.prefix must be unique across every
// ComposeIntoWorld call against the same world_spec -- the caller is
// responsible for guaranteeing this (e.g. derive it from a unique
// robot-instance id), never trial-and-error retry a rejected prefix.
//
// Optional world-frame position/orientation to apply to the attached
// robot's root body after a successful attach. When null, the attached
// body keeps whatever local pos/quat it already has (typically the
// identity/origin the URDF parse produced, or wherever spawn_frame placed
// it). `quat` is a wxyz unit quaternion (MuJoCo convention).
//
// On success returns the attached element. On a prefix collision already
// present in world_spec (e.g. options.prefix+root_body exists), throws
// std::runtime_error BEFORE calling mjs_attach -- world_spec is left
// untouched. On a rejected mjs_attach (nullptr return -- attachment failure),
// throws std::runtime_error and world_spec is then in a partially-mutated,
// unrecoverable state: the caller MUST discard it and rebuild from scratch,
// never call ComposeIntoWorld or mj_deleteSpec again on that same pointer
// (even mjs_copy on a poisoned spec has been observed to segfault).
// Note: MuJoCo 3.3.6's mjs_attach does not return nullptr on duplicate
// prefixed names (collision surfaces only at mj_compile); the up-front
// prefix check is what makes that class of failure loud at compose time.
mjsElement *ComposeIntoWorld(mjSpec *world_spec, mjSpec *robot_spec, const ComposeOptions &options);

// Backward-compatible convenience wrapper: uses `prefix`, optional pose, the
// default "spawn_frame" world target, and inferred robot root body.
mjsElement *ComposeIntoWorld(mjSpec *world_spec, mjSpec *robot_spec, const std::string &prefix,
                             const mjtNum pos[3] = nullptr, const mjtNum quat[4] = nullptr);

// Loads mujoco_nexus/assets/default_world.xml from the package share directory.
// Caller owns the returned mjSpec* and must mj_deleteSpec() it.
// Throws std::runtime_error if the share path or XML parse fails.
mjSpec *LoadDefaultWorldSpec();

// Loads a robot-only cache entry written by SaveDescriptionToTempMjb (a robot
// converted from URDF/SRDF, independent of any world), parses `world_mjcf_path`
// (empty means LoadDefaultWorldSpec()), attaches the robot with
// ComposeIntoWorld(options), compiles, and saves the result to a new temp .mjb.
// Caller owns the returned path and must remove it. Throws std::runtime_error
// on a missing/unreadable cache entry or any world, compose, or compile failure.
// Never touches the cache entry or any previously compiled model.
std::string ComposeRobotCacheIntoWorldFile(const std::string &robot_cache_path, const std::string &world_mjcf_path,
                                           const ComposeOptions &options);

// Same compose as ComposeRobotCacheIntoWorldFile, but returns the composed spec uncompiled instead of a model file, so
// an editor can own it next to a model that was compiled elsewhere. Mesh and texture files the robot cache lists are
// rewritten to absolute paths, so compiling the spec later needs no mesh VFS. Caller owns the spec and must
// mj_deleteSpec() it. Throws std::runtime_error on the same failures as the file variant, minus compile errors.
mjSpec *ComposeRobotCacheIntoWorldSpec(const std::string &robot_cache_path, const std::string &world_mjcf_path,
                                       const ComposeOptions &options);

// Digest of everything ComposeRobotCacheIntoWorldSpec reads: the robot cache bytes, the world MJCF bytes (empty path:
// the built-in default world) and `options`. Equal digests mean the same compose result. Throws std::runtime_error
// when a named file cannot be read. Not stable across builds; compare within one process only.
std::string HashComposeInputs(const std::string &robot_cache_path, const std::string &world_mjcf_path,
                              const ComposeOptions &options);

// Where the robot of a SaveDescriptionToTempMjb call was cached and how it was composed, so a later
// ComposeRobotCacheIntoWorldFile reproduces the same robot placement against an edited world.
struct RobotCacheRef
{
	std::string path;
	ComposeOptions compose_options;
};

// Implementation-detail helper shared by load_model_from_description and
// MujocoEnv::from_description (mujoco_env.cpp) -- not one of this module's
// two public interfaces. Converts, composes into a copy of world_spec (or
// LoadDefaultWorldSpec() when world_spec is nullptr), compiles, and saves
// the compiled result to a freshly created temp .mjb file. Caller owns the
// returned path and is responsible for removing it once done (e.g. via
// std::remove) -- this function does not clean up after itself. Throws
// std::runtime_error on any conversion, compose, or compile failure.
//
// Model cache: unless `extension_context` is set, the converted robot is
// cached under /tmp/mujoco_ros_model_cache keyed on URDF/SRDF/mesh content and
// conversion options only -- never on the world, attach prefix, or base mode.
// An unchanged robot is therefore not reconverted when only the world changes;
// every call (cache hit or miss) loads the robot from that entry and composes
// it into the world through ComposeRobotCacheIntoWorldFile's code path. With
// no `world_spec`, the compiled default-world model is cached as well. An
// entry whose mesh list is missing or whose mesh files no longer exist is a
// miss and is rewritten; a corrupt MJCF throws and is left in place. A
// non-null `extension_context` disables the cache because handlers write state
// into it during conversion.
std::string SaveDescriptionToTempMjb(const std::string &urdf_path, const std::string &srdf_path, mjSpec *world_spec,
                                     const MeshPrepOptions &mesh_options = {});
std::string SaveDescriptionToTempMjb(const std::string &urdf_path, const std::string &srdf_path, mjSpec *world_spec,
                                     const MeshPrepOptions &mesh_options, bool generate_actuators,
                                     const std::string &attach_prefix,
                                     ConverterExtensionContext *extension_context = nullptr);
std::string SaveDescriptionToTempMjb(const std::string &urdf_path, const std::string &srdf_path, mjSpec *world_spec,
                                     const MeshPrepOptions &mesh_options, bool generate_actuators,
                                     const std::string &attach_prefix, BaseMode base_mode,
                                     ConverterExtensionContext *extension_context = nullptr);
// Same, additionally filling `robot_cache_ref` with the usable robot cache entry and the compose options (left empty
// without a cache). Asking for it skips the compiled default-world fast path when the robot entry itself is missing,
// so the entry exists afterwards.
std::string SaveDescriptionToTempMjb(const std::string &urdf_path, const std::string &srdf_path, mjSpec *world_spec,
                                     const MeshPrepOptions &mesh_options, bool generate_actuators,
                                     const std::string &attach_prefix, BaseMode base_mode,
                                     ConverterExtensionContext *extension_context, RobotCacheRef *robot_cache_ref,
                                     const std::string &world_frame = "spawn_frame");

// Convert -> Compose into a copy of world_spec (or LoadDefaultWorldSpec() when
// world_spec is nullptr, so nullptr means the built-in default world) ->
// mj_compile -> mj_saveModel (temp .mjb) -> mj_loadModel. This produces the
// exact mjModel*/mjData* pair that MujocoEnv::from_description hands to
// LoadModelFromString's existing .mjb-file branch.
// Caller owns the returned mjModel*/mjData* (mj_deleteModel/mj_deleteData).
// Throws std::runtime_error on any conversion, compose, or compile failure.
std::pair<mjModel *, mjData *> load_model_from_description(const std::string &urdf_path, const std::string &srdf_path,
                                                           mjSpec *world_spec                  = nullptr,
                                                           const MeshPrepOptions &mesh_options = {});
std::pair<mjModel *, mjData *> load_model_from_description(const std::string &urdf_path, const std::string &srdf_path,
                                                           mjSpec *world_spec, const MeshPrepOptions &mesh_options,
                                                           bool generate_actuators, const std::string &attach_prefix,
                                                           ConverterExtensionContext *extension_context = nullptr);
std::pair<mjModel *, mjData *> load_model_from_description(const std::string &urdf_path, const std::string &srdf_path,
                                                           mjSpec *world_spec, const MeshPrepOptions &mesh_options,
                                                           bool generate_actuators, const std::string &attach_prefix,
                                                           BaseMode base_mode,
                                                           ConverterExtensionContext *extension_context = nullptr);

} // namespace mujoco_nexus
