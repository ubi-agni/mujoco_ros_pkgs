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

/* Authors: David P. Leins */

#include <mujoco_ros/ros_version.hpp>
#include <mujoco_ros/logging.hpp>

#include <mujoco_ros/mujoco_env.hpp>
#include <mujoco_ros/detail/env_control_backend.hpp>
#include <mujoco_ros/array_safety.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <sstream>
#include <string>
#include <cmath>
#include <stdexcept>
#include <thread>
#include <vector>

#if MJR_ROS_VERSION == ROS_1
#include <mujoco_ros/ros_one/plugin_utils.hpp>
#else // MJR_ROS_VERSION == ROS_2
#include <mujoco_ros/ros_two/plugin_utils.hpp>
#endif

namespace mujoco_ros {
namespace mju = ::mujoco::sample_util;

bool MujocoEnv::TogglePaused(bool paused, const std::string &admin_hash /*= std::string()*/, bool blocking /*= false*/)
{
	return middleware_core_->TogglePaused(paused, admin_hash, blocking);
}

void MujocoEnv::SetPaused(bool paused)
{
	ApplyPauseState(paused);
}

void MujocoEnv::ApplyPauseState(bool paused, bool notify_settings_changed)
{
	WithControlState([this, paused, notify_settings_changed]() {
		control_state_.SetPaused(paused);
		if (notify_settings_changed) {
			settings_.settings_changed.store(1);
		}
	});
}

SimulationControlSnapshot MujocoEnv::GetControlSnapshot() const
{
	return middleware_core_->GetControlSnapshot();
}

RuntimeOptionsTransactionResult MujocoEnv::GetRuntimeOptions()
{
	return middleware_core_->GetRuntimeOptions();
}

RuntimeOptionsTransactionResult MujocoEnv::ApplyRuntimeOptions(const std::vector<RuntimeOptionInput> &input)
{
	return middleware_core_->ApplyRuntimeOptions(input);
}

void MujocoEnv::SetPendingRuntimeOptions(const std::vector<RuntimeOptionInput> &input)
{
	RecursiveLock lock(physics_thread_mutex_);
	if (!startup_runtime_options_open_ || GetControlSnapshot().model_lifecycle != ModelLifecyclePhase::kNoModel ||
	    model_ != nullptr) {
		throw std::runtime_error("Runtime Options startup options are unavailable after loading begins");
	}

	const auto parsed = ParseRuntimeOptionsPatch(input);
	if (!parsed.ok()) {
		throw std::invalid_argument(parsed.error->field + ": " + parsed.error->message);
	}
	const auto candidate = MergeRuntimeOptions(RuntimeOptionsSnapshot{}, *parsed.patch);
	const auto valid     = ValidateRuntimeOptions(candidate);
	if (!valid.ok()) {
		throw std::invalid_argument(valid.error->field + ": " + valid.error->message);
	}
	middleware_core_->SetPendingRuntimeOptionsPatch(*parsed.patch);
}

bool MujocoEnv::RequestManualSteps(int num_steps)
{
	return middleware_core_->RequestManualSteps(num_steps);
}

MujocoEnv::ManualStepRequest MujocoEnv::RequestManualStepsWithToken(int num_steps)
{
	return middleware_core_->RequestManualStepsWithToken(num_steps);
}

ManualStepSnapshot MujocoEnv::GetManualStepSnapshot(ManualStepToken token) const
{
	return middleware_core_->GetManualStepSnapshot(token);
}

ManualStepSnapshot MujocoEnv::WaitForManualStepUpdate(ManualStepToken token, int observed_pending_steps) const
{
	return middleware_core_->WaitForManualStepUpdate(token, observed_pending_steps);
}

bool MujocoEnv::CancelManualSteps(ManualStepToken token)
{
	return middleware_core_->CancelManualSteps(token);
}

void MujocoEnv::AcknowledgeManualStep(ManualStepToken token)
{
	middleware_core_->AcknowledgeManualStep(token);
}

void MujocoEnv::RequestReload()
{
	middleware_core_->RequestReload();
}

void MujocoEnv::RequestModelLoad(const std::string &filename)
{
	QueueModelFilenameForLoad(filename, 3);
}

void MujocoEnv::QueueModelFilenameForLoad(const std::string &filename, int load_request)
{
	PublishLoadRequest(load_request, [this, &filename]() { mju::strcpy_arr(queued_filename_, filename.c_str()); });
}

void MujocoEnv::QueueModelAndDataForLoad(mjModel *model, mjData *data, const std::string &filename, bool python_owned)
{
	PublishLoadRequest(1, [this, model, data, &filename, python_owned]() {
		mnew = model;
		dnew = data;
		mju::strcpy_arr(filename_, filename.c_str());
		settings_.is_python_request.store(python_owned ? 1 : 0);
	});
}

void MujocoEnv::RequestViewerReset()
{
	RequestReset();
}

void MujocoEnv::RequestViewerShutdown()
{
	RequestShutdown();
}

void MujocoEnv::SetRealTimeIndex(int real_time_index)
{
	WithControlState([this, real_time_index]() {
		control_state_.SetRealTimeIndex(real_time_index);
		control_state_.MarkSpeedChanged();
	});
}

void MujocoEnv::SetViewerRealTimeIndex(int real_time_index)
{
	SetRealTimeIndex(real_time_index);
}

bool MujocoEnv::HasManualStepRequest() const
{
	return control_state_.HasPendingSteps();
}

void MujocoEnv::RecordCompletedManualStep()
{
	WithControlState([this]() { control_state_.RecordCompletedStep(); });
}

bool MujocoEnv::IsShutdownRequested() const
{
	return control_state_.IsShutdownRequested();
}

void MujocoEnv::RequestShutdown()
{
	WithControlState([this]() { control_state_.RequestShutdown(); });
	// Publish the stopped state after the shutdown request. This prevents a
	// concurrent render reconfiguration from observing a stale control state.
	is_rendering_running_.store(0);
}

void MujocoEnv::RequestLoad(int load_request)
{
	RecursiveLock physics_lock(physics_thread_mutex_);
	WithControlState([this, load_request]() {
		control_state_.SetLoadRequest(load_request);
		if (load_request > 0) {
			startup_runtime_options_open_ = false;
			runtime_options_admission_epoch_.fetch_add(1);
		}
	});
}

void MujocoEnv::RequestReset()
{
	middleware_core_->RequestReset();
}

void MujocoEnv::ClearResetRequest()
{
	WithControlState([this]() { control_state_.ClearResetRequest(); });
}

void MujocoEnv::MarkSpeedChanged()
{
	WithControlState([this]() { control_state_.MarkSpeedChanged(); });
}

bool MujocoEnv::ConsumeSpeedChange()
{
	return WithControlState([this]() { return control_state_.ConsumeSpeedChange(); });
}

MujocoEnv::ControlSpeedSnapshot MujocoEnv::ConsumeSpeedSettingsSnapshot()
{
	return WithControlState([this]() {
		const auto snapshot = control_state_.Snapshot();
		return ControlSpeedSnapshot{ snapshot.real_time_index, control_state_.ConsumeSpeedChange() };
	});
}

int MujocoEnv::GetOperationalStatus()
{
	const auto snapshot = control_state_.Snapshot();
	return mju_max(snapshot.load_request,
	               mju_max(settings_.visual_init_request.load(), snapshot.reset_requested ? 1 : 0));
}

bool MujocoEnv::WaitForOperationalStatusIdle(std::chrono::milliseconds timeout)
{
	const auto deadline = std::chrono::steady_clock::now() + timeout;
	while (GetOperationalStatus() != 0) {
		if (!control_state_.WaitForChangeUntil(deadline) && GetOperationalStatus() != 0) {
			return false;
		}
	}
	return true;
}

bool MujocoEnv::Step(int num_steps /* = 1*/, bool blocking /* = true*/)
{
	return middleware_core_->Step(num_steps, blocking);
}

namespace {
void CopyStatusMessage(char *status_message, const int status_sz, const std::string &message)
{
	if (status_message == nullptr || status_sz <= 0) {
		return;
	}
	std::snprintf(status_message, static_cast<std::size_t>(status_sz), "%s", message.c_str());
}
} // namespace

bool MujocoEnv::UpdateModelFlags(const mjOption *opt)
{
	const RuntimeOptionsSnapshot flags          = ReadRuntimeOptions(*opt);
	const std::vector<RuntimeOptionInput> input = {
		{ "constraint_disabled", flags.constraint_disabled },
		{ "equality_disabled", flags.equality_disabled },
		{ "frictionloss_disabled", flags.frictionloss_disabled },
		{ "limit_disabled", flags.limit_disabled },
		{ "contact_disabled", flags.contact_disabled },
		{ "passive_disabled", flags.passive_disabled },
		{ "gravity_disabled", flags.gravity_disabled },
		{ "clampctrl_disabled", flags.clampctrl_disabled },
		{ "warmstart_disabled", flags.warmstart_disabled },
		{ "filterparent_disabled", flags.filterparent_disabled },
		{ "actuation_disabled", flags.actuation_disabled },
		{ "refsafe_disabled", flags.refsafe_disabled },
		{ "sensor_disabled", flags.sensor_disabled },
		{ "midphase_disabled", flags.midphase_disabled },
		{ "eulerdamp_disabled", flags.eulerdamp_disabled },
		{ "override_contacts", flags.override_contacts },
		{ "energy", flags.energy },
		{ "fwd_inv", flags.fwd_inv },
		{ "inv_discrete", flags.inv_discrete },
		{ "multiccd", flags.multiccd },
		{ "island", flags.island },
		{ "disableactuator", static_cast<std::int64_t>(flags.disableactuator) },
	};
	const auto result = middleware_core().ApplyRuntimeOptions(input);
	if (!result.ok()) {
		const std::string reason = result.error ? result.error->field + ": " + result.error->message : "unknown error";
		MJR_ERROR_STREAM("UpdateModelFlags rejected by Runtime Options: " << reason);
		return false;
	}
	return true;
}

void MujocoEnv::SetJointPosition(const double &pos, const int &joint_id, const int &jnt_axis /*= 0*/)
{
	data_->qpos[model_->jnt_qposadr[joint_id] + jnt_axis]        = pos;
	data_->qvel[model_->jnt_dofadr[joint_id] + jnt_axis]         = 0;
	data_->qfrc_applied[model_->jnt_dofadr[joint_id] + jnt_axis] = 0;
}

void MujocoEnv::SetJointVelocity(const double &vel, const int &joint_id, const int &jnt_axis /*= 0*/)
{
	data_->qvel[model_->jnt_dofadr[joint_id] + jnt_axis]         = vel;
	data_->qfrc_applied[model_->jnt_dofadr[joint_id] + jnt_axis] = 0;
}

void MujocoEnv::Reset()
{
	middleware_core_->Reset();
}

void MujocoEnv::Shutdown()
{
	MJR_DEBUG("Shutdown requested");
	is_rendering_running_.store(0);
	RequestShutdown();
}

bool MujocoEnv::LoadModelFromString(const std::string &model, char *load_error, const int error_sz)
{
	return middleware_core_->LoadModelFromString(model, load_error, error_sz);
}

bool MujocoEnv::SetBodyState(const std::string &body_name, mjtNum *pose, mjtNum *twist, mjtNum &mass, bool set_pose,
                             bool set_twist, bool set_mass, bool reset_qpos, const std::string &admin_hash,
                             char *status_message, const int status_sz)
{
	MJR_DEBUG("Setting body state requested");

	std::string message = "";
	if (!VerifyAdminHash(admin_hash)) {
		message = "Unauthorized body state request detected. Ignoring request";
		MJR_ERROR_STREAM(message);
		if (status_message != nullptr) {
			std::strncpy(status_message, message.c_str(), status_sz);
		}
		return false;
	}

	if (body_name.empty()) {
		message = "Body name is empty. Cannot set body state";
		MJR_ERROR_STREAM(message);
		if (status_message != nullptr) {
			std::strncpy(status_message, message.c_str(), status_sz);
		}
		return false;
	}

	int body_id = mj_name2id(model_.get(), mjOBJ_BODY, body_name.c_str());
	if (body_id == -1) {
		MJR_WARN_STREAM("Could not find body with name " << body_name << ". Trying to find geom...");
		int geom_id = mj_name2id(model_.get(), mjOBJ_GEOM, body_name.c_str());
		if (geom_id == -1) {
			message = "Could not find model (not body nor geom) with name " + body_name;
			MJR_ERROR_STREAM(message);
			if (status_message != nullptr) {
				std::strncpy(status_message, message.c_str(), status_sz);
			}
			return false;
		}
		body_id = model_->geom_bodyid[geom_id];
		MJR_WARN_STREAM("Found body named '" << mj_id2name(model_.get(), mjOBJ_BODY, body_id) << "' as parent of geom '"
		                                     << body_name << "'");
	}

	if (set_mass) {
		RecursiveLock sim_lock(physics_thread_mutex_);
		MJR_DEBUG_STREAM("\tReplacing mass '" << model_->body_mass[body_id] << "' with new mass '" << mass << "'");
		model_->body_mass[body_id] = mass;

		// Prevent rendering the reset to q0. Backup qpos off the MuJoCo arena:
		// mj_setConst nests its own mark/freeStack, so arena temps under it are unsafe.
		MutexLock render_lock(camera_publication_transport_.render_mutex);
		std::vector<mjtNum> qpos_tmp(static_cast<size_t>(model_->nq));
		mju_copy(qpos_tmp.data(), data_->qpos, model_->nq);
		MJR_DEBUG("Copied current qpos state");
		mj_setConst(model_.get(), data_.get());
		MJR_DEBUG("Reset constants because of mass change");
		mju_copy(data_->qpos, qpos_tmp.data(), model_->nq);
		MJR_DEBUG("Copied qpos state back to data");
	}

	int jnt_adr     = model_->body_jntadr[body_id];
	int jnt_type    = model_->jnt_type[jnt_adr];
	int num_jnt     = model_->body_jntnum[body_id];
	int jnt_qposadr = model_->jnt_qposadr[jnt_adr];
	int jnt_dofadr  = model_->jnt_dofadr[jnt_adr];

	if (set_pose || set_twist || reset_qpos) {
		if (jnt_adr == -1) {
			message = "Body has no joints. Cannot move body";
			MJR_ERROR_STREAM(message);
			if (status_message != nullptr) {
				std::strncpy(status_message, message.c_str(), status_sz);
			}
			return false;
		} else if (jnt_type != mjJNT_FREE) {
			message = "Body " + body_name +
			          " has no joint of type 'freetype'. This service call does not support any other types!";
			MJR_ERROR_STREAM(message);
			if (status_message != nullptr) {
				std::strncpy(status_message, message.c_str(), status_sz);
			}
			return false;
		} else if (num_jnt > 1) {
			message = "Body " + body_name + " has more than one joint ('" + std::to_string(model_->body_jntnum[body_id]) +
			          "'). Pose/twist changes to bodies with more than one joint are not supported!";
			MJR_ERROR_STREAM(message);
			if (status_message != nullptr) {
				std::strncpy(status_message, message.c_str(), status_sz);
			}
			return false;
		}

		// Lock mutex to prevent updating the body while a step is performed
		RecursiveLock sim_lock(physics_thread_mutex_);
		if (reset_qpos) {
			MJR_WARN_COND(set_pose,
			              "set_pose and reset_qpos were both passed. reset_qpos will overwrite the custom pose!");
			set_pose = false;
			mju_copy(data_->qpos + jnt_qposadr, model_->qpos0 + jnt_qposadr,
			         7); // 7 is the number of degrees of freedom of a freejoint
			if (!set_twist) {
				// Reset twist to zero if not set
				mju_zero(data_->qvel + jnt_dofadr, 6);
			}
		}
		if (set_pose) {
			MJR_DEBUG_STREAM("\tSetting pose of body '" << body_name << "'"
			                                            << " to " << pose[0] << ", " << pose[1] << ", " << pose[2] << ", "
			                                            << pose[3] << ", " << pose[4] << ", " << pose[5] << ", "
			                                            << pose[6]);
			mju_copy(data_->qpos + jnt_qposadr, pose, 7);
		}

		if (set_twist) {
			MJR_DEBUG_STREAM("\tSetting twist of body '" << body_name << "'"
			                                             << " to " << twist[0] << ", " << twist[1] << ", " << twist[2]
			                                             << ", " << twist[3] << ", " << twist[4] << ", " << twist[5]);
			mju_copy(data_->qvel + jnt_dofadr, twist, 6);
		}
	}
	return true;
}

bool MujocoEnv::SetBodyInertialProperties(const std::string &body_name, mjtNum mass, const mjtNum *ipos,
                                          const mjtNum *principal_inertia, const mjtNum *iquat,
                                          const std::string &admin_hash, char *status_message, const int status_sz)
{
	std::string message = "";
	MJR_DEBUG("Setting body inertial properties requested");

	if (status_message != nullptr && status_sz < 0) {
		message = "Status buffer size must be non-negative";
		MJR_ERROR_STREAM(message);
		return false;
	}

	auto copy_status = [&](const std::string &msg) {
		if (status_message != nullptr && status_sz > 0) {
			std::strncpy(status_message, msg.c_str(), static_cast<std::size_t>(status_sz));
		}
	};

	if (!VerifyAdminHash(admin_hash)) {
		message = "Unauthorized body inertial properties request detected. Ignoring request";
		MJR_ERROR_STREAM(message);
		copy_status(message);
		return false;
	}

	if (body_name.empty()) {
		message = "Body name is empty. Cannot set body inertial properties";
		MJR_ERROR_STREAM(message);
		copy_status(message);
		return false;
	}

	if (ipos == nullptr || principal_inertia == nullptr || iquat == nullptr) {
		message = "Body inertial property pointers must not be null";
		MJR_ERROR_STREAM(message);
		copy_status(message);
		return false;
	}

	if (!std::isfinite(mass) || mass <= 0.0) {
		message = "Body mass must be finite and positive";
		MJR_ERROR_STREAM(message);
		copy_status(message);
		return false;
	}

	for (int i = 0; i < 3; ++i) {
		if (!std::isfinite(ipos[i])) {
			message = "Body center of mass must be finite";
			MJR_ERROR_STREAM(message);
			copy_status(message);
			return false;
		}
		if (!std::isfinite(principal_inertia[i]) || principal_inertia[i] <= 0.0) {
			message = "Body principal inertia must be finite and positive";
			MJR_ERROR_STREAM(message);
			copy_status(message);
			return false;
		}
	}

	for (int i = 0; i < 4; ++i) {
		if (!std::isfinite(iquat[i])) {
			message = "Body inertial quaternion must be finite";
			MJR_ERROR_STREAM(message);
			copy_status(message);
			return false;
		}
	}

	mjtNum quat_norm_sq = 0.0;
	for (int i = 0; i < 4; ++i) {
		quat_norm_sq += iquat[i] * iquat[i];
	}
	const mjtNum quat_norm = std::sqrt(quat_norm_sq);
	if (!std::isfinite(quat_norm) || std::abs(quat_norm - 1.0) > 1e-6) {
		message = "Body inertial quaternion must be normalized";
		MJR_ERROR_STREAM(message);
		copy_status(message);
		return false;
	}

	RecursiveLock sim_lock(physics_thread_mutex_);

	const int body_id = mj_name2id(model_.get(), mjOBJ_BODY, body_name.c_str());
	if (body_id < 1) {
		message = "Could not find body with name " + body_name;
		MJR_ERROR_STREAM(message);
		copy_status(message);
		return false;
	}
	// MuJoCo >= 3.11: mj_setConst raises a fatal mju_error (aborting the process) if the inertial frame of a body
	// compiled as simple changes. Reject before mutating anything. Exact comparison on purpose: MuJoCo's tolerance is
	// not exposed, so any difference is refused (conservative; clients re-sending the current frame still pass).
	if (model_->body_simple[body_id] != 0 && (!std::equal(ipos, ipos + 3, model_->body_ipos + body_id * 3) ||
	                                          !std::equal(iquat, iquat + 4, model_->body_iquat + body_id * 4))) {
		message = "Body '" + body_name +
		          "' is compiled as simple; its inertial frame (ipos/iquat) cannot be changed at runtime. "
		          "Declare it with <body ... simple=\"false\"> in the model (MuJoCo >= 3.11) to allow this.";
		MJR_ERROR_STREAM(message);
		copy_status(message);
		return false;
	}
	MJR_DEBUG_STREAM("\tSetting inertial properties of body '" << body_name << "'");

	// Backup qpos off the MuJoCo arena: mj_setConst nests its own mark/freeStack.
	MutexLock render_lock(camera_publication_transport_.render_mutex);
	std::vector<mjtNum> qpos_tmp(static_cast<size_t>(model_->nq));
	mju_copy(qpos_tmp.data(), data_->qpos, model_->nq);
	MJR_DEBUG("Copied current qpos state");

	model_->body_mass[body_id] = mass;
	mju_copy(model_->body_ipos + body_id * 3, ipos, 3);
	mju_copy(model_->body_inertia + body_id * 3, principal_inertia, 3);
	mju_copy(model_->body_iquat + body_id * 4, iquat, 4);

	mj_setConst(model_.get(), data_.get());
	MJR_DEBUG("Reset constants because of body inertial property change");
	mju_copy(data_->qpos, qpos_tmp.data(), model_->nq);
	MJR_DEBUG("Copied qpos state back to data");

	return true;
}

bool MujocoEnv::GetBodyState(std::string &body_name, mjtNum *pose, mjtNum *twist, mjtNum *mass,
                             const std::string &admin_hash, char *status_message, const int status_sz)
{
	std::string message = "";
	MJR_DEBUG("Getting body state requested");
	if (!VerifyAdminHash(admin_hash)) {
		message = "Unauthorized body state request detected. Ignoring request";
		MJR_ERROR_STREAM(message);
		if (status_message != nullptr) {
			std::strncpy(status_message, message.c_str(), status_sz);
		}
		return false;
	}

	if (body_name.empty()) {
		message = "Body name is empty. Cannot get body state";
		MJR_ERROR_STREAM(message);
		if (status_message != nullptr) {
			std::strncpy(status_message, message.c_str(), status_sz);
		}
		return false;
	}

	int body_id = mj_name2id(model_.get(), mjOBJ_BODY, body_name.c_str());
	if (body_id == -1) {
		MJR_WARN_STREAM("Could not find body with name " << body_name << ". Trying to find geom...");
		int geom_id = mj_name2id(model_.get(), mjOBJ_GEOM, body_name.c_str());
		if (geom_id == -1) {
			message = "Could not find model (not body nor geom) with name " + body_name;
			MJR_ERROR_STREAM(message);
			if (status_message != nullptr) {
				std::strncpy(status_message, message.c_str(), status_sz);
			}
			return false;
		}
		body_id = model_->geom_bodyid[geom_id];
		MJR_WARN_STREAM("Found body named '" << mj_id2name(model_.get(), mjOBJ_BODY, body_id) << "' as parent of geom '"
		                                     << body_name << "'");
		body_name = mj_id2name(model_.get(), mjOBJ_BODY, body_id);
	}

	*mass = model_->body_mass[body_id];

	int jnt_adr     = model_->body_jntadr[body_id];
	int jnt_type    = model_->jnt_type[jnt_adr];
	int num_jnt     = model_->body_jntnum[body_id];
	int jnt_qposadr = model_->jnt_qposadr[jnt_adr];
	int jnt_dofadr  = model_->jnt_dofadr[jnt_adr];

	// Stop sim to get coherent data
	RecursiveLock sim_lock(physics_thread_mutex_);
	if (jnt_adr == -1 || jnt_type != mjJNT_FREE || num_jnt > 1) {
		mju_copy(pose, data_->xpos + body_id * 3, 3);
		mju_copy(pose + 3, data_->xquat + body_id * 4, 4);
		mju_copy(twist, data_->cvel + body_id * 6, 6);
	} else {
		mju_copy(pose, data_->qpos + jnt_qposadr, 7);
		mju_copy(twist, data_->qvel + jnt_dofadr, 6);
	}

	return true;
}

bool MujocoEnv::SetGravity(const mjtNum *gravity, const std::string &admin_hash, char *status_message,
                           const int status_sz)
{
	MJR_DEBUG("Setting gravity requested");
	if (!VerifyAdminHash(admin_hash)) {
		std::string message = "Unauthorized gravity request detected. Ignoring request";
		MJR_ERROR_STREAM(message);
		CopyStatusMessage(status_message, status_sz, message);
		return false;
	}

	std::ostringstream gravity_value;
	gravity_value.precision(std::numeric_limits<double>::max_digits10);
	gravity_value << gravity[0] << " " << gravity[1] << " " << gravity[2];
	const auto result = middleware_core().ApplyRuntimeOptions({ { "gravity", gravity_value.str() } });
	if (!result.ok()) {
		const std::string message =
		    result.error ? "Gravity rejected: " + result.error->field + ": " + result.error->message : "Gravity rejected";
		MJR_ERROR_STREAM(message);
		CopyStatusMessage(status_message, status_sz, message);
		return false;
	}
	return true;
}

bool MujocoEnv::GetGravity(mjtNum *gravity, const std::string &admin_hash, char *status_message, const int status_sz)
{
	MJR_DEBUG("Getting gravity requested");
	if (!VerifyAdminHash(admin_hash)) {
		std::string message = "Unauthorized gravity request detected. Ignoring request";
		MJR_ERROR_STREAM(message);
		CopyStatusMessage(status_message, status_sz, message);
		return false;
	}

	const auto result = middleware_core().GetRuntimeOptions();
	if (!result.ok()) {
		const std::string message =
		    result.error ? "Gravity unavailable: " + result.error->message : "Gravity unavailable";
		MJR_ERROR_STREAM(message);
		CopyStatusMessage(status_message, status_sz, message);
		return false;
	}
	for (int i = 0; i < 3; ++i) {
		gravity[i] = result.effective->gravity[i];
	}
	return true;
}

bool MujocoEnv::SetGeomProperties(const std::string &geom_name, const mjtNum body_mass, const mjtNum friction_slide,
                                  const mjtNum friction_spin, const mjtNum friction_roll, const mjtNum size_x,
                                  const mjtNum size_y, const mjtNum size_z, const mjtNum type, bool set_mass,
                                  bool set_friction, bool set_type, bool set_size, const std::string &admin_hash,
                                  char *status_message, const int status_sz)
{
	std::string message = "";
	MJR_DEBUG("Setting geom properties requested");
	if (!VerifyAdminHash(admin_hash)) {
		message = "Unauthorized geom properties request detected. Ignoring request";
		MJR_ERROR_STREAM(message);
		if (status_message != nullptr) {
			std::strncpy(status_message, message.c_str(), status_sz);
		}
		return false;
	}

	if (geom_name.empty()) {
		message = "Geom name is empty. Cannot set geom properties";
		MJR_ERROR_STREAM(message);
		if (status_message != nullptr) {
			std::strncpy(status_message, message.c_str(), status_sz);
		}
		return false;
	}

	int geom_id = mj_name2id(model_.get(), mjOBJ_GEOM, geom_name.c_str());
	if (geom_id == -1) {
		message = "Could not find model (mujoco geom) with name " + geom_name;
		MJR_ERROR_STREAM(message);
		if (status_message != nullptr) {
			std::strncpy(status_message, message.c_str(), status_sz);
		}
		return false;
	}

	int body_id = model_->geom_bodyid[geom_id];

	MJR_DEBUG_STREAM("\tSetting properties of geom '" << geom_name << "'");
	// Lock mutex to prevent updating the geom while a step is performed
	RecursiveLock sim_lock(physics_thread_mutex_);

	if (set_mass) {
		MJR_DEBUG_STREAM("\tReplacing mass '" << model_->body_mass[body_id] << "' with new mass '" << body_mass << "'");
		model_->body_mass[body_id] = body_mass;
	}
	if (set_friction) {
		MJR_DEBUG_STREAM("\tSetting friction of geom '" << geom_name << "' to " << friction_slide << ", " << friction_spin
		                                                << ", " << friction_roll);
		model_->geom_friction[geom_id * 3]     = friction_slide;
		model_->geom_friction[geom_id * 3 + 1] = friction_spin;
		model_->geom_friction[geom_id * 3 + 2] = friction_roll;
	}
	if (set_type) {
		// Check if type is valid (any of mjtGeom)
		if (type < 0 || type >= mjNGEOMTYPES) {
			message = "Invalid geom type '" + std::to_string(type) + "'. Must be in range [0, " +
			          std::to_string(mjNGEOMTYPES) + ")";
			MJR_ERROR_STREAM(message);
			if (status_message != nullptr) {
				std::strncpy(status_message, message.c_str(), status_sz);
			}
			return false;
		}

		MJR_DEBUG_STREAM("\tSetting type of geom '" << geom_name << "' to " << type);
		model_->geom_type[geom_id] = type;
	}
	if (set_size) {
		if (size_x > model_->geom_size[geom_id * 3] || size_y > model_->geom_size[geom_id * 3 + 1] ||
		    size_z > model_->geom_size[geom_id * 3 + 2]) {
			message = "New geom size is larger than the current size. AABBs are not recomputed, this may cause incorrect "
			          "collisions!";
			MJR_WARN("%s", message.c_str());
			if (status_message != nullptr) {
				std::strncpy(status_message, message.c_str(), status_sz);
			}
		}
		MJR_DEBUG_STREAM("\tSetting size of geom '" << geom_name << "' to " << size_x << ", " << size_y << ", "
		                                            << size_z);
		model_->geom_size[geom_id * 3]     = size_x;
		model_->geom_size[geom_id * 3 + 1] = size_y;
		model_->geom_size[geom_id * 3 + 2] = size_z;

		mj_forward(model_.get(), data_.get());
	}

	if (set_type || set_mass) {
		// Prevent rendering the reset to q0. Backup qpos off the MuJoCo arena:
		// mj_setConst nests its own mark/freeStack, so arena temps under it are unsafe.
		MutexLock render_lock(camera_publication_transport_.render_mutex);
		std::vector<mjtNum> qpos_tmp(static_cast<size_t>(model_->nq));
		mju_copy(qpos_tmp.data(), data_->qpos, model_->nq);
		MJR_DEBUG("Copied current qpos state");
		mj_setConst(model_.get(), data_.get());
		MJR_DEBUG("Reset constants because of geom property change");
		mju_copy(data_->qpos, qpos_tmp.data(), model_->nq);
		MJR_DEBUG("Copied qpos state back to data");
	}

	NotifyGeomChanged(geom_id);
	return true;
}

bool MujocoEnv::GetGeomProperties(const std::string &geom_name, mjtNum &body_mass, mjtNum &friction_slide,
                                  mjtNum &friction_spin, mjtNum &friction_roll, mjtNum &size_x, mjtNum &size_y,
                                  mjtNum &size_z, mjtNum &type, const std::string &admin_hash, char *status_message,
                                  const int status_sz)
{
	std::string message = "";
	MJR_DEBUG("Getting geom properties requested");
	if (!VerifyAdminHash(admin_hash)) {
		message = "Unauthorized geom properties request detected. Ignoring request";
		MJR_ERROR_STREAM(message);
		if (status_message != nullptr) {
			std::strncpy(status_message, message.c_str(), status_sz);
		}
		return false;
	}

	if (geom_name.empty()) {
		message = "Geom name is empty. Cannot get geom properties";
		MJR_ERROR_STREAM(message);
		if (status_message != nullptr) {
			std::strncpy(status_message, message.c_str(), status_sz);
		}
		return false;
	}

	int geom_id = mj_name2id(model_.get(), mjOBJ_GEOM, geom_name.c_str());
	if (geom_id == -1) {
		message = "Could not find model (mujoco geom) with name " + geom_name;
		MJR_ERROR_STREAM(message);
		if (status_message != nullptr) {
			std::strncpy(status_message, message.c_str(), status_sz);
		}
		return false;
	}

	int body_id = model_->geom_bodyid[geom_id];

	// Lock mutex to get data within one step
	std::lock_guard<std::recursive_mutex> lk_sim(physics_thread_mutex_);
	body_mass      = model_->body_mass[body_id];
	friction_slide = model_->geom_friction[geom_id * 3];
	friction_spin  = model_->geom_friction[geom_id * 3 + 1];
	friction_roll  = model_->geom_friction[geom_id * 3 + 2];
	size_x         = model_->geom_size[geom_id * 3];
	size_y         = model_->geom_size[geom_id * 3 + 1];
	size_z         = model_->geom_size[geom_id * 3 + 2];
	type           = model_->geom_type[geom_id];

	return true;
}

bool MujocoEnv::SetEqualityConstraintParameters(const std::string &eq_name, const int &type,
                                                const mjtNum *solver_params, const bool &active,
                                                const std::string &element1, const std::string &element2,
                                                const mjtNum &torquescale, const mjtNum *anchor, const mjtNum *relpose,
                                                const mjtNum *polycoef, const std::string &admin_hash,
                                                char *status_message, const int status_sz)
{
	std::string message = "";
	MJR_DEBUG_STREAM("Setting equality constraint '" << eq_name << "'");

	if (!VerifyAdminHash(admin_hash)) {
		message = "Unauthorized equality constraint request detected. Ignoring request";
		MJR_ERROR_STREAM(message);
		if (status_message != nullptr) {
			std::strncpy(status_message, message.c_str(), status_sz);
		}
		return false;
	}
	RecursiveLock sim_lock(physics_thread_mutex_);
	if (GetControlSnapshot().model_lifecycle != ModelLifecyclePhase::kOperational || model_ == nullptr) {
		message = "No model is loaded. Equality constraint parameters are unavailable";
		MJR_ERROR_STREAM(message);
		if (status_message != nullptr) {
			std::strncpy(status_message, message.c_str(), status_sz);
		}
		return false;
	}
	int eq_id = mj_name2id(model_.get(), mjOBJ_EQUALITY, eq_name.c_str());
	if (eq_id == -1) {
		message = "Could not find equality constraint named '" + eq_name + "'";
		MJR_ERROR_STREAM(message);
		if (status_message != nullptr) {
			std::strncpy(status_message, message.c_str(), status_sz);
		}
		return false;
	}

	mj_markStack(data_.get());
	int *ids = mj_stackAllocInt(data_.get(), 2);

	switch (type) {
		case mjEQ_TENDON:
			if (!element1.empty()) {
				MJR_DEBUG_STREAM("\tSetting element1 of tendon eqc to '" << element1 << "'");
				ids[0] = mj_name2id(model_.get(), mjOBJ_TENDON, element1.c_str());
				if (ids[0] != -1) {
					model_->eq_obj1id[eq_id] = ids[0];
				}
				MJR_WARN_STREAM_COND(ids[0] == -1, "Could not find tendon with name '" << element1 << "'");
			}
			if (!element2.empty()) {
				MJR_DEBUG_STREAM("\tSetting element2 of tendon eqc to '" << element2.c_str() << "'");
				ids[1] = mj_name2id(model_.get(), mjOBJ_TENDON, element2.c_str());
				if (ids[1] != -1) {
					model_->eq_obj2id[eq_id] = ids[1];
				}
				MJR_WARN_STREAM_COND(ids[1] == -1, "Could not find tendon with name '" << element2 << "'");
			}
			if (polycoef != nullptr) {
				MJR_DEBUG_STREAM("\tSetting polycoef of tendon eqc '" << eq_name << "' to " << polycoef[0] << ", "
				                                                      << polycoef[1] << ", " << polycoef[2] << ", "
				                                                      << polycoef[3] << ", " << polycoef[4]);
				mju_copy(model_->eq_data + eq_id * mjNEQDATA, polycoef, 5);
			}
			break;
		case mjEQ_WELD:
			if (!element1.empty()) {
				MJR_DEBUG_STREAM("\tSetting element1 of weld eqc to '" << element1 << "'");
				ids[0] = mj_name2id(model_.get(), mjOBJ_XBODY, element1.c_str());
				if (ids[0] != -1) {
					model_->eq_obj1id[eq_id] = ids[0];
				}
				MJR_WARN_STREAM_COND(ids[0] == -1, "Could not find body with name '" << element1 << "'");
			}
			if (!element2.empty()) {
				MJR_DEBUG_STREAM("\tSetting element2 of weld eqc to '" << element2 << "'");
				ids[1] = mj_name2id(model_.get(), mjOBJ_XBODY, element2.c_str());
				if (ids[1] != -1) {
					model_->eq_obj2id[eq_id] = ids[1];
				}
				MJR_WARN_STREAM_COND(ids[1] == -1, "Could not find body with name '" << element2 << "'");
			}
			if (anchor != nullptr) {
				MJR_DEBUG_STREAM("\tSetting anchor of weld eqc to " << anchor[0] << ", " << anchor[1] << ", " << anchor[2]);
				mju_copy(model_->eq_data + eq_id * mjNEQDATA, anchor, 3);
			}
			if (relpose != nullptr) {
				MJR_DEBUG_STREAM("\tSetting relpose of weld eqc to "
				                 << relpose[0] << ", " << relpose[1] << ", " << relpose[2] << ", " << relpose[3] << ", "
				                 << relpose[4] << ", " << relpose[5] << ", " << relpose[6]);
				mju_copy(model_->eq_data + eq_id * mjNEQDATA + 3, relpose, 7);
				// MuJoCo >= 3.17 flags welds compiled without relpose in the last eq_data slot; mj_setConst re-derives
				// relpose for flagged welds. An explicit relpose must not be overwritten by later mj_setConst calls.
				model_->eq_data[eq_id * mjNEQDATA + mjNEQDATA - 1] = 0;
			}
			if (torquescale != -1) {
				MJR_DEBUG_STREAM("\tSetting torquescale of weld eqc to " << torquescale);
				model_->eq_data[eq_id * mjNEQDATA + 10] = torquescale;
			}
			break;
		case mjEQ_JOINT:
			if (!element1.empty()) {
				MJR_DEBUG_STREAM("\tSetting element1 of joint eqc to '" << element1 << "'");
				ids[0] = mj_name2id(model_.get(), mjOBJ_JOINT, element1.c_str());
				if (ids[0] != -1) {
					model_->eq_obj1id[eq_id] = ids[0];
				}
				MJR_WARN_STREAM_COND(ids[0] == -1, "Could not find joint with name '" << element1 << "'");
			}
			if (!element2.empty()) {
				MJR_DEBUG_STREAM("\tSetting element2 of joint eqc to '" << element2 << "'");
				ids[1] = mj_name2id(model_.get(), mjOBJ_JOINT, element2.c_str());
				if (ids[1] != -1) {
					model_->eq_obj2id[eq_id] = ids[1];
				}
				MJR_WARN_STREAM_COND(ids[1] == -1, "Could not find joint with name '" << element2 << "'");
			}
			if (polycoef != nullptr) {
				MJR_DEBUG_STREAM("\tSetting polycoef of joint eqc '" << eq_name << "' to " << polycoef[0] << ", "
				                                                     << polycoef[1] << ", " << polycoef[2] << ", "
				                                                     << polycoef[3] << ", " << polycoef[4]);
				mju_copy(model_->eq_data + eq_id * mjNEQDATA, polycoef, 5);
			}
			break;
		case mjEQ_CONNECT:
			if (!element1.empty()) {
				MJR_DEBUG_STREAM("\tSetting element1 of connect eqc to '" << element1 << "'");
				ids[0] = mj_name2id(model_.get(), mjOBJ_XBODY, element1.c_str());
				if (ids[0] != -1) {
					model_->eq_obj1id[eq_id] = ids[0];
				}
				MJR_WARN_STREAM_COND(ids[0] == -1, "Could not find body with name '" << element1 << "'");
			}
			if (!element2.empty()) {
				MJR_DEBUG_STREAM("\tSetting element2 of connect eqc to '" << element2 << "'");
				ids[1] = mj_name2id(model_.get(), mjOBJ_XBODY, element2.c_str());
				if (ids[1] != -1) {
					model_->eq_obj2id[eq_id] = ids[1];
				}
				MJR_WARN_STREAM_COND(ids[1] == -1, "Could not find body with name '" << element2 << "'");
			}
			if (anchor != nullptr) {
				MJR_DEBUG_STREAM("\tSetting anchor of connect eqc to " << anchor[0] << ", " << anchor[1] << ", "
				                                                       << anchor[2]);
				mju_copy(model_->eq_data + eq_id * mjNEQDATA, anchor, 3);
			}
			break;

		default:
			MJR_ERROR_STREAM("Invalid equality constraint type '" << type << "'"
			                                                      << ". Must be a valid mjEQ type");
			break;
	}
	mj_freeStack(data_.get());
	data_->eq_active[eq_id] = active;
	if (solver_params != nullptr) {
		MJR_DEBUG_STREAM("\tSetting solver parameters of eqc to " << solver_params[0] << ", " << solver_params[1] << ", "
		                                                          << solver_params[2] << ", " << solver_params[3] << ", "
		                                                          << solver_params[4] << ", " << solver_params[5] << ", "
		                                                          << solver_params[6]);
		mju_copy(model_->eq_solimp + eq_id * mjNIMP, solver_params, mjNIMP);
		mju_copy(model_->eq_solref + eq_id * mjNREF, solver_params + mjNIMP, mjNREF);
	}
	return true;
}

bool MujocoEnv::GetEqualityConstraintParameters(const std::string &eq_name, int &type, mjtNum *solver_params,
                                                bool &active, std::string &element1, std::string &element2,
                                                mjtNum &torquescale, mjtNum *anchor, mjtNum *relpose, mjtNum *polycoef,
                                                const std::string &admin_hash, char *status_message,
                                                const int status_sz)
{
	MJR_DEBUG_STREAM("Getting equality constraint '" << eq_name << "'");
	if (!VerifyAdminHash(admin_hash)) {
		std::string message = "Unauthorized equality constraint request detected. Ignoring request";
		MJR_ERROR_STREAM(message);
		if (status_message != nullptr) {
			std::strncpy(status_message, message.c_str(), status_sz);
		}
		return false;
	}
	RecursiveLock sim_lock(physics_thread_mutex_);
	if (GetControlSnapshot().model_lifecycle != ModelLifecyclePhase::kOperational || model_ == nullptr) {
		std::string message = "No model is loaded. Equality constraint parameters are unavailable";
		MJR_ERROR_STREAM(message);
		if (status_message != nullptr) {
			std::strncpy(status_message, message.c_str(), status_sz);
		}
		return false;
	}
	int eq_id = mj_name2id(model_.get(), mjOBJ_EQUALITY, eq_name.c_str());
	if (eq_id == -1) {
		std::string message = "Could not find equality constraint named '" + eq_name + "'";
		MJR_ERROR_STREAM(message);
		if (status_message != nullptr) {
			std::strncpy(status_message, message.c_str(), status_sz);
		}
		return false;
	}
	MJR_DEBUG_STREAM("Found equality constraint '" << eq_name << "' with id " << eq_id);

	type   = model_->eq_type[eq_id];
	active = data_->eq_active[eq_id];
	mju_copy(solver_params, model_->eq_solimp + eq_id * mjNIMP, mjNIMP);
	mju_copy(solver_params + mjNIMP, model_->eq_solref + eq_id * mjNREF, mjNREF);

	switch (type) {
		case mjEQ_TENDON: {
			const char *e1_c = mj_id2name(model_.get(), mjOBJ_TENDON, model_->eq_obj1id[eq_id]);
			const char *e2_c = mj_id2name(model_.get(), mjOBJ_TENDON, model_->eq_obj2id[eq_id]);
			if (e1_c != nullptr) {
				element1 = e1_c;
			}
			if (e2_c != nullptr) {
				element2 = e2_c;
			}
			mju_copy(polycoef, model_->eq_data + eq_id * mjNEQDATA, 5);
			break;
		}
		case mjEQ_WELD: {
			const char *e1_c = mj_id2name(model_.get(), mjOBJ_XBODY, model_->eq_obj1id[eq_id]);
			const char *e2_c = mj_id2name(model_.get(), mjOBJ_XBODY, model_->eq_obj2id[eq_id]);
			if (e1_c != nullptr) {
				element1 = e1_c;
			}
			if (e2_c != nullptr) {
				element2 = e2_c;
			}
			mju_copy(anchor, model_->eq_data + eq_id * mjNEQDATA, 3);
			mju_copy(relpose, model_->eq_data + eq_id * mjNEQDATA + 3, 7);
			torquescale = model_->eq_data[eq_id * mjNEQDATA + 10];
			break;
		}
		case mjEQ_JOINT: {
			const char *e1_c = mj_id2name(model_.get(), mjOBJ_JOINT, model_->eq_obj1id[eq_id]);
			const char *e2_c = mj_id2name(model_.get(), mjOBJ_JOINT, model_->eq_obj2id[eq_id]);
			if (e1_c != nullptr) {
				element1 = e1_c;
			}
			if (e2_c != nullptr) {
				element2 = e2_c;
			}
			mju_copy(polycoef, model_->eq_data + eq_id * mjNEQDATA, 5);
			break;
		}
		case mjEQ_CONNECT: {
			const char *e1_c = mj_id2name(model_.get(), mjOBJ_XBODY, model_->eq_obj1id[eq_id]);
			const char *e2_c = mj_id2name(model_.get(), mjOBJ_XBODY, model_->eq_obj2id[eq_id]);
			if (e1_c != nullptr) {
				element1 = e1_c;
			}
			if (e2_c != nullptr) {
				element2 = e2_c;
			}
			mju_copy(anchor, model_->eq_data + eq_id * mjNEQDATA, 3);
			break;
		}
		default:
			MJR_ERROR_STREAM("Invalid equality constraint type '" << type << "'"
			                                                      << ". Must be a valid mjEQ type");
			break;
	}
	return true;
}

void MujocoEnv::GetSimulationStatus(int &status, std::string &description)
{
	status = GetOperationalStatus();

	switch (status) {
		case 0:
			description = "Simulation is ready";
			break;
		case 1:
			description = "Loading in progress";
			break;
		default: // >= 2
			description = "Loading issued";
			break;
	}
}

void MujocoEnv::GetSimInfo(std::string &model_path, bool &model_valid, int &load_count, int &loading_state,
                           std::string &loading_description, bool &paused, int &pending_sim_steps, float &rt_measured,
                           float &rt_setting)
{
	const auto info     = GetSimInfo();
	model_path          = info.model_path;
	model_valid         = info.model_valid;
	load_count          = info.load_count;
	loading_state       = info.loading_state;
	loading_description = info.loading_description;
	paused              = info.paused;
	pending_sim_steps   = info.pending_sim_steps;
	rt_measured         = info.rt_measured;
	rt_setting          = info.rt_setting;
}

EnvSettings MujocoEnv::GetSettings() const
{
	std::lock_guard<std::mutex> lock(render_policy_mutex_);
	return settings_;
}

SimState MujocoEnv::GetSimState() const
{
	return sim_state_;
}

SimInfo MujocoEnv::GetSimInfo()
{
	const auto control_snapshot = control_state_.Snapshot();
	SimInfo info;
	info.model_path  = filename_;
	info.model_valid = sim_state_.model_valid;
	info.load_count  = static_cast<int>(sim_state_.load_count);
	GetSimulationStatus(info.loading_state, info.loading_description);
	info.paused            = !control_snapshot.running;
	info.pending_sim_steps = control_snapshot.pending_steps;
	info.rt_measured       = 1.f / sim_state_.measured_slowdown;
	info.rt_setting        = percentRealTime[control_snapshot.real_time_index] / 100.f;
	return info;
}

// Helper function to retrieve the real-time factor closest to the requested value
// adapted from https://www.geeksforgeeks.org/find-closest-number-array/
float FindClosestRecursive(const float arr[], uint left, uint right, float target)
{
	if (left == right) {
		return arr[left];
	}

	uint mid            = (left + right) / 2;
	float left_closest  = FindClosestRecursive(arr, left, mid, target);
	float right_closest = FindClosestRecursive(arr, mid + 1, right, target);

	if (abs(left_closest - target) <= abs(right_closest - target)) {
		return left_closest;
	} else {
		return right_closest;
	}
}

bool MujocoEnv::SetRealTimeFactor(const float &rt_factor, const std::string &admin_hash, char *status_message,
                                  const int status_sz)
{
	MJR_DEBUG_STREAM("Setting real-time factor to " << rt_factor);
	if (!VerifyAdminHash(admin_hash)) {
		std::string message = "Unauthorized real-time factor request detected. Ignoring request";
		MJR_ERROR_STREAM(message);
		if (status_message != nullptr) {
			std::strncpy(status_message, message.c_str(), status_sz);
		}
		return false;
	}

	if (rt_factor < 0) {
		MJR_DEBUG("Setting to unbound rt mode");
		SetRealTimeIndex(0);
		return true;
	}

	size_t num_clicks = sizeof(percentRealTime) / sizeof(percentRealTime[0]);
	// start at 1 to skip the unbound mode if the rt_factor value is small but non-negative.
	float closest_rt = FindClosestRecursive(percentRealTime, 1, num_clicks - 1, rt_factor * 100.f);
	MJR_WARN_STREAM_COND(fabs(closest_rt / 100.f - rt_factor) > 0.001f,
	                     "Requested real-time factor " << rt_factor
	                                                   << " is not available. Setting to closest available value "
	                                                   << closest_rt / 100.f);

	// get index of closest real-time factor
	auto it = std::find(std::begin(percentRealTime), std::end(percentRealTime), closest_rt);
	SetRealTimeIndex(static_cast<int>(std::distance(std::begin(percentRealTime), it)));
	return true;
}

std::vector<PluginStat> MujocoEnv::GetPluginStats() const
{
	return middleware_core_->PluginStatistics();
}

std::vector<PluginHandle> MujocoEnv::GetPluginHandles() const
{
	return middleware_core_->GetPluginHandles();
}

int MujocoEnv::GetPluginStats(std::vector<std::string> &names, std::vector<std::string> &types,
                              std::vector<double> &load_time, std::vector<double> &reset_time,
                              std::vector<double> &step_time_control, std::vector<double> &step_time_passive,
                              std::vector<double> &step_time_render, std::vector<double> &step_time_last_stage)
{
	names.clear();
	types.clear();
	load_time.clear();
	reset_time.clear();
	step_time_control.clear();
	step_time_passive.clear();
	step_time_render.clear();
	step_time_last_stage.clear();

	const auto stats = GetPluginStats();
	for (const auto &stat : stats) {
		names.emplace_back(stat.name);
		types.emplace_back(stat.type);
		load_time.emplace_back(stat.load_time);
		reset_time.emplace_back(stat.reset_time);
		step_time_control.emplace_back(stat.ema_steptime_control);
		step_time_passive.emplace_back(stat.ema_steptime_passive);
		step_time_render.emplace_back(stat.ema_steptime_render);
		step_time_last_stage.emplace_back(stat.ema_steptime_last_stage);
	}
	return static_cast<int>(stats.size());
}

// ---- Middleware Core backend adapter (mechanics only; decision rules live in MiddlewareCore) ----

std::unique_ptr<detail::EnvControlBackend> MujocoEnv::MakeControlBackend(MujocoEnv &env)
{
	return std::make_unique<detail::EnvControlBackend>(env);
}

std::unique_ptr<middleware::MiddlewareCore> MujocoEnv::MakeMiddlewareCore(detail::EnvControlBackend &backend)
{
	return std::make_unique<middleware::MiddlewareCore>(backend);
}

namespace detail {

void EnvControlBackend::ControlWithPhysicsLock(const std::function<void()> &func)
{
	RecursiveLock lock(env_.physics_thread_mutex_);
	func();
}

std::uint64_t EnvControlBackend::ControlAdmissionEpoch() const
{
	return env_.runtime_options_admission_epoch_.load();
}

SimulationControlSnapshot EnvControlBackend::ControlSnapshot() const
{
	return env_.control_state_.Snapshot();
}

mjOption *EnvControlBackend::ControlModelOption()
{
	return env_.model_ ? &env_.model_->opt : nullptr;
}

bool EnvControlBackend::ControlHasModel() const
{
	return env_.model_ != nullptr;
}

void EnvControlBackend::ControlNotifySettingsChanged()
{
	env_.settings_.settings_changed.store(1);
}

bool EnvControlBackend::ControlVerifyAdminHash(const std::string &hash)
{
	return env_.VerifyAdminHash(hash);
}

void EnvControlBackend::ControlSetPaused(bool paused, bool notify_settings_changed)
{
	env_.ApplyPauseState(paused, notify_settings_changed);
}

void EnvControlBackend::ControlSetAdminHash(const std::string &hash)
{
	mju::strcpy_arr(env_.settings_.admin_hash, hash.c_str());
}

std::string EnvControlBackend::ControlAdminHash() const
{
	return env_.settings_.admin_hash;
}

bool EnvControlBackend::ControlEvalMode() const
{
	return env_.settings_.eval_mode;
}

bool EnvControlBackend::ControlOnPhysicsThread() const
{
	return std::this_thread::get_id() == env_.physics_thread_handle_.get_id();
}

bool EnvControlBackend::ControlWaitPhysicsQuiescent()
{
	// running is cleared immediately; wait until physics releases the lock so any
	// in-flight free-run step (and its LastStage publishes) has finished.
	const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
	while (std::chrono::steady_clock::now() < deadline) {
		if (env_.physics_thread_mutex_.try_lock()) {
			env_.physics_thread_mutex_.unlock();
			return true;
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(1));
	}
	return false;
}

bool EnvControlBackend::ControlAdmitManualSteps(int num_steps, ManualStepToken *token)
{
	// Keep model ownership validation in the same physics -> control admission boundary as lifecycle requests.
	RecursiveLock physics_lock(env_.physics_thread_mutex_);
	return env_.WithControlState([this, num_steps, token]() {
		if (env_.model_ == nullptr) {
			MJR_ERROR("No model loaded. Cannot admit manual steps");
			return false;
		}
		return env_.control_state_.RequestSteps(num_steps, token);
	});
}

ManualStepSnapshot EnvControlBackend::ControlManualStepSnapshot(ManualStepToken token) const
{
	return env_.control_state_.GetManualStepSnapshot(token);
}

ManualStepSnapshot EnvControlBackend::ControlWaitManualStepUpdate(ManualStepToken token, int observed) const
{
	return env_.control_state_.WaitForManualStepUpdate(token, observed);
}

bool EnvControlBackend::ControlCancelManualSteps(ManualStepToken token)
{
	return env_.WithControlState([this, token]() { return env_.control_state_.CancelPendingSteps(token); });
}

void EnvControlBackend::ControlAcknowledgeManualStep(ManualStepToken token)
{
	env_.WithControlState([this, token]() { env_.control_state_.AcknowledgeManualStep(token); });
}

void EnvControlBackend::ControlRequestReset()
{
	env_.WithControlState([this]() { env_.control_state_.RequestReset(); });
}

void EnvControlBackend::ControlRequestReload()
{
	env_.PublishLoadRequest(3, []() {});
}

void EnvControlBackend::ControlRequestReloadWorld()
{
	throw std::logic_error("Reload world is not supported by MujocoEnv");
}

void EnvControlBackend::ControlRequestReloadWorldFromPath(const std::string &, const std::optional<WorldPlacement> &)
{
	throw std::logic_error("Reload world is not supported by MujocoEnv");
}

void EnvControlBackend::ControlRequestShutdown()
{
	// Plugin-requested shutdown is Studio-only; MujocoEnv keeps its own shutdown path.
	ControlLogError("Plugin shutdown requests are not supported by MujocoEnv");
}

int EnvControlBackend::ControlOperationalStatus()
{
	return env_.GetOperationalStatus();
}

HostLoadInfo EnvControlBackend::ControlHostLoadInfo() const
{
	HostLoadInfo info;
	info.model_path                = env_.filename_;
	info.load_count                = static_cast<int>(env_.sim_state_.load_count);
	info.measured_real_time_factor = 1.0 / static_cast<double>(env_.sim_state_.measured_slowdown);
	return info;
}

std::size_t EnvControlBackend::ControlMaxModelStringLength() const
{
	return MujocoEnv::kMaxFilenameLength;
}

void EnvControlBackend::ControlQueueModelStringLoad(const std::string &model)
{
	env_.QueueModelFilenameForLoad(model, 2);
}

bool EnvControlBackend::ControlLoadResult(char *load_error, int error_sz)
{
	if (load_error != nullptr) {
		std::strncpy(load_error, env_.load_error_, error_sz);
	}
	return env_.sim_state_.model_valid;
}

void EnvControlBackend::ControlCopyBackToSpec()
{
	// The env host never edits through a SpecEditor spec, so there is no spec to carry model changes into.
}

std::string EnvControlBackend::ControlAttachFromString(const std::string &, const std::string &)
{
	throw std::logic_error("Attach is not supported by MujocoEnv");
}

std::string EnvControlBackend::ControlAttachFromPath(const std::string &, const std::string &)
{
	throw std::logic_error("Attach is not supported by MujocoEnv");
}

std::string EnvControlBackend::ControlAttachFromSpec(mjSpec *, const std::string &)
{
	throw std::logic_error("Attach is not supported by MujocoEnv");
}

void EnvControlBackend::ControlDetachBody(const std::string &)
{
	throw std::logic_error("Detach is not supported by MujocoEnv");
}

void EnvControlBackend::ControlSetRealTimeFactor(double)
{
	throw std::logic_error("Setting the real-time factor through the Control API is not supported by MujocoEnv");
}

double EnvControlBackend::ControlRealTimeFactor() const
{
	throw std::logic_error("Reading the real-time factor through the Control API is not supported by MujocoEnv");
}

void EnvControlBackend::ControlReadModel(const std::function<void(const mjModel &, const mjData &)> &)
{
	throw std::logic_error("Reading the live model through the Control API is not supported by MujocoEnv");
}

void EnvControlBackend::ControlApplyDataEdits(std::function<void(mjModel *, mjData *)>)
{
	throw std::logic_error("Editing the live data through the Control API is not supported by MujocoEnv");
}

void EnvControlBackend::ControlApplyModelEdits(std::function<void(mjModel *, mjData *)>)
{
	throw std::logic_error("Editing the live model through the Control API is not supported by MujocoEnv");
}

void EnvControlBackend::ControlEditSpec(const std::function<void(mjSpec &)> &)
{
	throw std::logic_error("Spec edits through the Control API are not supported by MujocoEnv");
}

void EnvControlBackend::ControlLogDebug(const std::string &message)
{
	MJR_DEBUG("%s", message.c_str());
}

void EnvControlBackend::ControlLogWarn(const std::string &message)
{
	MJR_WARN("%s", message.c_str());
}

void EnvControlBackend::ControlLogError(const std::string &message)
{
	MJR_ERROR("%s", message.c_str());
}

} // namespace detail

} // namespace mujoco_ros
