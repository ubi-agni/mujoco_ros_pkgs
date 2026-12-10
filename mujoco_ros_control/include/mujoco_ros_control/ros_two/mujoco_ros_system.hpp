#ifndef MUJOCO_ROS_CONTROL_SYSTEM__MUJOCO_ROS_CONTROL_SYSTEM_HPP_
#define MUJOCO_ROS_CONTROL_SYSTEM__MUJOCO_ROS_CONTROL_SYSTEM_HPP_

#include "mujoco_ros_control/ros_two/visibility_control.hpp"

#include <string>
#include <vector>
#include <mujoco/mujoco.h>

#include "mujoco_ros_control/ros_two/mujoco_ros_system_interface.hpp"
#include "rclcpp/version.h"
#include "rclcpp_lifecycle/state.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"

namespace mujoco_nexus::ros {
namespace control {
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

// Forward declaration
class MujocoRosSystemPrivate;

// These class must inherit `ign_ros2_control::IgnitionSystemInterface` which implements a
// simulated `ros2_control` `hardware_interface::SystemInterface`.

class MujocoRosSystem : public MujocoRosSystemInterface
{
public:
	// Documentation Inherited
	// Jazzy+ hardware_interface uses HardwareComponentInterfaceParams; Humble keeps HardwareInfo.
#if RCLCPP_VERSION_GTE(28, 0, 0)
	CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams &params) override;
#else
	CallbackReturn on_init(const hardware_interface::HardwareInfo &system_info) override;
#endif

	CallbackReturn on_configure(const rclcpp_lifecycle::State & /*previous_state*/) override;

	// Documentation Inherited
	std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

	// Documentation Inherited
	std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

	// Documentation Inherited
	CallbackReturn on_activate(const rclcpp_lifecycle::State & /*previous_state*/) override;

	// Documentation Inherited
	CallbackReturn on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/) override;

	// Documentation Inherited
	hardware_interface::return_type
	prepare_command_mode_switch(const std::vector<std::string> &start_interfaces,
	                            const std::vector<std::string> &stop_interfaces) override;

	// Documentation Inherited
	hardware_interface::return_type
	perform_command_mode_switch(const std::vector<std::string> & /*start_interfaces*/,
	                            const std::vector<std::string> & /*stop_interfaces*/) override;

	// Documentation Inherited
	hardware_interface::return_type read(const rclcpp::Time &time, const rclcpp::Duration &period) override;

	// Documentation Inherited
	hardware_interface::return_type write(const rclcpp::Time &time, const rclcpp::Duration & /*period*/) override;

	// Documentation Inherited
	bool initSim(rclcpp_lifecycle::LifecycleNode::SharedPtr &model_nh,
	             const hardware_interface::HardwareInfo &hardware_info, const mjModel *m, mjData *d,
	             unsigned int &update_rate) override;

private:
	// Register a sensor (for now just IMUs)
	// \param[in] hardware_info hardware information where the data of
	// the sensors is extract.
	// void registerSensors(
	//   const hardware_interface::HardwareInfo & hardware_info);

	/// \brief Private data class
	std::unique_ptr<MujocoRosSystemPrivate> dataPtr_;
};

struct jointData
{
	/// \brief Joint's names.
	std::string name;

	/// \brief Joint's mujoco qpos id
	int joint_qposadr;

	/// \brief Joint's mujoco qvel id, also used for qfrc_applied
	int joint_dofadr;

	/// @brief Corresponding joint's effort (torque) actuator index
	int act_effidx = -1;
	/// @brief Corresponding joint's position actuator index
	int act_posidx = -1;
	/// @brief Corresponding joint's velocity actuator index
	int act_velidx = -1;

	/// @brief If true, no MuJoCo actuator target should be used for this joint.
	bool ignore_actuators = false;

	/// \brief Current joint position
	double joint_position;

	/// \brief Current joint velocity
	double joint_velocity;

	/// \brief Current joint effort
	double joint_effort;

	/// \brief Current cmd joint position
	double joint_position_cmd;

	/// \brief Current cmd joint velocity
	double joint_velocity_cmd;

	/// \brief Current cmd joint effort
	double joint_effort_cmd;

	/// \brief flag if joint is actuated (has command interfaces) or passive
	bool is_actuated;

	/// \brief value to be used for setting velocity actuator's gain, if it exists
	double kv;

	/// \brief value to be used for setting position actuator's gain, if it exists
	double kp;

	/// \brief maximum generalized effort to apply in fallback mode.
	double effort_limit;

	/// \brief Control method defined in the URDF for each joint.
	mujoco_nexus::ros::control::MujocoRosSystemInterface::ControlMethod joint_control_method;
};

class MujocoRosSystemPrivate
{
public:
	MujocoRosSystemPrivate() = default;

	~MujocoRosSystemPrivate() = default;
	/// \brief Degrees od freedom.
	size_t n_dof_;

	/// \brief last time the write method was called.
	rclcpp::Time last_update_sim_time_mj_;

	/// \brief vector with the joint's names.
	std::vector<struct jointData> joints_;

	// /// \brief vector with the imus .
	// std::vector<std::shared_ptr<ImuData>> imus_;

	/// \brief state interfaces that will be exported to the Resource Manager
	std::vector<hardware_interface::StateInterface> state_interfaces_;

	/// \brief command interfaces that will be exported to the Resource Manager
	std::vector<hardware_interface::CommandInterface> command_interfaces_;

	/// \brief Mujoco data pointer
	mjData *d_;

	/// \brief Mujoco model pointer
	const mjModel *m_;

	/// \brief controller update rate
	unsigned int *update_rate;

	std::string robot_name_;

	bool ignore_actuators_;
};

} // namespace control
} // namespace mujoco_nexus::ros

#endif // MUJOCO_ROS_CONTROL_SYSTEM__MUJOCO_ROS_CONTROL_SYSTEM_HPP_
