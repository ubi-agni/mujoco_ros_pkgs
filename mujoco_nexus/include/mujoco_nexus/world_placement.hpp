#pragma once

#include <array>

#include <mujoco/mujoco.h>

namespace mujoco_nexus {

/// Where a composed robot's root body is placed, in world coordinates (replacing, not stacking on, a spawn_frame).
/// `quat` is wxyz (MuJoCo order), not the xyzw of ROS messages.
struct WorldPlacement
{
	std::array<mjtNum, 3> pos;
	std::array<mjtNum, 4> quat;
};

} // namespace mujoco_nexus
