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

#include <gtest/gtest.h>
#include <mujoco/mujoco.h>
#include <mujoco_nexus/rendering/camera_descriptor.hpp>
#include <mujoco_nexus/rendering/visual_option_defaults.hpp>

TEST(ViewerGeomDefaults, HidesGroup2AfterDefaultOption)
{
	mjvOption opt;
	mjv_defaultOption(&opt);
	ASSERT_NE(opt.geomgroup[2], 0); // MuJoCo default enables 0/1/2
	mujoco_nexus::ApplyInteractiveViewerGeomDefaults(&opt);
	EXPECT_EQ(opt.geomgroup[0], 1);
	EXPECT_EQ(opt.geomgroup[1], 1);
	EXPECT_EQ(opt.geomgroup[2], 0);
}

TEST(ViewerGeomDefaults, OffscreenDefaultCameraVisualOptionsMatchViewer)
{
	mjvOption viewer_opt;
	mjv_defaultOption(&viewer_opt);
	mujoco_nexus::ApplyInteractiveViewerGeomDefaults(&viewer_opt);

	const auto offscreen_opt = mujoco_nexus::rendering::DefaultCameraVisualOptions();
	EXPECT_EQ(offscreen_opt.geomgroup[0], viewer_opt.geomgroup[0]);
	EXPECT_EQ(offscreen_opt.geomgroup[1], viewer_opt.geomgroup[1]);
	EXPECT_EQ(offscreen_opt.geomgroup[2], viewer_opt.geomgroup[2]);
	EXPECT_EQ(offscreen_opt.geomgroup[2], 0);
}
