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

#include <mujoco_nexus/description_text_inject.hpp>

#include <gtest/gtest.h>

#include <stdexcept>

using namespace mujoco_nexus;

class DescriptionTextInject : public ::testing::Test
{
protected:
	void SetUp() override { ClearDescriptionTextInjectHandlersForTest(); }
	void TearDown() override { ClearDescriptionTextInjectHandlersForTest(); }
};

TEST_F(DescriptionTextInject, EmptyRegistryReturnsInputUnchanged)
{
	EXPECT_EQ(ApplyUrdfInjectHandlers("<robot/>"), "<robot/>");
	EXPECT_EQ(ApplySrdfInjectHandlers("<robot/>"), "<robot/>");
}

TEST_F(DescriptionTextInject, UrdfHandlersChainInRegistrationOrder)
{
	RegisterUrdfInjectHandler([](std::string t) { return t + "A"; });
	RegisterUrdfInjectHandler([](std::string t) { return t + "B"; });
	EXPECT_EQ(ApplyUrdfInjectHandlers("x"), "xAB");
}

TEST_F(DescriptionTextInject, SrdfHandlersIndependentOfUrdf)
{
	RegisterUrdfInjectHandler([](std::string t) { return t + "U"; });
	RegisterSrdfInjectHandler([](std::string t) { return t + "S"; });
	EXPECT_EQ(ApplyUrdfInjectHandlers("x"), "xU");
	EXPECT_EQ(ApplySrdfInjectHandlers("x"), "xS");
}

TEST_F(DescriptionTextInject, ThrowingHandlerPropagates)
{
	RegisterUrdfInjectHandler([](std::string) -> std::string { throw std::runtime_error("inject failed"); });
	RegisterSrdfInjectHandler([](std::string) -> std::string { throw std::runtime_error("inject failed"); });
	EXPECT_THROW(ApplyUrdfInjectHandlers("x"), std::runtime_error);
	EXPECT_THROW(ApplySrdfInjectHandlers("x"), std::runtime_error);
}
