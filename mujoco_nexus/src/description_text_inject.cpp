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

#include <mutex>
#include <stdexcept>
#include <utility>
#include <vector>

namespace mujoco_nexus {

namespace {

// Register/Apply are mutex-guarded so a dlopen-time static registrar can
// populate the chain while another thread loads a description.
struct InjectChain
{
	std::mutex mutex;
	std::vector<DescriptionTextInjectHandler> handlers;

	void Register(DescriptionTextInjectHandler handler)
	{
		if (!handler)
			throw std::runtime_error("Description inject: handler must be callable");
		std::lock_guard<std::mutex> lock(mutex);
		handlers.push_back(std::move(handler));
	}

	std::string Apply(std::string text)
	{
		// Copy so handlers run without the lock and may register further handlers.
		std::vector<DescriptionTextInjectHandler> snapshot;
		{
			std::lock_guard<std::mutex> lock(mutex);
			snapshot = handlers;
		}
		for (const auto &handler : snapshot)
			text = handler(std::move(text));
		return text;
	}

	void Clear()
	{
		std::lock_guard<std::mutex> lock(mutex);
		handlers.clear();
	}
};

InjectChain &UrdfChain()
{
	static InjectChain chain;
	return chain;
}

InjectChain &SrdfChain()
{
	static InjectChain chain;
	return chain;
}

} // namespace

void RegisterUrdfInjectHandler(DescriptionTextInjectHandler handler)
{
	UrdfChain().Register(std::move(handler));
}

void RegisterSrdfInjectHandler(DescriptionTextInjectHandler handler)
{
	SrdfChain().Register(std::move(handler));
}

std::string ApplyUrdfInjectHandlers(std::string text)
{
	return UrdfChain().Apply(std::move(text));
}

std::string ApplySrdfInjectHandlers(std::string text)
{
	return SrdfChain().Apply(std::move(text));
}

void ClearDescriptionTextInjectHandlersForTest()
{
	UrdfChain().Clear();
	SrdfChain().Clear();
}

} // namespace mujoco_nexus
