#include <gtest/gtest.h>

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <mujoco_nexus/core_log.hpp>
#include <mujoco_nexus/extended_params.hpp>

#include "core_logging.hpp"

namespace mju = mujoco_nexus;

namespace {

struct CapturedLine
{
	mju::CoreLogLevel level;
	std::string message;
};

class CoreLogTest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		mju::SetCoreLogSink([this](mju::CoreLogLevel level, const std::string &message) {
			std::lock_guard<std::mutex> lock(mutex_);
			lines_.push_back({ level, message });
		});
	}

	void TearDown() override
	{
		mju::SetCoreLogSink(nullptr);
		mju::SetCoreLogDebugEnabled(false);
	}

	std::vector<CapturedLine> Lines()
	{
		std::lock_guard<std::mutex> lock(mutex_);
		return lines_;
	}

private:
	std::mutex mutex_;
	std::vector<CapturedLine> lines_;
};

} // namespace

TEST_F(CoreLogTest, InstalledSinkReceivesExtendedParamsWarn)
{
	mju::ExtendedParamsEntry entry;
	entry.custom_doc = std::make_unique<tinyxml2::XMLDocument>();
	ASSERT_EQ(entry.custom_doc->Parse("<extended_params name=\"joint1\"><unregistered_tag/></extended_params>"),
	          tinyxml2::XML_SUCCESS);
	entry.custom_xml = entry.custom_doc->RootElement();
	const mju::ExtendedParamsHandlerRegistry empty_registry;

	mju::DispatchCustomExtendedParams("joint1", entry, empty_registry);

	const auto lines = Lines();
	ASSERT_EQ(lines.size(), 1u);
	EXPECT_EQ(lines[0].level, mju::CoreLogLevel::Warn);
	EXPECT_NE(lines[0].message.find("unregistered_tag"), std::string::npos) << lines[0].message;
}

TEST_F(CoreLogTest, DebugLinesReachSinkOnlyWhileEnabled)
{
	int formatted = 0;
	auto format   = [&formatted]() { return ++formatted; };

	MJR_NEXUS_DEBUG_STREAM("hidden " << format());
	EXPECT_EQ(formatted, 0);
	EXPECT_TRUE(Lines().empty());

	mju::SetCoreLogDebugEnabled(true);
	MJR_NEXUS_DEBUG_STREAM("shown " << format());

	const auto lines = Lines();
	ASSERT_EQ(lines.size(), 1u);
	EXPECT_EQ(lines[0].level, mju::CoreLogLevel::Debug);
	EXPECT_EQ(lines[0].message, "shown 1");
}
