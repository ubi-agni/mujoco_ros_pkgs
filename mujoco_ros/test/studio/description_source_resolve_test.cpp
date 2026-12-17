// Resolves description sources to text through a real ROS 2 graph: a latched std_msgs/String publisher stands in for
// the node that owns the description.

#include <gtest/gtest.h>

#include <mujoco/mujoco.h>
#include <mujoco_nexus/description_text_inject.hpp>
#include <mujoco_nexus/studio/description_prepare.hpp>
#include <mujoco_nexus/ros/studio/description_source_resolve.hpp>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include <chrono>
#include <cstdio>
#include <fstream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

namespace {

using mujoco_nexus::DescriptionBundle;
using mujoco_nexus::DescriptionSource;
using mujoco_nexus::ros::studio::ResolveDescriptionSourceToText;
using mujoco_nexus::studio::ConvertResolvedDescription;
using mujoco_nexus::studio::InitialLoad;
using mujoco_nexus::studio::ResolvedDescriptionTexts;

std::string Resource(const std::string &name)
{
	return std::string(TEST_RESOURCES_DIR) + "/" + name;
}

std::string ReadAll(const std::string &path)
{
	std::ifstream in(path, std::ios::binary);
	std::ostringstream text;
	text << in.rdbuf();
	return text.str();
}

DescriptionSource FileSource(const std::string &path)
{
	DescriptionSource source;
	source.kind = DescriptionSource::Kind::kFile;
	source.path = path;
	return source;
}

DescriptionSource TopicSource(const std::string &topic)
{
	DescriptionSource source;
	source.kind  = DescriptionSource::Kind::kTopic;
	source.topic = topic;
	return source;
}

struct ModelDeleter
{
	void operator()(mjModel *m) const { mj_deleteModel(m); }
};

class DescriptionSourceResolve : public ::testing::Test
{
protected:
	static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
	static void TearDownTestSuite() { rclcpp::shutdown(); }
	void SetUp() override { mujoco_nexus::ClearDescriptionTextInjectHandlersForTest(); }
	void TearDown() override { mujoco_nexus::ClearDescriptionTextInjectHandlersForTest(); }

	// Latched like a robot_description publisher: a late subscriber still gets the message.
	void PublishLatched(const std::string &topic, const std::string &text)
	{
		publisher_node_ =
		    std::make_shared<rclcpp::Node>("description_source_resolve_test_pub_" + std::to_string(counter_++));
		publisher_ =
		    publisher_node_->create_publisher<std_msgs::msg::String>(topic, rclcpp::QoS(1).transient_local().reliable());
		std_msgs::msg::String msg;
		msg.data = text;
		publisher_->publish(msg);
	}

	std::shared_ptr<rclcpp::Node> publisher_node_;
	rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
	static inline int counter_ = 0;
};

} // namespace

TEST_F(DescriptionSourceResolve, FileReadsContents)
{
	const std::string path = Resource("two_link_robot.urdf");
	EXPECT_EQ(ResolveDescriptionSourceToText(FileSource(path)), ReadAll(path));
}

TEST_F(DescriptionSourceResolve, MissingFileThrows)
{
	EXPECT_THROW(ResolveDescriptionSourceToText(FileSource(Resource("does_not_exist.urdf"))), std::runtime_error);
}

TEST_F(DescriptionSourceResolve, TopicReceivesLatchedString)
{
	PublishLatched("/description_source_resolve_test/latched", "<robot name=\"from_topic\"/>");
	EXPECT_EQ(ResolveDescriptionSourceToText(TopicSource("/description_source_resolve_test/latched")),
	          "<robot name=\"from_topic\"/>");
}

TEST_F(DescriptionSourceResolve, TopicTimeoutThrows)
{
	const auto start = std::chrono::steady_clock::now();
	try {
		ResolveDescriptionSourceToText(TopicSource("/description_source_resolve_test/nobody_publishes"));
		FAIL() << "expected a timeout";
	} catch (const std::runtime_error &e) {
		EXPECT_NE(std::string(e.what()).find("/description_source_resolve_test/nobody_publishes"), std::string::npos);
	}
	const auto waited = std::chrono::steady_clock::now() - start;
	EXPECT_GE(waited, std::chrono::seconds(4)) << "must wait for the publisher before giving up";
	EXPECT_LT(waited, std::chrono::seconds(10));
}

TEST_F(DescriptionSourceResolve, MixedFileUrdfTopicSrdfConvertSucceeds)
{
	const std::string srdf = ReadAll(Resource("two_link_robot.srdf"));
	PublishLatched("/description_source_resolve_test/srdf", srdf);

	std::string srdf_seen;
	mujoco_nexus::RegisterSrdfInjectHandler([&srdf_seen](std::string text) {
		srdf_seen = text;
		return text;
	});

	ResolvedDescriptionTexts texts;
	texts.urdf_text = ResolveDescriptionSourceToText(FileSource(Resource("two_link_robot.urdf")));
	texts.srdf_text = ResolveDescriptionSourceToText(TopicSource("/description_source_resolve_test/srdf"));
	texts.base_dir  = TEST_RESOURCES_DIR;

	DescriptionBundle options;
	options.base_mode      = mujoco_nexus::BaseMode::kFixed;
	const InitialLoad load = ConvertResolvedDescription("", texts, options);
	std::unique_ptr<mjModel, ModelDeleter> model(mj_loadModel(load.model_file.c_str(), nullptr));
	std::remove(load.temp_file.c_str());

	EXPECT_EQ(srdf_seen, srdf) << "inject must see the SRDF text delivered over the topic";
	ASSERT_NE(model, nullptr);
	EXPECT_GE(mj_name2id(model.get(), mjOBJ_JOINT, "joint_1"), 0);
}
