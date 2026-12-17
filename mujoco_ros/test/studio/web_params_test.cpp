// Checks how the server parameters turn into WebViewerOptions: through the real ROS parameter reader of the flavor
// being built. Parameter values here are test input; nothing is asserted against the shipped defaults except that
// the listener is off, that enabling it alone listens on loopback only, and that Web Active is allowed unless opted
// out.

#include "web_viewer_params.hpp"

#include <mujoco_nexus/studio/viewer_registry.hpp>

#include <gtest/gtest.h>

#include <arpa/inet.h>
#include <unistd.h>

#include <cstdint>
#include <initializer_list>
#include <string>
#include <utility>
#include <variant>

#if MJR_ROS_VERSION == ROS_1
#include <ros/ros.h>
#else
#include <rclcpp/rclcpp.hpp>
#endif

namespace {

using mujoco_nexus::studio::web::WebViewerOptions;
using Value = std::variant<bool, int, double, std::string>;
#if MJR_ROS_VERSION == ROS_1
using WrongTypeError = std::runtime_error;
#else
using WrongTypeError = rclcpp::exceptions::InvalidParameterTypeException;
#endif
using Param = std::pair<std::string, Value>; // key below `web_viewer`

class WebParams : public ::testing::Test
{
public:
#if MJR_ROS_VERSION == ROS_1
	static void SetUpTestSuite()
	{
		char executable[] = "web_params_test";
		char *argv[]      = { executable, nullptr };
		int argc          = 1;
		::ros::init(argc, argv, executable, ::ros::init_options::NoSigintHandler);
	}
	static void TearDownTestSuite() { ::ros::shutdown(); }
	void TearDown() override { ::ros::NodeHandle("~").deleteParam("web_viewer"); }

	static ::ros::NodeHandle Configure(std::initializer_list<Param> params)
	{
		::ros::NodeHandle nh("~");
		// Parameters outlive a call, so each read starts from a clean server.
		nh.deleteParam("web_viewer");
		for (const auto &[key, value] : params) {
			std::visit([&](const auto &v) { nh.setParam("web_viewer/" + key, v); }, value);
		}
		return nh;
	}
	static WebViewerOptions Read(std::initializer_list<Param> params)
	{
		return mujoco_nexus::ros::studio::ReadWebViewerOptions(Configure(params));
	}
	static bool ReadAllowActive(std::initializer_list<Param> params)
	{
		return mujoco_nexus::ros::studio::ReadAllowWebActive(Configure(params));
	}
	static mujoco_nexus::studio::StudioServerOptions ReadServerOptions(std::initializer_list<Param> params)
	{
		return mujoco_nexus::ros::studio::ReadStudioServerOptions(Configure(params), "");
	}
	static mujoco_nexus::studio::StudioServerOptions ReadTopLevelServerOptions(std::initializer_list<Param> params)
	{
		::ros::NodeHandle nh("~");
		nh.deleteParam("num_mj_threads");
		for (const auto &[key, value] : params) {
			std::visit([&](const auto &v) { nh.setParam(key, v); }, value);
		}
		return mujoco_nexus::ros::studio::ReadStudioServerOptions(nh, "");
	}
#else
	static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
	static void TearDownTestSuite() { rclcpp::shutdown(); }

	static rclcpp::Node::SharedPtr Configure(std::initializer_list<Param> params)
	{
		rclcpp::NodeOptions node_options;
		node_options.automatically_declare_parameters_from_overrides(true);
		for (const auto &[key, value] : params) {
			std::visit([&](const auto &v) { node_options.append_parameter_override("web_viewer." + key, v); }, value);
		}
		return std::make_shared<rclcpp::Node>("web_params_test", node_options);
	}
	static WebViewerOptions Read(std::initializer_list<Param> params)
	{
		return mujoco_nexus::ros::studio::ReadWebViewerOptions(*Configure(params));
	}
	static bool ReadAllowActive(std::initializer_list<Param> params)
	{
		return mujoco_nexus::ros::studio::ReadAllowWebActive(*Configure(params));
	}
	static mujoco_nexus::studio::StudioServerOptions ReadServerOptions(std::initializer_list<Param> params)
	{
		return mujoco_nexus::ros::studio::ReadStudioServerOptions(*Configure(params), "");
	}
	static mujoco_nexus::studio::StudioServerOptions ReadTopLevelServerOptions(std::initializer_list<Param> params)
	{
		rclcpp::NodeOptions node_options;
		node_options.automatically_declare_parameters_from_overrides(true);
		for (const auto &[key, value] : params) {
			std::visit([&](const auto &v) { node_options.append_parameter_override(key, v); }, value);
		}
		return mujoco_nexus::ros::studio::ReadStudioServerOptions(
		    *std::make_shared<rclcpp::Node>("web_params_toplevel", node_options), "");
	}
#endif
};

bool IsLoopbackV4(const std::string &address)
{
	in_addr addr{};
	return inet_pton(AF_INET, address.c_str(), &addr) == 1 && (ntohl(addr.s_addr) >> 24) == 127;
}

} // namespace

TEST_F(WebParams, DefaultsLeaveListenerDisabled)
{
	EXPECT_FALSE(Read({}).enable);
}

TEST_F(WebParams, UnsetKeysKeepTheOptionDefaults)
{
	const WebViewerOptions options  = Read({});
	const WebViewerOptions defaults = {};
	EXPECT_EQ(options.port, defaults.port);
	EXPECT_EQ(options.bind_address, defaults.bind_address);
	EXPECT_EQ(options.dist_dir, defaults.dist_dir);
	EXPECT_EQ(options.assets_dir, defaults.assets_dir);
}

TEST_F(WebParams, EnableWithoutOthersUsesLoopback)
{
	const WebViewerOptions options = Read({ { "enable", true } });
	EXPECT_TRUE(options.enable);
	EXPECT_TRUE(IsLoopbackV4(options.bind_address)) << options.bind_address;
}

TEST_F(WebParams, ExplicitValuesReachOptions)
{
	const WebViewerOptions options =
	    Read({ { "enable", true }, { "bind_address", std::string("192.0.2.7") }, { "port", 4321 } });
	EXPECT_TRUE(options.enable);
	EXPECT_EQ(options.bind_address, "192.0.2.7");
	EXPECT_EQ(options.port, 4321);
}

TEST_F(WebParams, DirOverridesReachOptions)
{
	const WebViewerOptions options =
	    Read({ { "dist_dir", std::string("/test/client") }, { "assets_dir", std::string("/test/assets") } });
	EXPECT_EQ(options.dist_dir, "/test/client");
	EXPECT_EQ(options.assets_dir, "/test/assets");
}

TEST_F(WebParams, PortBoundsAreAccepted)
{
	EXPECT_EQ(Read({ { "port", 0 } }).port, 0);
	EXPECT_EQ(Read({ { "port", 65535 } }).port, 65535);
}

TEST_F(WebParams, WrongTypeThrows)
{
	EXPECT_THROW(Read({ { "enable", std::string("yes") } }), WrongTypeError);
	EXPECT_THROW(Read({ { "bind_address", 1 } }), WrongTypeError);
	EXPECT_THROW(Read({ { "port", std::string("8080") } }), WrongTypeError);
	EXPECT_THROW(Read({ { "port", 8080.5 } }), WrongTypeError);
	EXPECT_THROW(Read({ { "dist_dir", true } }), WrongTypeError);
	EXPECT_THROW(Read({ { "assets_dir", 3 } }), WrongTypeError);
}

TEST_F(WebParams, PortOutOfRangeThrows)
{
	EXPECT_THROW(Read({ { "port", -1 } }), std::runtime_error);
	EXPECT_THROW(Read({ { "port", 65536 } }), std::runtime_error);
}

// The opt-out key feeds ViewerRegistry: a Web viewer holds Active unless the key is false.
TEST_F(WebParams, AllowWebActiveDefaultsOn)
{
	using namespace mujoco_nexus::studio;
	ViewerRegistry registry(ReadAllowActive({}));
	EXPECT_EQ(registry.Register(1, ViewerKind::Web), ViewerRole::Active);
}

TEST_F(WebParams, AllowWebActiveOptOutKeepsWebPassive)
{
	using namespace mujoco_nexus::studio;
	ViewerRegistry registry(ReadAllowActive({ { "allow_active", false } }));
	EXPECT_EQ(registry.Register(1, ViewerKind::Web), ViewerRole::Passive);
	EXPECT_FALSE(registry.TryTakeControl(1));
}

// The whole production path: parameters -> server params -> StudioServerOptions, which the host hands to the adapter's
// ViewerRegistry. A dropped assignment would leave Web Active allowed, so the opt-out is pinned end to end.
TEST_F(WebParams, ServerOptionsAllowWebActiveByDefault)
{
	EXPECT_TRUE(ReadServerOptions({}).allow_web_active);
}

TEST_F(WebParams, ServerOptionsOptOutKeepsWebPassive)
{
	const auto options = ReadServerOptions({ { "enable", true }, { "allow_active", false } });
	EXPECT_FALSE(options.allow_web_active);
	ASSERT_TRUE(options.web_viewer.has_value());
	EXPECT_TRUE(options.web_viewer->enable);
	mujoco_nexus::studio::ViewerRegistry registry(options.allow_web_active);
	EXPECT_EQ(registry.Register(1, mujoco_nexus::studio::ViewerKind::Web), mujoco_nexus::studio::ViewerRole::Passive);
}

TEST_F(WebParams, ServerOptionsForwardNumMjThreads)
{
	const auto options = ReadTopLevelServerOptions({ { "num_mj_threads", 4 } });
	ASSERT_TRUE(options.num_mj_threads.has_value());
	EXPECT_EQ(*options.num_mj_threads, 4);
}

TEST_F(WebParams, ServerOptionsDefaultNumMjThreads)
{
	const auto options = ReadTopLevelServerOptions({});
	ASSERT_TRUE(options.num_mj_threads.has_value());
	EXPECT_EQ(*options.num_mj_threads, 1);
}

TEST_F(WebParams, AllowWebActiveWrongTypeThrows)
{
	EXPECT_THROW(ReadAllowActive({ { "allow_active", std::string("no") } }), WrongTypeError);
}

std::string LocalHostname()
{
	char name[256] = {};
	EXPECT_EQ(gethostname(name, sizeof(name) - 1), 0);
	return name;
}

TEST(WebViewerUrl, UrlUsesLoopbackAsGiven)
{
	EXPECT_EQ(mujoco_nexus::ros::studio::WebViewerUrl("127.0.0.1", 8080), "http://127.0.0.1:8080/");
	EXPECT_EQ(mujoco_nexus::ros::studio::WebViewerUrl("192.0.2.7", 4321), "http://192.0.2.7:4321/");
}

TEST(WebViewerUrl, UrlBracketsIpv6)
{
	EXPECT_EQ(mujoco_nexus::ros::studio::WebViewerUrl("::1", 8080), "http://[::1]:8080/");
}

TEST(WebViewerUrl, UrlReplacesWildcardWithHostname)
{
	const std::string host = LocalHostname();
	EXPECT_EQ(mujoco_nexus::ros::studio::WebViewerUrl("0.0.0.0", 8080), "http://" + host + ":8080/");
	EXPECT_EQ(mujoco_nexus::ros::studio::WebViewerUrl("::", 9000), "http://" + host + ":9000/");
}
