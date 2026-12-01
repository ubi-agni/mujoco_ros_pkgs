// Checks how the server parameters turn into WebViewerOptions: through the real ROS parameter reader of the flavor
// being built. Parameter values here are test input; nothing is asserted against the shipped defaults except that
// the listener is off, and that enabling it alone listens on loopback only.

#include "web_viewer_params.hpp"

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

using mujoco_ros::studio::web::WebViewerOptions;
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
		ros::init(argc, argv, executable, ros::init_options::NoSigintHandler);
	}
	static void TearDownTestSuite() { ros::shutdown(); }
	void TearDown() override { ros::NodeHandle("~").deleteParam("web_viewer"); }

	static WebViewerOptions Read(std::initializer_list<Param> params)
	{
		ros::NodeHandle nh("~");
		// Parameters outlive a call, so each read starts from a clean server.
		nh.deleteParam("web_viewer");
		for (const auto &[key, value] : params) {
			std::visit([&](const auto &v) { nh.setParam("web_viewer/" + key, v); }, value);
		}
		return mujoco_ros::studio::ReadWebViewerOptions(nh);
	}
#else
	static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
	static void TearDownTestSuite() { rclcpp::shutdown(); }

	static WebViewerOptions Read(std::initializer_list<Param> params)
	{
		rclcpp::NodeOptions node_options;
		node_options.automatically_declare_parameters_from_overrides(true);
		for (const auto &[key, value] : params) {
			std::visit([&](const auto &v) { node_options.append_parameter_override("web_viewer." + key, v); }, value);
		}
		rclcpp::Node node("web_params_test", node_options);
		return mujoco_ros::studio::ReadWebViewerOptions(node);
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

std::string LocalHostname()
{
	char name[256] = {};
	EXPECT_EQ(gethostname(name, sizeof(name) - 1), 0);
	return name;
}

TEST(WebViewerUrl, UrlUsesLoopbackAsGiven)
{
	EXPECT_EQ(mujoco_ros::studio::WebViewerUrl("127.0.0.1", 8080), "http://127.0.0.1:8080/");
	EXPECT_EQ(mujoco_ros::studio::WebViewerUrl("192.0.2.7", 4321), "http://192.0.2.7:4321/");
}

TEST(WebViewerUrl, UrlBracketsIpv6)
{
	EXPECT_EQ(mujoco_ros::studio::WebViewerUrl("::1", 8080), "http://[::1]:8080/");
}

TEST(WebViewerUrl, UrlReplacesWildcardWithHostname)
{
	const std::string host = LocalHostname();
	EXPECT_EQ(mujoco_ros::studio::WebViewerUrl("0.0.0.0", 8080), "http://" + host + ":8080/");
	EXPECT_EQ(mujoco_ros::studio::WebViewerUrl("::", 9000), "http://" + host + ":9000/");
}
