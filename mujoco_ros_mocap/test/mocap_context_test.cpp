#include <gtest/gtest.h>

#include <mujoco/mujoco.h>

#include <mujoco_nexus/middleware/middleware_core.hpp>
#include <mujoco_nexus/ros/ros_version.hpp>
#include <mujoco_nexus/ros/sensor_hub.hpp>
#include <mujoco_ros_mocap/mocap_plugin.hpp>

#if MJR_ROS_VERSION == ROS_1
#include <mujoco_nexus/ros/ros_one/middleware_ports.hpp>
#include <mujoco_nexus/ros/ros_one/server_context.hpp>
#include <ros/ros.h>
#else
#include <mujoco_nexus/ros/ros_two/middleware_ports.hpp>
#include <mujoco_nexus/ros/ros_two/server_context.hpp>
#include <rclcpp/rclcpp.hpp>
#endif

#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>

namespace mujoco_nexus::ros {
class MujocoEnv;
} // namespace mujoco_nexus::ros

namespace {

template <typename T, typename = void>
struct IsComplete : std::false_type
{};
template <typename T>
struct IsComplete<T, std::void_t<decltype(sizeof(T))>> : std::true_type
{};
// The plugin header and its server context must not pull in MujocoEnv.
static_assert(!IsComplete<mujoco_nexus::ros::MujocoEnv>::value, "the plugin ABI must not expose MujocoEnv");

constexpr char kMocapModel[] = R"(<mujoco>
  <worldbody>
    <body name="target" mocap="true"><geom type="box" size="0.1 0.1 0.1"/></body>
  </worldbody>
</mujoco>)";

class NullTimePublisher final : public mujoco_nexus::middleware::ITimePublisher
{
public:
	void PublishSimTime(mjtNum /*sim_time*/) override {}
};

struct ModelAndData
{
	ModelAndData()
	{
		mjVFS vfs;
		mj_defaultVFS(&vfs);
		mj_addBufferVFS(&vfs, "mocap.xml", kMocapModel, std::strlen(kMocapModel));
		char error[1024] = {};
		model            = mj_loadXML("mocap.xml", &vfs, error, sizeof(error));
		mj_deleteVFS(&vfs);
		if (model == nullptr) {
			throw std::runtime_error(error);
		}
		data = mj_makeData(model);
	}
	~ModelAndData()
	{
		mj_deleteData(data);
		mj_deleteModel(model);
	}
	ModelAndData(const ModelAndData &)            = delete;
	ModelAndData &operator=(const ModelAndData &) = delete;

	mjModel *model = nullptr;
	mjData *data   = nullptr;
};

mujoco_nexus::ros::mocap::MocapState TargetAt(double x, double y, double z)
{
	mujoco_nexus::ros::mocap::MocapState state;
	state.name.push_back("target");
	decltype(state.pose)::value_type pose;
	pose.header.frame_id    = "world";
	pose.pose.position.x    = x;
	pose.pose.position.y    = y;
	pose.pose.position.z    = z;
	pose.pose.orientation.w = 1.0;
	state.pose.push_back(pose);
	return state;
}

} // namespace

#if MJR_ROS_VERSION == ROS_2
class RosEnvironment final : public ::testing::Environment
{
public:
	void SetUp() override { rclcpp::init(0, nullptr); }
	void TearDown() override { rclcpp::shutdown(); }
};
testing::Environment *const ros_environment = testing::AddGlobalTestEnvironment(new RosEnvironment);
#endif

TEST(MocapPluginWithServerContext, ControlWritesMocapPose)
{
	ModelAndData sim;
	NullTimePublisher time_publisher;
	mujoco_nexus::ros::SensorHub sensors;

#if MJR_ROS_VERSION == ROS_1
	::ros::NodeHandle node_handle("~");
	mujoco_nexus::ros::ros_one::RosConfigSource config(node_handle);
	mujoco_nexus::middleware::MiddlewareCore core(config, time_publisher);
	mujoco_nexus::ros::ros_one::RosServerContext context(node_handle, core, sensors, nullptr);

	XmlRpc::XmlRpcValue plugin_config;
	plugin_config["type"] = "mujoco_nexus_ros_mocap/MocapPlugin";
	mujoco_nexus::ros::mocap::MocapPlugin plugin;
	plugin.Init(plugin_config, node_handle.getNamespace(), context);
#else
	auto node     = std::make_shared<rclcpp::Node>("mujoco_server", "/sim");
	auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
	mujoco_nexus::ros::ros_two::RosConfigSource config(*node);
	mujoco_nexus::middleware::MiddlewareCore core(config, time_publisher);
	mujoco_nexus::ros::ros_two::RosServerContext context(*node, executor, core, sensors, nullptr);

	mujoco_nexus::ros::mocap::MocapPlugin plugin;
	plugin.Init("mocap", context, "mujoco_nexus_ros_mocap/MocapPlugin");
	EXPECT_EQ(std::string(plugin.get_node()->get_namespace()), "/mujoco_server")
	    << "plugin nodes ignore the server's namespace";
#endif

	ASSERT_TRUE(plugin.SafeLoad(sim.model, sim.data));
	ASSERT_TRUE(plugin.SetLastMocapState(TargetAt(0.5, -0.25, 1.5)));

	plugin.WrappedControlCallback(sim.model, sim.data);

	const int mocap_id = sim.model->body_mocapid[mj_name2id(sim.model, mjOBJ_BODY, "target")];
	ASSERT_GE(mocap_id, 0);
	EXPECT_DOUBLE_EQ(sim.data->mocap_pos[3 * mocap_id + 0], 0.5);
	EXPECT_DOUBLE_EQ(sim.data->mocap_pos[3 * mocap_id + 1], -0.25);
	EXPECT_DOUBLE_EQ(sim.data->mocap_pos[3 * mocap_id + 2], 1.5);
	EXPECT_DOUBLE_EQ(sim.data->mocap_quat[4 * mocap_id + 0], 1.0);
}

#if MJR_ROS_VERSION == ROS_1
int main(int argc, char **argv)
{
	testing::InitGoogleTest(&argc, argv);
	::ros::init(argc, argv, "mujoco_server");
	return RUN_ALL_TESTS();
}
#endif
