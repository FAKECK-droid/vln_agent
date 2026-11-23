#include "test_helpers.hpp"
#include "vln_agent/utils/base64.hpp"
#include "vln_agent/srv/tool_call.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <mutex>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <nav2_msgs/action/back_up.hpp>
#include <nav2_msgs/action/drive_on_heading.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav2_msgs/action/spin.hpp>
#include <nav2_msgs/action/navigate_through_poses.hpp>
#include <nav2_msgs/srv/get_costmap.hpp>
#include <opencv2/imgcodecs.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

namespace vln_agent::test
{

/** @brief 回环专用 ROS 固件，不启动导航栈或底盘，不发布运动话题。 */
class RosToolsTest : public ::testing::Test
{
protected:
  using Action = nav2_msgs::action::NavigateToPose;
  using ServerGoal = rclcpp_action::ServerGoalHandle<Action>;
  using ThroughAction = nav2_msgs::action::NavigateThroughPoses;
  using ThroughGoal = rclcpp_action::ServerGoalHandle<ThroughAction>;

  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    client_node = std::make_shared<rclcpp::Node>("vln_agent_test_client");
    server_node = std::make_shared<rclcpp::Node>("vln_agent_test_server");
    executor.add_node(client_node);
    executor.add_node(server_node);
    spinner = std::thread([this] {executor.spin();});
    share = ament_index_cpp::get_package_share_directory("vln_agent");
    action_name = "/vln_agent_tests/navigation_" + std::to_string(getpid());
    local_costmap_name = "/vln_agent_tests/local_" + std::to_string(getpid());
    global_costmap_name = "/vln_agent_tests/global_" + std::to_string(getpid());
  }

  void TearDown() override
  {
    executor.cancel();
    spinner.join();
  }

  void createServer()
  {
    server = rclcpp_action::create_server<Action>(
      server_node, action_name,
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const Action::Goal> goal) {
        return goal->pose.pose.position.x < 0 ?
               rclcpp_action::GoalResponse::REJECT : rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const std::shared_ptr<ServerGoal>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](std::shared_ptr<ServerGoal> goal) {
        std::lock_guard<std::mutex> lock(goals_mutex);
        goals.push_back(std::move(goal));
      });
    readiness_client = rclcpp_action::create_client<Action>(client_node, action_name);
    ASSERT_TRUE(readiness_client->wait_for_action_server(3s));
  }

  std::shared_ptr<ServerGoal> goal(std::size_t index)
  {
    if (!eventually([&] {
        std::lock_guard<std::mutex> lock(goals_mutex);
        return goals.size() > index;
      }))
    {
      throw std::runtime_error("假导航服务没有收到目标");
    }
    std::lock_guard<std::mutex> lock(goals_mutex);
    return goals.at(index);
  }

  void createThroughServer()
  {
    through_server = rclcpp_action::create_server<ThroughAction>(
      server_node, action_name + "_through",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const ThroughAction::Goal>) {
        return reject_through_goal ? rclcpp_action::GoalResponse::REJECT :
               rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](std::shared_ptr<ThroughGoal>) {return rclcpp_action::CancelResponse::ACCEPT;},
      [this](std::shared_ptr<ThroughGoal> goal) {
        std::lock_guard<std::mutex> lock(goals_mutex);
        through_goals.push_back(std::move(goal));
      });
    through_readiness = rclcpp_action::create_client<ThroughAction>(client_node, action_name + "_through");
    ASSERT_TRUE(through_readiness->wait_for_action_server(3s));
  }

  std::shared_ptr<ThroughGoal> throughGoal(std::size_t index)
  {
    if (!eventually([&] {
        std::lock_guard<std::mutex> lock(goals_mutex);
        return through_goals.size() > index;
      })) {throw std::runtime_error("假多点导航服务没有收到目标");}
    std::lock_guard<std::mutex> lock(goals_mutex);
    return through_goals.at(index);
  }

  template<typename Motion>
  auto holdMotion(const std::string & name,
    std::promise<std::shared_ptr<rclcpp_action::ServerGoalHandle<Motion>>> & accepted)
  {
    using Goal = rclcpp_action::ServerGoalHandle<Motion>;
    auto server = rclcpp_action::create_server<Motion>(server_node, name,
      [](const rclcpp_action::GoalUUID &, std::shared_ptr<const typename Motion::Goal>) {
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      }, [](const std::shared_ptr<Goal> &) {return rclcpp_action::CancelResponse::ACCEPT;},
      [&accepted](std::shared_ptr<Goal> goal) {accepted.set_value(std::move(goal));});
    const auto client = rclcpp_action::create_client<Motion>(client_node, name);
    EXPECT_TRUE(client->wait_for_action_server(3s));
    return server;
  }

  Json navigationGroup()
  {
    Json functions = Json::array({
      {{"name", "start_navigation"}, {"plugin", "vln_agent/StartNavigation"}, {"blocking", true}},
      {{"name", "get_navigation_feedback"}, {"plugin", "vln_agent/GetNavigationFeedback"}, {"blocking", false}},
      {{"name", "cancel_navigation"}, {"plugin", "vln_agent/CancelNavigation"}, {"blocking", true}}});
    return {{"id", "navigation"},
      {"definition", share + "/plugins/tools/navigation/tool.json"},
      {"settings", {{"action_name", action_name}}},
      {"functions", functions}};
  }

  Json stateGroup()
  {
    auto group = navigationGroup();
    group["functions"].push_back({{"name", "get_robot_state"},
        {"plugin", "vln_agent/GetRobotState"}, {"blocking", false}});
    return group;
  }

  Json state(ToolManager & manager)
  {
    return payload(invoke(manager, "get_robot_state", Json::object()));
  }

  Json surroundingsGroup(std::size_t capacity = 2)
  {
    auto group = navigationGroup();
    group["settings"]["local_costmap_service"] = local_costmap_name;
    group["settings"]["global_costmap_service"] = global_costmap_name;
    group["settings"]["max_environments"] = capacity;
    group["settings"]["costmap_timeout_sec"] = 0.1;
    group["functions"].push_back({{"name", "get_surroundings"},
        {"plugin", "vln_agent/GetSurroundings"}, {"blocking", false}});
    group["functions"].push_back({{"name", "navigate_to_pixel_start_navigation"},
        {"plugin", "vln_agent/NavigateToPixelStartNavigation"}, {"blocking", true}});
    return group;
  }

  Json throughPixelsGroup(std::size_t limit = 2)
  {
    auto group = surroundingsGroup();
    group["settings"]["navigate_through_poses_action_name"] = action_name + "_through";
    group["settings"]["max_pixel_goals"] = limit;
    group["functions"].push_back({{"name", "navigate_through_pixels_start_navigation"},
        {"plugin", "vln_agent/NavigateThroughPixelsStartNavigation"}, {"blocking", true}});
    return group;
  }

  static Json throughPixelsArguments(const Json & environment)
  {
    const auto & metadata = environment.at("images").at(0).at("metadata");
    const auto & rect = metadata.at("map_rect");
    const auto cx = rect.at("x").get<double>() + (rect.at("width").get<double>() - 1) / 2;
    const auto cy = rect.at("y").get<double>() + (rect.at("height").get<double>() - 1) / 2;
    const auto meter = 1 / metadata.at("meters_per_pixel").get<double>();
    return {{"environment_id", environment.at("data").at("environment_id")},
      {"pixels", Json::array({
          {{"pixel_x", cx}, {"pixel_y", cy - meter}, {"yaw", 0.0}},
          {{"pixel_x", cx - 2 * meter}, {"pixel_y", cy - meter}, {"yaw", -M_PI / 2}}})}};
  }

  Json throughPixels(ToolManager & manager, const Json & arguments)
  {
    return payload(invoke(manager, "navigate_through_pixels_start_navigation", arguments));
  }

  Json throughFeedback(ToolManager & manager, const Json & id)
  {
    return payload(invoke(manager, "get_navigation_feedback", {{"task_id", id}}));
  }

  void createCostmapServers(double yaw_in_odom = 0)
  {
    using Service = nav2_msgs::srv::GetCostmap;
    const auto callback = [this](bool local, std::shared_ptr<Service::Response> reply) {
        ++(local ? local_reads : global_reads);
        if (empty_costmap.load()) {return;}
        auto & map = reply->map;
        map.header.frame_id = local ? "odom" : "map";
        map.metadata.resolution = 0.1;
        map.metadata.size_x = map.metadata.size_y = 200;
        map.metadata.origin.position.x = local ? -5 : 0;
        map.metadata.origin.position.y = local ? -5 : -10;
        map.metadata.origin.orientation.w = 1;
        map.data.assign(200 * 200, 0);
      };
    local_costmap = server_node->create_service<Service>(local_costmap_name,
      [callback](std::shared_ptr<Service::Request>, std::shared_ptr<Service::Response> reply) {
        callback(true, reply);
      });
    global_costmap = server_node->create_service<Service>(global_costmap_name,
      [callback](std::shared_ptr<Service::Request>, std::shared_ptr<Service::Response> reply) {
        callback(false, reply);
      });
    static_tf = std::make_shared<tf2_ros::StaticTransformBroadcaster>(server_node);
    geometry_msgs::msg::TransformStamped map_odom, odom_base;
    map_odom.header.frame_id = "map"; map_odom.child_frame_id = "odom";
    map_odom.transform.translation.x = 10; map_odom.transform.translation.y = -3;
    map_odom.transform.rotation.z = std::sin(M_PI / 4);
    map_odom.transform.rotation.w = std::cos(M_PI / 4);
    odom_base.header.frame_id = "odom"; odom_base.child_frame_id = "base_link";
    odom_base.transform.translation.x = 1; odom_base.transform.translation.y = 2;
    odom_base.transform.rotation.z = std::sin(yaw_in_odom / 2);
    odom_base.transform.rotation.w = std::cos(yaw_in_odom / 2);
    static_tf->sendTransform(std::vector<geometry_msgs::msg::TransformStamped>{map_odom, odom_base});
  }

  Json surroundings(ToolManager & manager, const std::string & source = "local")
  {
    Json result;
    if (!eventually([&] {
        result = payload(invoke(manager, "get_surroundings", {{"costmap", source}, {"range_m", 10}}));
        return result.value("ok", false);
      }))
    {
      throw std::runtime_error("环境图未就绪: " + result.dump());
    }
    return result;
  }

  ToolCallHandle invoke(ToolManager & manager, const std::string & name, const Json & arguments)
  {
    return manager.submit(response(Json::array({
          call(name, "call_" + std::to_string(++next_call), arguments)}))).at(0);
  }

  Json start(ToolManager & manager, double x = 1.0)
  {
    return payload(invoke(manager, "start_navigation",
        {{"frame_id", "map"}, {"poses", Json::array({{{"x", x}, {"y", 2.0}, {"yaw", 0.5}}})}}));
  }

  Json feedback(ToolManager & manager, const Json & id)
  {
    return payload(invoke(manager, "get_navigation_feedback", {{"task_id", id}}));
  }

  Json trailGroup(std::size_t max_points = 4)
  {
    auto group = surroundingsGroup();
    group["settings"]["base_frame"] = "trail_base";
    group["settings"]["trail"] = {{"sample_interval_sec", 0.02},
      {"min_distance_m", 0.2}, {"max_points", max_points}};
    group["functions"].push_back({{"name", "get_robot_state"},
        {"plugin", "vln_agent/GetRobotState"}, {"blocking", false}});
    return group;
  }

  void createTrailSource()
  {
    createCostmapServers();
    trail_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(server_node);
    trail_source_timer = server_node->create_wall_timer(10ms, [this] {
        if (!trail_publishing) {return;}
        geometry_msgs::msg::TransformStamped transform;
        transform.header.frame_id = "map"; transform.child_frame_id = "trail_base";
        transform.header.stamp = server_node->now();
        transform.transform.translation.x = trail_x;
        transform.transform.translation.y = trail_y;
        transform.transform.rotation.z = std::sin(trail_yaw.load() / 2);
        transform.transform.rotation.w = std::cos(trail_yaw.load() / 2);
        trail_broadcaster->sendTransform(transform);
      });
  }

  bool visitTrail(ToolManager & manager, double x, double y, double yaw = 0)
  {
    trail_x = x; trail_y = y; trail_yaw = yaw;
    const bool received = eventually([&] {
        const auto current = state(manager);
        return current.contains("pose") &&
          std::abs(current.at("pose").at("x").get<double>() - x) < 1e-6 &&
          std::abs(current.at("pose").at("y").get<double>() - y) < 1e-6 &&
          std::abs(current.at("pose").at("yaw").get<double>() - yaw) < 1e-6;
      });
    // 保持同一位置经过多个采样周期；不请求地图，也不创建导航目标。
    std::this_thread::sleep_for(120ms);
    return received;
  }

  std::pair<Json, cv::Mat> trailImage(ToolManager & manager, const std::string & source = "global")
  {
    const auto handle = invoke(manager, "get_surroundings", {{"costmap", source}, {"range_m", 10}});
    const auto result = payload(handle);
    const auto url = handle.result.get().at("output").at(1).at("image_url").get<std::string>();
    return {result, cv::imdecode(utils::decodeBase64(url.substr(url.find(',') + 1)), cv::IMREAD_COLOR)};
  }

  static cv::Vec3b trailColorAt(const std::pair<Json, cv::Mat> & screenshot, double x, double y)
  {
    const auto & pose = screenshot.first.at("pose");
    const auto & metadata = screenshot.first.at("images").at(0).at("metadata");
    const auto & rect = metadata.at("map_rect");
    const double scale = metadata.at("meters_per_pixel");
    const double px = rect.at("x").get<double>() + (rect.at("width").get<double>() - 1) / 2 +
      (x - pose.at("x").get<double>()) / scale;
    const double py = rect.at("y").get<double>() + (rect.at("height").get<double>() - 1) / 2 -
      (y - pose.at("y").get<double>()) / scale;
    return screenshot.second.at<cv::Vec3b>(cvRound(py), cvRound(px));
  }

  ConfigFile config;
  rclcpp::Node::SharedPtr client_node;
  rclcpp::Node::SharedPtr server_node;
  rclcpp::executors::MultiThreadedExecutor executor{rclcpp::ExecutorOptions{}, 2};
  std::thread spinner;
  rclcpp_action::Server<Action>::SharedPtr server;
  rclcpp_action::Client<Action>::SharedPtr readiness_client;
  std::mutex goals_mutex;
  std::vector<std::shared_ptr<ServerGoal>> goals;
  rclcpp_action::Server<ThroughAction>::SharedPtr through_server;
  rclcpp_action::Client<ThroughAction>::SharedPtr through_readiness;
  std::vector<std::shared_ptr<ThroughGoal>> through_goals;
  std::atomic_bool reject_through_goal{false};
  std::string share;
  std::string action_name;
  std::string local_costmap_name, global_costmap_name;
  rclcpp::Service<nav2_msgs::srv::GetCostmap>::SharedPtr local_costmap, global_costmap;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf;
  std::atomic_int local_reads{0}, global_reads{0};
  std::atomic_bool empty_costmap{false};
  std::shared_ptr<tf2_ros::TransformBroadcaster> trail_broadcaster;
  rclcpp::TimerBase::SharedPtr trail_source_timer;
  std::atomic<double> trail_x{5}, trail_y{-2}, trail_yaw{0};
  std::atomic_bool trail_publishing{true};
  int next_call{0};
};

TEST_F(RosToolsTest, LoadsInstalledDefaultConfigurationAndAllPlugins)
{
  ToolManager manager(client_node);
  manager.load(share + "/config/agent.yaml");
  const auto tools = manager.getTools();
  const std::vector<std::string> names{
    "start_navigation", "get_navigation_feedback", "cancel_navigation",
    "get_robot_state", "get_surroundings", "navigate_to_pixel_start_navigation", "navigate_through_pixels_start_navigation",
    "navigate_to_objects", "navigate_to_objects_surround", "lookaround", "move_relatively", "lookat",
    "capture_pair", "capture_pair_sequence", "depth_project", "depth_project_surround"};
  ASSERT_EQ(tools.size(), names.size());
  for (std::size_t i = 0; i < names.size(); ++i) {EXPECT_EQ(tools.at(i).at("name"), names.at(i));}
  for (const auto & tool : tools) {
    EXPECT_TRUE(tool.at("async").get<bool>());
    EXPECT_TRUE(tool.at("strict").get<bool>());
    EXPECT_FALSE(tool.contains("plugin"));
    EXPECT_FALSE(tool.contains("blocking"));
  }
}

TEST_F(RosToolsTest, RelativeMotionUsesSignedActionsAndWaitsForTerminalResult)
{
  using Drive = nav2_msgs::action::DriveOnHeading;
  using BackUp = nav2_msgs::action::BackUp;
  using Spin = nav2_msgs::action::Spin;
  std::promise<std::shared_ptr<rclcpp_action::ServerGoalHandle<Drive>>> drive;
  std::promise<std::shared_ptr<rclcpp_action::ServerGoalHandle<BackUp>>> back;
  std::promise<std::shared_ptr<rclcpp_action::ServerGoalHandle<Spin>>> spin;
  auto forward = drive.get_future();
  auto reverse = back.get_future();
  auto turn = spin.get_future();
  const auto drive_server = holdMotion<Drive>(action_name + "_drive", drive);
  const auto back_server = holdMotion<BackUp>(action_name + "_backup", back);
  const auto spin_server = holdMotion<Spin>(action_name + "_spin", spin);
  createServer();

  auto group = stateGroup();
  group["settings"]["drive_on_heading_action_name"] = action_name + "_drive";
  group["settings"]["backup_action_name"] = action_name + "_backup";
  group["settings"]["spin_action_name"] = action_name + "_spin";
  group["functions"].push_back({{"name", "move_relatively"}, {"plugin", "vln_agent/MoveRelatively"},
      {"blocking", false}});
  ToolManager manager(client_node);
  manager.load(config.config(Json::array({group})));

  const auto forward_tool = invoke(manager, "move_relatively", {{"distance_m", 0.4}, {"yaw_deg", 0}});
  ASSERT_EQ(forward.wait_for(3s), std::future_status::ready);
  auto forward_goal = forward.get();
  EXPECT_DOUBLE_EQ(forward_goal->get_goal()->target.x, 0.4);
  EXPECT_EQ(forward_tool.result.wait_for(30ms), std::future_status::timeout);
  forward_goal->succeed(std::make_shared<Drive::Result>());
  EXPECT_EQ(payload(forward_tool).at("data").at("status"), "succeeded");

  const auto motion = invoke(manager, "move_relatively", {{"distance_m", -0.3}, {"yaw_deg", -90}});
  ASSERT_EQ(reverse.wait_for(3s), std::future_status::ready);
  auto reverse_goal = reverse.get();
  EXPECT_DOUBLE_EQ(reverse_goal->get_goal()->target.x, -0.3);
  EXPECT_EQ(turn.wait_for(30ms), std::future_status::timeout);
  const auto busy = payload(invoke(manager, "start_navigation",
      {{"frame_id", "map"}, {"poses", Json::array({{{"x", 3}, {"y", 4}, {"yaw", 0}}})}}));
  EXPECT_EQ(busy.at("code"), "NAVIGATION_BUSY");
  reverse_goal->succeed(std::make_shared<BackUp::Result>());

  ASSERT_EQ(turn.wait_for(3s), std::future_status::ready);
  auto spin_goal = turn.get();
  EXPECT_NEAR(spin_goal->get_goal()->target_yaw, -std::acos(-1.0) / 2, 1e-6);
  EXPECT_EQ(motion.result.wait_for(30ms), std::future_status::timeout);
  const auto task = state(manager).at("data").at("task");
  ASSERT_EQ(task.at("action"), "spin");
  const auto cancel = invoke(manager, "cancel_navigation", {{"task_id", task.at("task_id")}});
  ASSERT_TRUE(eventually([&] {return spin_goal->is_canceling();}));
  spin_goal->canceled(std::make_shared<Spin::Result>());
  EXPECT_EQ(payload(cancel).at("data").at("status"), "canceled");
  const auto result = payload(motion);
  EXPECT_EQ(result.at("code"), "MOTION_INTERRUPTED");
  EXPECT_EQ(result.at("data").at("status"), "canceled");
  EXPECT_EQ(result.at("data").at("translation_completed"), true);
  EXPECT_EQ(result.at("data").at("rotation_completed"), false);
}

/** @brief 回归跨库装载后的工厂注册，覆盖两种组顺序与复合插件独立选用。 */
TEST_F(RosToolsTest, ReloadsNavigationAndRgbdInBothOrdersIncludingObjectOnlyGroup)
{
  const Json rgbd{{"id", "rgbd"}, {"definition", share + "/plugins/tools/rgbd/tool.json"},
    {"settings", {{"service_name", "/vln_agent_tests/unused_images"}}},
    {"functions", Json::array({
        {{"name", "capture_pair"}, {"plugin", "vln_agent/CapturePair"}, {"blocking", false}},
        {{"name", "depth_project"}, {"plugin", "vln_agent/DepthProject"}, {"blocking", false}}})}};
  const Json object{{"name", "navigate_to_objects"}, {"plugin", "vln_agent/NavigateToObjects"},
    {"blocking", true}};
  for (const bool object_only : {false, true}) {
    auto navigation = navigationGroup();
    if (object_only) {navigation["functions"] = Json::array();}
    navigation["functions"].push_back(object);
    for (const bool rgbd_first : {false, true}) {
      for (int attempt = 0; attempt < 3; ++attempt) {
        ToolManager manager(client_node);
        manager.load(config.config(rgbd_first ? Json::array({rgbd, navigation}) :
          Json::array({navigation, rgbd})));
        EXPECT_EQ(manager.getTools().size(), object_only ? 3u : 6u);
        manager.shutdown();
      }
    }
  }
}

TEST_F(RosToolsTest, FailedInitializationStopsCallbackThreadsAndRollsBackPlugins)
{
  for (int attempt = 0; attempt < 3; ++attempt) {
    Json invalid_rgbd{{"id", "rgbd"},
      {"definition", share + "/plugins/tools/rgbd/tool.json"}, {"settings", Json::object()},
      {"functions", Json::array({{{"name", "capture_pair"},
          {"plugin", "vln_agent/CapturePair"}, {"blocking", false}}})}};
    ToolManager manager(client_node);
    EXPECT_THROW(manager.load(config.config(Json::array({navigationGroup(), invalid_rgbd}))),
      Json::exception);
    EXPECT_TRUE(manager.getTools().empty());
    manager.load(config.config(Json::array()));
    manager.shutdown();
  }
}

/** @brief 无相机资源、无 TF 时仍可查询任务；静态 TF 不伪造采样时效。 */
TEST_F(RosToolsTest, RobotStateLoadsAloneAndKeepsStateWhenTfIsMissing)
{
  auto group = stateGroup();
  group["functions"] = Json::array({group.at("functions").back()});
  ToolManager manager(client_node);
  manager.load(config.config(Json::array({group})));
  const auto missing = state(manager);
  ASSERT_TRUE(missing.at("ok")) << missing;
  EXPECT_EQ(missing.at("data").at("motion"), "idle");
  EXPECT_TRUE(missing.at("data").at("task").is_null());
  EXPECT_TRUE(missing.at("data").at("camera").is_null());
  EXPECT_FALSE(missing.at("data").at("tf").at("available"));
  EXPECT_FALSE(missing.contains("pose"));

  createCostmapServers();
  Json located;
  ASSERT_TRUE(eventually([&] {located = state(manager); return located.contains("pose");}));
  EXPECT_EQ(located.at("pose").at("frame_id"), "map");
  EXPECT_NEAR(located.at("pose").at("x").get<double>(), 8, 1e-9);
  EXPECT_NEAR(located.at("pose").at("y").get<double>(), -2, 1e-9);
  EXPECT_NEAR(located.at("pose").at("yaw").get<double>(), M_PI / 2, 1e-9);
  EXPECT_TRUE(located.at("data").at("tf").at("available"));
  EXPECT_TRUE(located.at("data").at("tf").at("age_sec").is_null());
  EXPECT_FALSE(located.at("pose").contains("time_stamp"));
  EXPECT_EQ(local_reads.load() + global_reads.load(), 0);
  EXPECT_TRUE(goals.empty());
}

/** @brief 使用配置坐标系和 ROS 时间计算动态 TF 年龄，仿真时间不转换成 UTC。 */
TEST_F(RosToolsTest, RobotStateReportsDynamicTfAgeAndRespectsSimulatedTime)
{
  auto group = stateGroup();
  group["settings"]["map_frame"] = "state_map";
  group["settings"]["base_frame"] = "state_base";
  auto broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(server_node);
  for (const bool simulated : {false, true}) {
    client_node->set_parameter(rclcpp::Parameter("use_sim_time", simulated));
    ToolManager manager(client_node);
    manager.load(config.config(Json::array({group})));
    geometry_msgs::msg::TransformStamped transform;
    transform.header.frame_id = "state_map";
    transform.child_frame_id = "state_base";
    transform.header.stamp = simulated ? rclcpp::Time(4, 0) : server_node->now() - 2s;
    transform.transform.translation.x = 3;
    transform.transform.rotation.w = 1;
    Json located;
    ASSERT_TRUE(eventually([&] {
        broadcaster->sendTransform(transform);
        located = state(manager);
        return located.contains("pose");
      }));
    EXPECT_EQ(located.at("pose").at("frame_id"), "state_map");
    EXPECT_DOUBLE_EQ(located.at("pose").at("x"), 3);
    EXPECT_EQ(located.at("data").at("tf").at("child_frame_id"), "state_base");
    EXPECT_EQ(located.at("pose").contains("time_stamp"), !simulated);
    const double age = located.at("data").at("tf").at("age_sec");
    if (simulated) {EXPECT_DOUBLE_EQ(age, -4);}
    else {EXPECT_GE(age, 2); EXPECT_LT(age, 5);}
  }
}

/** @brief 无需已知 ID，状态工具识别单点、多点、取消中与终态释放，不使用旧反馈位姿。 */
TEST_F(RosToolsTest, RobotStateTracksSingleAndMultiGoalFeedbackAndCancellation)
{
  createServer(); createThroughServer();
  auto group = stateGroup();
  group["settings"]["navigate_through_poses_action_name"] = action_name + "_through";
  ToolManager manager(client_node);
  manager.load(config.config(Json::array({group})));
  Json started;
  ASSERT_TRUE(eventually([&] {started = start(manager); return started.value("ok", false);}));
  const auto id = started.at("data").at("task_id");
  const auto single = goal(0);
  auto feedback = std::make_shared<Action::Feedback>();
  feedback->distance_remaining = 5;
  feedback->current_pose.header.frame_id = "map";
  feedback->current_pose.pose.position.x = 99;
  feedback->current_pose.pose.orientation.w = 1;
  single->publish_feedback(feedback);
  Json current;
  ASSERT_TRUE(eventually([&] {
      current = state(manager);
      return current.at("data").at("task").contains("distance_remaining_m");
    }));
  EXPECT_EQ(current.at("data").at("motion"), "navigate_to_pose");
  EXPECT_EQ(current.at("data").at("task").at("task_id"), id);
  EXPECT_EQ(current.at("data").at("task").at("action"), "navigate_to_pose");
  EXPECT_DOUBLE_EQ(current.at("data").at("task").at("distance_remaining_m"), 5);
  EXPECT_FALSE(current.contains("pose"));
  const auto cancel = invoke(manager, "cancel_navigation", {{"task_id", id}});
  ASSERT_TRUE(eventually([&] {return single->is_canceling();}));
  single->canceled(std::make_shared<Action::Result>());
  EXPECT_EQ(payload(cancel).at("data").at("status"), "canceled");
  ASSERT_TRUE(eventually([&] {return state(manager).at("data").at("motion") == "idle";}));

  const auto multi = payload(invoke(manager, "start_navigation",
      {{"frame_id", "map"}, {"poses", Json::array({{{"x", 1}, {"y", 2}, {"yaw", 0}}, {{"x", 3}, {"y", 4}, {"yaw", 0}}})}}));
  ASSERT_TRUE(multi.at("ok")) << multi;
  const auto through = throughGoal(0);
  auto remaining = std::make_shared<ThroughAction::Feedback>();
  remaining->number_of_poses_remaining = 1;
  through->publish_feedback(remaining);
  ASSERT_TRUE(eventually([&] {
      current = state(manager);
      return current.at("data").at("task").contains("number_of_poses_remaining");
    }));
  EXPECT_EQ(current.at("data").at("motion"), "navigate_through_poses");
  EXPECT_EQ(current.at("data").at("task").at("task_id"), multi.at("data").at("task_id"));
  EXPECT_EQ(current.at("data").at("task").at("number_of_poses_remaining"), 1);
  through->succeed(std::make_shared<ThroughAction::Result>());
  ASSERT_TRUE(eventually([&] {return state(manager).at("data").at("task").is_null();}));
}

TEST_F(RosToolsTest, KeepsActiveFeedbackAndRestartsAfterCancelAndSuccessWithoutPolling)
{
  createServer();
  ToolManager manager(client_node);
  manager.load(config.config(Json::array({navigationGroup()})));
  const auto started = start(manager);
  ASSERT_TRUE(started.at("ok").get<bool>());
  EXPECT_EQ(started.at("data").at("status"), "running");
  const auto id = started.at("data").at("task_id");
  const auto first_goal = goal(0);
  EXPECT_EQ(first_goal->get_goal()->pose.header.frame_id, "map");
  EXPECT_NEAR(first_goal->get_goal()->pose.pose.orientation.z, std::sin(0.25), 1e-6);

  auto observation = std::make_shared<Action::Feedback>();
  observation->distance_remaining = 12.5;
  observation->current_pose.header.frame_id = "map";
  observation->current_pose.header.stamp.sec = 4;
  observation->current_pose.pose.position.x = 1.2;
  observation->current_pose.pose.position.y = 2.3;
  observation->current_pose.pose.orientation.z = std::sin(0.25);
  observation->current_pose.pose.orientation.w = std::cos(0.25);
  first_goal->publish_feedback(observation);
  ASSERT_TRUE(eventually([&] {return feedback(manager, id).at("data").contains("distance_remaining_m");}));
  const auto current = feedback(manager, id);
  EXPECT_NEAR(current.at("data").at("distance_remaining_m").get<double>(), 12.5, 1e-6);
  EXPECT_EQ(current.at("pose").at("frame_id"), "map");
  EXPECT_EQ(current.at("pose").at("time_stamp"), "1970-01-01T00:00:04.000Z");
  EXPECT_DOUBLE_EQ(current.at("pose").at("x").get<double>(), 1.2);
  EXPECT_DOUBLE_EQ(current.at("pose").at("y").get<double>(), 2.3);
  EXPECT_NEAR(current.at("pose").at("yaw").get<double>(), 0.5, 1e-6);

  const auto cancel = invoke(manager, "cancel_navigation", {{"task_id", id}});
  ASSERT_TRUE(eventually([&] {return first_goal->is_canceling();}));
  EXPECT_EQ(cancel.result.wait_for(30ms), std::future_status::timeout);
  first_goal->canceled(std::make_shared<Action::Result>());
  EXPECT_EQ(payload(cancel).at("data").at("status"), "canceled");
  Json next;
  ASSERT_TRUE(eventually([&] {
      next = start(manager);  // 直接启动；终态由事件处理，启动前无需读取反馈。
      return next.value("ok", false);
    }));
  EXPECT_NE(next.at("data").at("task_id"), id);
  const auto next_goal = goal(1);
  next_goal->succeed(std::make_shared<Action::Result>());
  Json after_success;
  ASSERT_TRUE(eventually([&] {
      after_success = start(manager);
      return after_success.value("ok", false);
    }));
  EXPECT_EQ(feedback(manager, id).at("code"), "TASK_NOT_FOUND");
  EXPECT_EQ(feedback(manager, next.at("data").at("task_id")).at("code"), "TASK_NOT_FOUND");
  goal(2)->abort(std::make_shared<Action::Result>());
  ASSERT_TRUE(eventually([&] {
      return feedback(manager, after_success.at("data").at("task_id")).value("code", "") == "TASK_NOT_FOUND";
    }));
}

TEST_F(RosToolsTest, SendsReplacementSingleGoalWithoutCancelingAndIgnoresOldResult)
{
  createServer();
  ToolManager manager(client_node);
  manager.load(config.config(Json::array({navigationGroup()})));
  const auto first = start(manager);
  ASSERT_TRUE(first.at("ok")) << first;
  const auto previous = goal(0);
  const auto replacement = start(manager, 3.0);
  ASSERT_TRUE(replacement.at("ok")) << replacement;
  const auto id = replacement.at("data").at("task_id");
  EXPECT_NE(id, first.at("data").at("task_id"));
  EXPECT_FALSE(previous->is_canceling());
  EXPECT_DOUBLE_EQ(goal(1)->get_goal()->pose.pose.position.x, 3.0);
  previous->abort(std::make_shared<Action::Result>());
  EXPECT_EQ(feedback(manager, id).at("data").at("status"), "running");
  goal(1)->succeed(std::make_shared<Action::Result>());
  EXPECT_TRUE(eventually([&] {return feedback(manager, id).value("code", "") == "TASK_NOT_FOUND";}));
}

TEST_F(RosToolsTest, RestartsAfterAbortedNavigationWithoutReadingTerminalFeedback)
{
  createServer();
  ToolManager manager(client_node);
  manager.load(config.config(Json::array({navigationGroup()})));
  const auto rejected = start(manager, -1);
  EXPECT_FALSE(rejected.at("ok").get<bool>());
  EXPECT_EQ(rejected.at("code"), "NAVIGATION_REJECTED");
  EXPECT_EQ(rejected.at("data").at("status"), "rejected");
  EXPECT_EQ(feedback(manager, "missing").at("code"), "TASK_NOT_FOUND");
  const auto accepted = start(manager);
  ASSERT_TRUE(accepted.at("ok").get<bool>());
  goal(0)->abort(std::make_shared<Action::Result>());
  Json next;
  ASSERT_TRUE(eventually([&] {
      next = start(manager);
      return next.value("ok", false);
    }));
  const auto cancel = payload(invoke(manager, "cancel_navigation",
      {{"task_id", accepted.at("data").at("task_id")}}));
  EXPECT_EQ(cancel.at("code"), "TASK_NOT_FOUND");
  goal(1)->succeed(std::make_shared<Action::Result>());
  ASSERT_TRUE(eventually([&] {
      return feedback(manager, next.at("data").at("task_id")).value("code", "") == "TASK_NOT_FOUND";
    }));
  EXPECT_EQ(feedback(manager, accepted.at("data").at("task_id")).at("code"), "TASK_NOT_FOUND");
  EXPECT_EQ(feedback(manager, rejected.at("data").at("task_id")).at("code"), "TASK_NOT_FOUND");
}

TEST_F(RosToolsTest, UnavailableNavigationDoesNotCreateAnActiveTask)
{
  ToolManager manager(client_node);
  manager.load(config.config(Json::array({navigationGroup()})));
  EXPECT_EQ(start(manager).at("code"), "NAVIGATION_UNAVAILABLE");
  createServer();
  ASSERT_TRUE(eventually([&] {return start(manager).value("ok", false);}));
  const auto active_goal = goal(0);
  manager.shutdown();
  ASSERT_TRUE(eventually([&] {return active_goal->is_canceling();}));
  active_goal->canceled(std::make_shared<Action::Result>());
}

TEST_F(RosToolsTest, GetsLocalAndGlobalSurroundingsWithNativePngAndSnapshotMetadata)
{
  createCostmapServers();
  ToolManager manager(client_node);
  manager.load(config.config(Json::array({surroundingsGroup()})));
  for (const auto & source : {"local", "global"}) {
    const auto result = surroundings(manager, source);
    EXPECT_EQ(result.at("images").at(0).at("metadata").at("costmap"), source);
    EXPECT_EQ(result.at("pose").at("frame_id"), "map");
    EXPECT_NEAR(result.at("pose").at("x").get<double>(), 8, 1e-6);
    EXPECT_NEAR(result.at("pose").at("y").get<double>(), -2, 1e-6);
    EXPECT_NEAR(result.at("pose").at("yaw").get<double>(), M_PI / 2, 1e-6);
    const auto & metadata = result.at("images").at(0).at("metadata");
    EXPECT_EQ(metadata.at("frame_id"), "map");
    EXPECT_EQ(metadata.at("image_right"), "map_positive_x");
    EXPECT_EQ(metadata.at("image_up"), "map_positive_y");
    EXPECT_TRUE(result.at("data").contains("environment_id"));
  }
  const auto handle = invoke(manager, "get_surroundings", {{"costmap", "global"}, {"range_m", 10}});
  const auto result = payload(handle);
  const auto url = handle.result.get().at("output").at(1).at("image_url").get<std::string>();
  const std::string prefix = "data:image/png;base64,";
  ASSERT_EQ(url.substr(0, prefix.size()), prefix);
  const auto image = cv::imdecode(utils::decodeBase64(url.substr(prefix.size())), cv::IMREAD_COLOR);
  EXPECT_EQ(image.cols, result.at("images").at(0).at("metadata").at("image_width"));
  EXPECT_EQ(image.rows, result.at("images").at(0).at("metadata").at("image_height"));
  EXPECT_GT(local_reads.load(), 0); EXPECT_GT(global_reads.load(), 0);
}

/** @brief 无导航、无截图期间也记录真实 TF；跨截图共享，并按距离去重和 FIFO 淘汰。 */
TEST_F(RosToolsTest, RecordsBoundedTrailWithoutNavigationAndReusesAcrossSnapshots)
{
  createTrailSource();
  ToolManager manager(client_node);
  manager.load(config.config(Json::array({trailGroup()})));
  ASSERT_TRUE(visitTrail(manager, 5, -2));
  ASSERT_TRUE(visitTrail(manager, 5.05, -2, 1.0));  // 小位移与原地旋转不追加。
  EXPECT_EQ(local_reads.load() + global_reads.load(), 0);
  auto first = trailImage(manager);
  EXPECT_EQ(first.first.at("images").at(0).at("metadata").at("trail_point_count"), 1);
  ASSERT_TRUE(visitTrail(manager, 5.4, -2));
  ASSERT_TRUE(visitTrail(manager, 5.4, -1.6));
  ASSERT_TRUE(visitTrail(manager, 5.8, -1.6));
  ASSERT_TRUE(visitTrail(manager, 5.8, -1.2));
  const cv::Vec3b green(50, 160, 30);
  for (const auto & source : {"global", "local"}) {
    const auto image = trailImage(manager, source);
    EXPECT_EQ(image.first.at("images").at(0).at("metadata").at("trail_point_count"), 4);
    EXPECT_EQ(trailColorAt(image, 5.4, -1.8), green);
    EXPECT_EQ(trailColorAt(image, 5.6, -1.6), green);
    EXPECT_NE(trailColorAt(image, 5.2, -2), green);  // 最早的位置已淘汰。
  }
  EXPECT_TRUE(goals.empty());
  manager.shutdown();
  ToolManager reloaded(client_node);
  reloaded.load(config.config(Json::array({trailGroup()})));
  ASSERT_TRUE(visitTrail(reloaded, 5.8, -1.2));
  EXPECT_EQ(trailImage(reloaded).first.at("images").at(0).at("metadata").at("trail_point_count"), 1);
}

/** @brief 位置跳变和陈旧 TF 后恢复采样不会跨缺口连线，后续正常移动仍继续记录。 */
TEST_F(RosToolsTest, TrailStartsNewSegmentsAfterLocalizationJumpAndStaleTf)
{
  createTrailSource();
  ToolManager manager(client_node);
  manager.load(config.config(Json::array({trailGroup(20)})));
  ASSERT_TRUE(visitTrail(manager, 5, -2));
  ASSERT_TRUE(visitTrail(manager, 5.5, -2));
  ASSERT_TRUE(visitTrail(manager, 8.5, -2));
  ASSERT_TRUE(visitTrail(manager, 9.1, -2));
  const cv::Vec3b green(50, 160, 30);
  const auto jumped = trailImage(manager);
  EXPECT_EQ(trailColorAt(jumped, 8.8, -2), green);
  EXPECT_NE(trailColorAt(jumped, 7, -2), green);
  trail_publishing = false;
  std::this_thread::sleep_for(2200ms);  // 超过固定的 2 秒 TF 时效下限。
  trail_x = 9.7;
  trail_publishing = true;
  ASSERT_TRUE(visitTrail(manager, 9.7, -2));
  const auto resumed = trailImage(manager);
  EXPECT_NE(trailColorAt(resumed, 9.4, -2), green);
}

TEST_F(RosToolsTest, TrailRequiresPositiveSamplingSettingsAndBoundedIntegerCapacity)
{
  for (const auto & invalid : std::vector<Json>{
      {{"sample_interval_sec", 0}}, {{"min_distance_m", -0.1}},
      {{"max_points", 1}}, {{"max_points", 2.5}}})
  {
    auto group = surroundingsGroup();
    group["settings"]["trail"] = invalid;
    ToolManager manager(client_node);
    EXPECT_THROW(manager.load(config.config(Json::array({group}))), std::invalid_argument);
  }
}

TEST_F(RosToolsTest, PixelNavigationUsesMapAxesAndAbsoluteYaw)
{
  createServer();
  createCostmapServers(-M_PI / 2);  // 车头朝地图 +X；图上方仍是地图 +Y。
  ToolManager manager(client_node);
  manager.load(config.config(Json::array({surroundingsGroup()})));
  surroundings(manager);  // 等待 TF 准备完毕；正式快照由机器人经服务获取。
  const auto robot = client_node->create_client<srv::ToolCall>("/vln/tool_call");
  ASSERT_TRUE(robot->wait_for_service(3s));
  auto request = std::make_shared<srv::ToolCall::Request>();
  request->request_json = response(Json::array({
      call("get_surroundings", "robot_environment", {{"costmap", "local"}, {"range_m", 10}})})).dump();
  auto future = robot->async_send_request(request);
  ASSERT_EQ(future.wait_for(3s), std::future_status::ready);
  const auto reply = future.get();
  ASSERT_TRUE(reply->error.empty());
  const auto outputs = Json::parse(reply->outputs_json);
  const auto environment = Json::parse(outputs.at(0).at("output").at(0).at("text").get<std::string>());
  const auto & rect = environment.at("images").at(0).at("metadata").at("map_rect");
  const double x = rect.at("x").get<double>() + (rect.at("width").get<double>() - 1) / 2;
  const double y = rect.at("y").get<double>() + (rect.at("height").get<double>() - 1) / 2 -
    1 / environment.at("images").at(0).at("metadata").at("meters_per_pixel").get<double>();
  const Json arguments{{"environment_id", environment.at("data").at("environment_id")},
    {"pixel_x", x}, {"pixel_y", y}, {"yaw", M_PI / 4}};
  const auto result = payload(invoke(manager, "navigate_to_pixel_start_navigation", arguments));
  ASSERT_TRUE(result.at("ok").get<bool>());
  EXPECT_EQ(result.at("data").at("environment_id"), environment.at("data").at("environment_id"));
  EXPECT_TRUE(result.at("data").contains("task_id"));
  const auto accepted = goal(0);
  const auto & pose = accepted->get_goal()->pose;
  EXPECT_EQ(pose.header.frame_id, "map");
  EXPECT_NEAR(pose.pose.position.x, 8, 1e-6);
  EXPECT_NEAR(pose.pose.position.y, -1, 1e-6);
  EXPECT_NEAR(pose.pose.orientation.z, std::sin(M_PI / 8), 1e-6);
  EXPECT_NEAR(pose.pose.orientation.w, std::cos(M_PI / 8), 1e-6);
  EXPECT_NEAR(result.at("data").at("goal").at("yaw").get<double>(), M_PI / 4, 1e-6);
  EXPECT_EQ(payload(invoke(manager, "navigate_to_pixel_start_navigation", arguments)).
    at("code"), "ENVIRONMENT_NOT_FOUND");
  accepted->succeed(std::make_shared<Action::Result>());
  ASSERT_TRUE(eventually([&] {
      return feedback(manager, result.at("data").at("task_id")).value("code", "") == "TASK_NOT_FOUND";
    }));
}

TEST_F(RosToolsTest, EnvironmentCacheIsBoundedAndRejectsPixelsOutsideMap)
{
  createCostmapServers();
  ToolManager manager(client_node);
  manager.load(config.config(Json::array({surroundingsGroup(2)})));
  const auto first = surroundings(manager);
  surroundings(manager);
  const auto latest = surroundings(manager);
  const auto expired = payload(invoke(manager, "navigate_to_pixel_start_navigation",
      {{"environment_id", first.at("data").at("environment_id")}, {"pixel_x", 300}, {"pixel_y", 300}, {"yaw", 0}}));
  EXPECT_EQ(expired.at("code"), "ENVIRONMENT_NOT_FOUND");
  const auto outside = payload(invoke(manager, "navigate_to_pixel_start_navigation",
      {{"environment_id", latest.at("data").at("environment_id")}, {"pixel_x", 0}, {"pixel_y", 0}, {"yaw", 0}}));
  EXPECT_FALSE(outside.at("ok").get<bool>());
}

TEST_F(RosToolsTest, ReportsUnavailableAndEmptyCostmaps)
{
  ToolManager manager(client_node);
  manager.load(config.config(Json::array({surroundingsGroup()})));
  EXPECT_EQ(payload(invoke(manager, "get_surroundings", {{"costmap", "local"}, {"range_m", 10}})).
    at("code"), "COSTMAP_UNAVAILABLE");
  empty_costmap = true;
  createCostmapServers();
  EXPECT_EQ(payload(invoke(manager, "get_surroundings", {{"costmap", "local"}, {"range_m", 10}})).
    at("code"), "EMPTY_COSTMAP");
}

TEST_F(RosToolsTest, ThroughPixelsUsesOneSnapshotAndReusesMultiGoalFeedbackAndCancel)
{
  createThroughServer();
  createCostmapServers(M_PI / 4);  // 车头斜向左上，像素与 yaw 仍按固定的地图轴。
  ToolManager manager(client_node);
  manager.load(config.config(Json::array({throughPixelsGroup()})));
  const auto environment = surroundings(manager);
  EXPECT_EQ(environment.at("data").at("max_pixel_goals"), 2);
  const auto arguments = throughPixelsArguments(environment);
  const auto result = throughPixels(manager, arguments);
  ASSERT_TRUE(result.at("ok").get<bool>());
  EXPECT_EQ(result.at("data").at("environment_id"), arguments.at("environment_id"));
  EXPECT_EQ(result.at("data").at("frame_id"), "map");
  EXPECT_EQ(result.at("data").at("status"), "running");
  const auto accepted = throughGoal(0);
  const auto & request = *accepted->get_goal();
  EXPECT_TRUE(accepted->is_active());
  EXPECT_EQ(request.behavior_tree,
    "/home/yan/ros2_ws/src/scout_mini_vln/vln_behavior_tree/behavior_trees/vln_navthroughgoals.xml");
  ASSERT_EQ(request.poses.size(), 2u);
  const std::vector<double> x{8, 6}, y{-1, -1}, yaw{0, -M_PI / 2};
  for (std::size_t i = 0; i < request.poses.size(); ++i) {
    const auto & pose = request.poses[i];
    EXPECT_EQ(pose.header.frame_id, "map");
    EXPECT_EQ(pose.header.stamp, request.poses.front().header.stamp);
    EXPECT_NEAR(pose.pose.position.x, x[i], 1e-6);
    EXPECT_NEAR(pose.pose.position.y, y[i], 1e-6);
    EXPECT_NEAR(pose.pose.orientation.z, std::sin(yaw[i] / 2), 1e-6);
    EXPECT_NEAR(pose.pose.orientation.w, std::cos(yaw[i] / 2), 1e-6);
    const auto & output = result.at("data").at("goals").at(i);
    EXPECT_NEAR(output.at("x").get<double>(), x[i], 1e-6);
    EXPECT_NEAR(output.at("y").get<double>(), y[i], 1e-6);
    EXPECT_NEAR(output.at("yaw").get<double>(), yaw[i], 1e-6);
  }
  EXPECT_EQ(throughPixels(manager, arguments).at("code"), "ENVIRONMENT_NOT_FOUND");
  EXPECT_EQ(payload(invoke(manager, "navigate_to_pixel_start_navigation",
      {{"environment_id", arguments.at("environment_id")}, {"pixel_x", 300},
        {"pixel_y", 300}, {"yaw", 0}})).at("code"), "ENVIRONMENT_NOT_FOUND");
  const cv::Vec3b purple(180, 30, 145);
  const auto full_route = trailImage(manager);
  EXPECT_EQ(trailColorAt(full_route, x[0], y[0]), purple);
  EXPECT_EQ(trailColorAt(full_route, x[1], y[1]), purple);

  const auto id = result.at("data").at("task_id");
  auto feedback_sample = std::make_shared<ThroughAction::Feedback>();
  feedback_sample->number_of_poses_remaining = 1;
  accepted->publish_feedback(feedback_sample);
  ASSERT_TRUE(eventually([&] {return throughFeedback(manager, id).at("data").contains("number_of_poses_remaining");}));
  EXPECT_EQ(throughFeedback(manager, id).at("data").at("number_of_poses_remaining"), 1);
  const auto remaining_route = trailImage(manager);
  EXPECT_NE(trailColorAt(remaining_route, x[0], y[0]), purple);
  EXPECT_EQ(trailColorAt(remaining_route, x[1], y[1]), purple);
  const auto cancel = invoke(manager, "cancel_navigation", {{"task_id", id}});
  ASSERT_TRUE(eventually([&] {return accepted->is_canceling();}));
  accepted->canceled(std::make_shared<ThroughAction::Result>());
  EXPECT_EQ(payload(cancel).at("data").at("status"), "canceled");
  EXPECT_TRUE(eventually([&] {return throughFeedback(manager, id).value("code", "") == "TASK_NOT_FOUND";}));
  EXPECT_NE(trailColorAt(trailImage(manager), x[1], y[1]), purple);
}

TEST_F(RosToolsTest, ThroughPixelsRejectsInvalidBatchAtomicallyAndEnforcesConfiguredLimit)
{
  createThroughServer();
  createCostmapServers();
  ToolManager manager(client_node);
  manager.load(config.config(Json::array({throughPixelsGroup(2)})));
  const auto arguments = throughPixelsArguments(surroundings(manager));
  auto oversized = arguments;
  oversized["pixels"].push_back(arguments.at("pixels").at(0));
  const auto too_many = throughPixels(manager, oversized);
  EXPECT_EQ(too_many.at("code"), "INVALID_ARGUMENTS");
  EXPECT_EQ(too_many.at("data").at("max_pixel_goals"), 2);
  auto empty = arguments; empty["pixels"] = Json::array();
  auto wrong_type = arguments; wrong_type["pixels"] = Json::object();
  auto outside = arguments; outside["pixels"][1]["pixel_x"] = 0;
  auto missing = arguments; missing["pixels"][1].erase("yaw");
  auto nonfinite = arguments; nonfinite["pixels"][1]["pixel_y"] = nullptr;
  auto invalid_yaw = arguments; invalid_yaw["pixels"][1]["yaw"] = "north";
  for (const auto & invalid : {empty, wrong_type, outside, missing, nonfinite, invalid_yaw}) {
    EXPECT_EQ(throughPixels(manager, invalid).at("code"), "INVALID_ARGUMENTS");
  }
  {std::lock_guard<std::mutex> lock(goals_mutex); EXPECT_TRUE(through_goals.empty());}
  // 无效批次没有消费 ID，修正后恰好达到上限的两个点可正常接受。
  const auto accepted = throughPixels(manager, arguments);
  ASSERT_TRUE(accepted.at("ok").get<bool>());
  const auto handle = throughGoal(0);
  ASSERT_EQ(handle->get_goal()->poses.size(), 2u);
  handle->succeed(std::make_shared<ThroughAction::Result>());
  EXPECT_TRUE(eventually([&] {return throughFeedback(manager, accepted.at("data").at("task_id")).
        value("code", "") == "TASK_NOT_FOUND";}));
}

TEST_F(RosToolsTest, ThroughPixelsKeepsSnapshotWhenUnavailableOrRejected)
{
  createServer();
  createCostmapServers();
  ToolManager manager(client_node);
  manager.load(config.config(Json::array({throughPixelsGroup()})));
  const auto arguments = throughPixelsArguments(surroundings(manager));
  EXPECT_EQ(throughPixels(manager, arguments).at("code"), "NAVIGATION_UNAVAILABLE");
  createThroughServer();
  const auto single = start(manager);
  ASSERT_TRUE(single.at("ok").get<bool>());
  goal(0)->succeed(std::make_shared<Action::Result>());
  ASSERT_TRUE(eventually([&] {return feedback(manager, single.at("data").at("task_id")).
        value("code", "") == "TASK_NOT_FOUND";}));
  reject_through_goal = true;
  EXPECT_EQ(throughPixels(manager, arguments).at("code"), "NAVIGATION_REJECTED");
  reject_through_goal = false;
  const auto accepted = throughPixels(manager, arguments);
  ASSERT_TRUE(accepted.at("ok").get<bool>());
  throughGoal(0)->succeed(std::make_shared<ThroughAction::Result>());
  EXPECT_TRUE(eventually([&] {return throughFeedback(manager, accepted.at("data").at("task_id")).
        value("code", "") == "TASK_NOT_FOUND";}));
}

TEST_F(RosToolsTest, OnePixelInBatchUsesSingleActionAndUnifiedCancellation)
{
  createServer();
  createCostmapServers();
  ToolManager manager(client_node);
  manager.load(config.config(Json::array({throughPixelsGroup()})));
  auto arguments = throughPixelsArguments(surroundings(manager));
  arguments["pixels"].erase(1);
  const auto started = throughPixels(manager, arguments);
  ASSERT_TRUE(started.at("ok")) << started;
  EXPECT_EQ(started.at("data").at("action"), "navigate_to_pose");
  const auto id = started.at("data").at("task_id");
  EXPECT_EQ(feedback(manager, id).at("data").at("action"), "navigate_to_pose");
  const auto handle = goal(0);
  const auto cancel = invoke(manager, "cancel_navigation", {{"task_id", id}});
  ASSERT_TRUE(eventually([&] {return handle->is_canceling();}));
  handle->canceled(std::make_shared<Action::Result>());
  EXPECT_EQ(payload(cancel).at("data").at("status"), "canceled");
  EXPECT_TRUE(eventually([&] {return feedback(manager, id).value("code", "") == "TASK_NOT_FOUND";}));
}

TEST_F(RosToolsTest, ThroughPixelsDefaultsToEightGoals)
{
  createThroughServer();
  createCostmapServers();
  auto group = throughPixelsGroup();
  group["settings"].erase("max_pixel_goals");
  ToolManager manager(client_node);
  manager.load(config.config(Json::array({group})));
  auto arguments = throughPixelsArguments(surroundings(manager));
  while (arguments["pixels"].size() < 9) {
    const auto pixel = arguments.at("pixels").at(0);
    arguments["pixels"].push_back(pixel);
  }
  const auto rejected = throughPixels(manager, arguments);
  EXPECT_EQ(rejected.at("code"), "INVALID_ARGUMENTS");
  EXPECT_EQ(rejected.at("data").at("max_pixel_goals"), 8);
  arguments["pixels"].erase(8);
  const auto accepted = throughPixels(manager, arguments);
  ASSERT_TRUE(accepted.at("ok").get<bool>());
  const auto handle = throughGoal(0);
  EXPECT_EQ(handle->get_goal()->poses.size(), 8u);
  handle->succeed(std::make_shared<ThroughAction::Result>());
  EXPECT_TRUE(eventually([&] {return throughFeedback(manager, accepted.at("data").at("task_id")).
        value("code", "") == "TASK_NOT_FOUND";}));
}

TEST_F(RosToolsTest, ThroughPixelsRequiresPositiveIntegerConfiguration)
{
  for (const auto & value : std::vector<Json>{0, -1, 1.5, "2", true}) {
    auto group = throughPixelsGroup();
    group["settings"]["max_pixel_goals"] = value;
    ToolManager manager(client_node);
    EXPECT_THROW(manager.load(config.config(Json::array({group}))), std::invalid_argument);
    EXPECT_TRUE(manager.getTools().empty());
  }
}

}  // namespace vln_agent::test
