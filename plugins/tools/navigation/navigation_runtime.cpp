#include "vln_agent/plugins/tools/navigation/navigation_runtime.hpp"
#include "vln_agent/utils/time.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <type_traits>

#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "vln_agent/tools/ros_callbacks.hpp"

namespace vln_agent
{

NavigationRuntime::NavigationRuntime(rclcpp::Node & node, const Json & settings)
: node_(node),
  callbacks_(std::make_unique<ToolCallbacks>(node)),
  client_(rclcpp_action::create_client<Action>(
      &node, settings.value("action_name", std::string("/navigate_to_pose")), callbacks_->group())),
  through_poses_client_(rclcpp_action::create_client<ThroughPosesAction>(
      &node, settings.value("navigate_through_poses_action_name",
      std::string("/navigate_through_poses")), callbacks_->group())),
  drive_client_(rclcpp_action::create_client<DriveAction>(
      &node, settings.value("drive_on_heading_action_name", std::string("/drive_on_heading")),
      callbacks_->group())),
  backup_client_(rclcpp_action::create_client<BackUpAction>(
      &node, settings.value("backup_action_name", std::string("/backup")), callbacks_->group())),
  spin_client_(rclcpp_action::create_client<SpinAction>(
      &node, settings.value("spin_action_name", std::string("/spin")), callbacks_->group())),
  shutdown_timeout_sec_(settings.value("shutdown_timeout_sec", 2.0))
{
  if (shutdown_timeout_sec_ < 0) {
    throw std::invalid_argument("shutdown_timeout_sec 不能小于零");
  }

  global_costmap_client_ = node_.create_client<nav2_msgs::srv::GetCostmap>(
    settings.value("global_costmap_service", std::string("/global_costmap/get_costmap")),
    rmw_qos_profile_services_default, callbacks_->group());
  local_costmap_client_ = node_.create_client<nav2_msgs::srv::GetCostmap>(
    settings.value("local_costmap_service", std::string("/local_costmap/get_costmap")),
    rmw_qos_profile_services_default, callbacks_->group());
  map_frame_ = settings.value("map_frame", std::string("map"));
  base_frame_ = settings.value("base_frame", std::string("base_link"));
  through_poses_behavior_tree_ = settings.value("navigate_through_poses_behavior_tree",
    std::string("/home/yan/ros2_ws/src/scout_mini_vln/vln_behavior_tree/behavior_trees/vln_navthroughgoals.xml"));
  if (through_poses_behavior_tree_.empty()) {
    throw std::invalid_argument("navigate_through_poses_behavior_tree 不能为空");
  }
  costmap_timeout_sec_ = settings.value("costmap_timeout_sec", 2.0);
  image_size_ = settings.value("image_size", 512);
  max_environments_ = settings.value("max_environments", std::size_t{8});
  const auto max_pixel_goals = settings.value("max_pixel_goals", Json(8));
  if (!max_pixel_goals.is_number_integer() || max_pixel_goals <= 0) {
    throw std::invalid_argument("max_pixel_goals 必须为正整数");
  }
  max_pixel_goals_ = max_pixel_goals.get<std::size_t>();
  const auto trail = settings.value("trail", Json::object());
  trail_sample_interval_sec_ = trail.value("sample_interval_sec", 0.5);
  trail_min_distance_m_ = trail.value("min_distance_m", 0.1);
  const auto max_points = trail.value("max_points", Json(2000));
  if (!std::isfinite(trail_sample_interval_sec_) || trail_sample_interval_sec_ <= 0 ||
    !std::isfinite(trail_min_distance_m_) || trail_min_distance_m_ <= 0 ||
    !max_points.is_number_integer() || max_points < 2)
  {
    throw std::invalid_argument("trail 采样间隔和距离须为正数，max_points 须为至少 2 的整数");
  }
  trail_max_points_ = max_points.get<std::size_t>();
  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(node_.get_clock());
  rclcpp::SubscriptionOptions options;
  options.callback_group = callbacks_->group();
  tf_buffer_->setUsingDedicatedThread(true);
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(
    *tf_buffer_, &node_, false, tf2_ros::DynamicListenerQoS(),
    tf2_ros::StaticListenerQoS(), options, options);
  trail_timer_ = node_.create_wall_timer(std::chrono::duration<double>(trail_sample_interval_sec_),
    [this] {sampleTrail();}, callbacks_->group());
}

void NavigationRuntime::sampleTrail()
{
  geometry_msgs::msg::TransformStamped robot;
  try {
    // 与 TF 订阅共用单线程回调组，必须立即返回，不能等待其他 TF 回调。
    robot = tf_buffer_->lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);
  } catch (const tf2::TransformException &) {
    std::lock_guard<std::mutex> lock(mutex_);
    trail_segment_start_ = true;
    return;
  }
  const auto stamp = rclcpp::Time(robot.header.stamp, node_.get_clock()->get_clock_type());
  const auto sampled = std::chrono::steady_clock::now();
  const double max_gap_sec = std::max(2.0, 3 * trail_sample_interval_sec_);
  const cv::Point2d position{robot.transform.translation.x, robot.transform.translation.y};
  std::lock_guard<std::mutex> lock(mutex_);
  if (closed_) {return;}
  if (stamp.nanoseconds() != 0 && (node_.now() - stamp).seconds() > max_gap_sec) {
    trail_segment_start_ = true;
    return;
  }
  if (!trail_.empty() && (cv::norm(position - trail_last_position_) > 2.0 ||
    std::chrono::duration<double>(sampled - trail_last_sample_).count() > max_gap_sec ||
    stamp.nanoseconds() < trail_last_stamp_ns_))
  {
    trail_segment_start_ = true;
  }
  trail_last_position_ = position;
  trail_last_sample_ = sampled;
  trail_last_stamp_ns_ = stamp.nanoseconds();
  if (!trail_.empty() && !trail_segment_start_ &&
    cv::norm(position - trail_.back().position) < trail_min_distance_m_) {return;}
  trail_.push_back({position, trail_segment_start_});
  trail_segment_start_ = false;
  while (trail_.size() > trail_max_points_) {trail_.pop_front();}
}

void NavigationRuntime::transformWaypoints(
  std::vector<geometry_msgs::msg::PoseStamped> & waypoints, double timeout_sec) const
{
  if (waypoints.empty() || waypoints.front().header.frame_id == map_frame_) {return;}
  const auto & header = waypoints.front().header;
  const auto transform = tf_buffer_->lookupTransform(
    map_frame_, header.frame_id,
    rclcpp::Time(header.stamp, node_.get_clock()->get_clock_type()),
    rclcpp::Duration::from_seconds(timeout_sec));
  for (auto & waypoint : waypoints) {tf2::doTransform(waypoint, waypoint, transform);}
}

template<typename NavigationAction>
ToolResult NavigationRuntime::sendActionGoal(
  const typename NavigationAction::Goal & goal,
  const typename rclcpp_action::Client<NavigationAction>::SharedPtr & client,
  const char * action, bool wait_for_result)
{
  using Handle = rclcpp_action::ClientGoalHandle<NavigationAction>;
  constexpr bool through_poses = std::is_same_v<NavigationAction, ThroughPosesAction>;
  constexpr bool relative = !through_poses && !std::is_same_v<NavigationAction, Action>;
  if (!client->action_server_is_ready()) {
    return ToolResult::failure("NAVIGATION_UNAVAILABLE", "导航 Action 服务尚未就绪");
  }

  auto task = std::make_shared<Task>();
  if constexpr (through_poses) {
    task->waypoints = goal.poses;
  } else if constexpr (!relative) {
    task->waypoints.push_back(goal.pose);
  }
  try {
    transformWaypoints(task->waypoints, 0.1);
  } catch (const tf2::TransformException &) {
    // TF 可能尚未跟上本次目标时间；取图时可用同一时间戳重试。
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (closed_) {return ToolResult::failure("TOOL_MANAGER_CLOSED", "导航资源已经关闭");}
    if (!relative && relative_motion_running_) {
      return ToolResult::failure("NAVIGATION_BUSY", "正在执行相对移动或看向动作");
    }
    task->action = action;
    task->id = std::string(through_poses ? "nav_through_poses_" : "nav_") +
      std::to_string(++next_id_);
    task_ = task;
    ++pending_goals_;
  }

  const auto weak = weak_from_this();
  const std::weak_ptr<Task> weak_task = task;
  typename rclcpp_action::Client<NavigationAction>::SendGoalOptions options;
  options.goal_response_callback =
    [weak, weak_task, weak_client = std::weak_ptr(client)](typename Handle::SharedPtr handle) {
      if (const auto self = weak.lock()) {
        {
          std::lock_guard<std::mutex> lock(self->mutex_);
          --self->pending_goals_;
          if (const auto task = weak_task.lock()) {
            task->responded = true;
            if (handle) {
              task->cancel = [client = weak_client.lock(), handle](CancelCallback callback) {
                  client->async_cancel_goal(handle, std::move(callback));
                };
            } else {
              task->status = "rejected";
            }
          }
        }
        self->condition_.notify_all();
      }
    };
  options.feedback_callback =
    [weak, weak_task](typename Handle::SharedPtr,
      const std::shared_ptr<const typename NavigationAction::Feedback> feedback) {
      if (const auto self = weak.lock()) {
        std::lock_guard<std::mutex> lock(self->mutex_);
        if (const auto task = weak_task.lock(); task && !terminal(task->status)) {
          if constexpr (std::is_same_v<NavigationAction, SpinAction>) {
            task->feedback["angle_traveled_rad"] = feedback->angular_distance_traveled;
          } else if constexpr (relative) {
            task->feedback["distance_traveled_m"] = feedback->distance_traveled;
          } else {
            task->feedback = {
              {"distance_remaining_m", feedback->distance_remaining},
              {"navigation_time_sec", rclcpp::Duration(feedback->navigation_time).seconds()},
              {"estimated_time_remaining_sec",
                rclcpp::Duration(feedback->estimated_time_remaining).seconds()},
              {"number_of_recoveries", feedback->number_of_recoveries}};
            if constexpr (through_poses) {
              const auto remaining = feedback->number_of_poses_remaining;
              task->feedback["number_of_poses_remaining"] = remaining;
              if (remaining >= 0 && static_cast<std::size_t>(remaining) <= task->waypoints.size()) {
                task->first_remaining = std::max(
                  task->first_remaining, task->waypoints.size() - static_cast<std::size_t>(remaining));
              }
            }
            const auto & current = feedback->current_pose;
            if (!current.header.frame_id.empty()) {
              auto pose = utils::posePayload(current.header.frame_id,
                current.pose.position.x, current.pose.position.y, tf2::getYaw(current.pose.orientation));
              bool simulated = false;
              self->node_.get_parameter_or("use_sim_time", simulated, false);
              if (!simulated && (current.header.stamp.sec != 0 || current.header.stamp.nanosec != 0)) {
                pose["time_stamp"] = utils::formatUtcTime(std::chrono::system_clock::time_point(
                  std::chrono::seconds(current.header.stamp.sec) +
                  std::chrono::nanoseconds(current.header.stamp.nanosec)));
              }
              task->pose = std::move(pose);
            }
          }
        }
      }
    };
  options.result_callback = [weak, weak_task](const typename Handle::WrappedResult & result) {
      if (const auto self = weak.lock()) {
        {
          std::lock_guard<std::mutex> lock(self->mutex_);
          if (const auto task = weak_task.lock()) {
            switch (result.code) {
              case rclcpp_action::ResultCode::SUCCEEDED: task->status = "succeeded"; break;
              case rclcpp_action::ResultCode::CANCELED: task->status = "canceled"; break;
              default: task->status = "failed"; break;
            }
            task->cancel = {};
            if (self->task_ == task) {self->task_.reset();}
          }
        }
        self->condition_.notify_all();
      }
    };
  try {
    client->async_send_goal(goal, options);
  } catch (...) {
    std::lock_guard<std::mutex> lock(mutex_);
    --pending_goals_;
    task->responded = true;
    if (task_ == task) {task_.reset();}
    condition_.notify_all();
    throw;
  }

  std::unique_lock<std::mutex> lock(mutex_);
  condition_.wait(lock, [&] {return closed_ || task->responded;});
  if (closed_) {
    return ToolResult::failure("TOOL_MANAGER_CLOSED", "等待导航目标回复时资源关闭");
  }
  if (task->status == "rejected") {
    auto result = ToolResult::failure("NAVIGATION_REJECTED", "导航目标被服务端拒绝");
    result.payload["data"]["task_id"] = task->id;
    result.payload["data"]["status"] = task->status;
    if (task_ == task) {task_.reset();}
    return result;
  }
  if (wait_for_result) {
    condition_.wait(lock, [&] {return closed_ || terminal(task->status);});
    if (closed_) {return ToolResult::failure("TOOL_MANAGER_CLOSED", "等待动作终态期间资源关闭");}
    if (task->status != "succeeded") {
      auto result = ToolResult::failure(relative ? "MOTION_INTERRUPTED" : "LOOKAROUND_INTERRUPTED",
          "动作未完成: " + task->status);
      result.payload["data"] = snapshot(task).payload["data"];
      return result;
    }
  }
  return snapshot(task);
}

ToolResult NavigationRuntime::sendGoal(const Action::Goal & goal, bool wait_for_result)
{
  return sendActionGoal<Action>(goal, client_, "navigate_to_pose", wait_for_result);
}

ToolResult NavigationRuntime::sendGoal(const ThroughPosesAction::Goal & goal)
{
  return sendActionGoal<ThroughPosesAction>(goal, through_poses_client_, "navigate_through_poses");
}

ToolResult NavigationRuntime::driveRelative(double distance)
{
  constexpr float speed = 0.15F;
  const auto time = rclcpp::Duration::from_seconds(std::abs(distance) / speed + 5.0);
  if (distance < 0) {
    BackUpAction::Goal goal;
    goal.target.x = distance;
    goal.speed = speed;
    goal.time_allowance = time;
    return sendActionGoal<BackUpAction>(goal, backup_client_, "backup", true);
  }
  DriveAction::Goal goal;
  goal.target.x = distance;
  goal.speed = speed;
  goal.time_allowance = time;
  return sendActionGoal<DriveAction>(goal, drive_client_, "drive_on_heading", true);
}

ToolResult NavigationRuntime::spinRelative(double yaw)
{
  SpinAction::Goal goal;
  goal.target_yaw = static_cast<float>(yaw);
  goal.time_allowance = rclcpp::Duration::from_seconds(10.0 + std::abs(yaw) / 0.4);
  return sendActionGoal<SpinAction>(goal, spin_client_, "spin", true);
}

NavigationRuntime::~NavigationRuntime()
{
  shutdown();
}

bool NavigationRuntime::terminal(const std::string & status)
{
  return status == "succeeded" || status == "failed" ||
         status == "canceled" || status == "rejected";
}

ToolResult NavigationRuntime::snapshot(const std::shared_ptr<Task> & task)
{
  Json payload = task->feedback;
  payload["task_id"] = task->id;
  payload["status"] = task->status;
  payload["action"] = task->action;
  auto result = ToolResult::success(std::move(payload));
  if (!task->pose.is_null()) {result.payload["pose"] = task->pose;}
  return result;
}

void NavigationRuntime::shutdown() noexcept
{
  {
    std::unique_lock<std::mutex> lock(mutex_);
    if (closed_) {return;}
    closed_ = true;
    condition_.notify_all();
    if (!condition_.wait_for(lock, std::chrono::duration<double>(shutdown_timeout_sec_),
        [this] {return pending_goals_ == 0;}))
    {
      RCLCPP_WARN(node_.get_logger(), "关闭导航资源时仍有未确认目标，无法确认其物理状态");
    }
  }
  trail_timer_->cancel();
  callbacks_->shutdown();
  global_costmap_client_->prune_pending_requests();
  local_costmap_client_->prune_pending_requests();
  tf_listener_.reset();
  CancelGoal cancel;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (task_ && !terminal(task_->status)) {
      cancel = std::move(task_->cancel);
    }
    task_.reset();
    environments_.clear();
    trail_.clear();
  }
  if (cancel) {
    try {cancel({});}
    catch (const std::exception & error) {
      RCLCPP_WARN(node_.get_logger(), "关闭导航资源时取消目标失败: %s", error.what());
    }
  }
}

}  // namespace vln_agent
