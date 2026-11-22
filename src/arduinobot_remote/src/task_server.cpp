#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include "arduinobot_msgs/action/arduinobot_task.hpp"
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <geometry_msgs/msg/pose.hpp>

#include <memory>
#include <thread>
#include <cmath>
#include <limits>


using namespace std::placeholders;

namespace arduinobot_remote
{
class TaskServer : public rclcpp::Node
{
public:
  explicit TaskServer(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
    : Node("task_server", options)
  {
    RCLCPP_INFO(get_logger(), "Starting the Server");
    action_server_ = rclcpp_action::create_server<arduinobot_msgs::action::ArduinobotTask>(
        this, "task_server", std::bind(&TaskServer::goalCallback, this, _1, _2),
        std::bind(&TaskServer::cancelCallback, this, _1),
        std::bind(&TaskServer::acceptedCallback, this, _1));

    this->declare_parameter<std::vector<double>>("table_size", {1.5, 1.5, 0.4});
    this->declare_parameter<std::vector<double>>("table_pose", {0.0, 1.5, 0.2});

    auto table_size = this->get_parameter("table_size").as_double_array();
    auto table_pose_values = this->get_parameter("table_pose").as_double_array();

    moveit_msgs::msg::CollisionObject table_object;
    table_object.header.frame_id = "base_link";
    table_object.id = "table";

    shape_msgs::msg::SolidPrimitive table_primitive;
    table_primitive.type = table_primitive.BOX;
    table_primitive.dimensions = {table_size[0], table_size[1], table_size[2]}; 

    geometry_msgs::msg::Pose table_pose;
    table_pose.position.x = table_pose_values[0];
    table_pose.position.y = table_pose_values[1];
    table_pose.position.z = table_pose_values[2];
    table_pose.orientation.w = 1.0;

    table_object.primitives.push_back(table_primitive);
    table_object.primitive_poses.push_back(table_pose);
    table_object.operation = table_object.ADD;

    planning_scene_interface_.applyCollisionObject(table_object);

// Drop zone boxes (red, blue, green, yellow)

    this->declare_parameter<std::vector<double>>("drop_zone_size", {0.5, 0.5, 0.2});
    this->declare_parameter<std::vector<double>>("red_drop_zone_pose", {-1.35, 1.3, 0.1});
    this->declare_parameter<std::vector<double>>("blue_drop_zone_pose", {-1.35, 0.5, 0.1});
    this->declare_parameter<std::vector<double>>("green_drop_zone_pose", {1.35, 1.3, 0.1});
    this->declare_parameter<std::vector<double>>("yellow_drop_zone_pose", {1.35, 0.5, 0.1});

    auto drop_zone_size = this->get_parameter("drop_zone_size").as_double_array();

    std::vector<std::string> drop_zone_colors = {"red", "blue", "green", "yellow"};
    for (const auto& color : drop_zone_colors)
    {
      auto drop_zone_pose_values = this->get_parameter(color + "_drop_zone_pose").as_double_array();
      drop_zone_poses_[color] = drop_zone_pose_values;

      moveit_msgs::msg::CollisionObject drop_zone_object;
      drop_zone_object.header.frame_id = "base_link";
      drop_zone_object.id = color + "_drop_zone";

      shape_msgs::msg::SolidPrimitive drop_zone_primitive;
      drop_zone_primitive.type = drop_zone_primitive.BOX;
      drop_zone_primitive.dimensions = {drop_zone_size[0], drop_zone_size[1], drop_zone_size[2]};

      geometry_msgs::msg::Pose drop_zone_pose;
      drop_zone_pose.position.x = drop_zone_pose_values[0];
      drop_zone_pose.position.y = drop_zone_pose_values[1];
      drop_zone_pose.position.z = drop_zone_pose_values[2];
      drop_zone_pose.orientation.w = 1.0;

      drop_zone_object.primitives.push_back(drop_zone_primitive);
      drop_zone_object.primitive_poses.push_back(drop_zone_pose);
      drop_zone_object.operation = drop_zone_object.ADD;

      planning_scene_interface_.applyCollisionObject(drop_zone_object);
    }
  }

private:
  rclcpp_action::Server<arduinobot_msgs::action::ArduinobotTask>::SharedPtr action_server_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> arm_move_group_, gripper_move_group_;
  moveit::planning_interface::PlanningSceneInterface planning_scene_interface_;
  std::vector<double> arm_joint_goal_, gripper_joint_goal_;
  std::map<std::string, std::vector<double>> drop_zone_poses_;

  rclcpp_action::GoalResponse goalCallback(
      const rclcpp_action::GoalUUID& uuid,
      std::shared_ptr<const arduinobot_msgs::action::ArduinobotTask::Goal> goal)
  {
    RCLCPP_INFO(get_logger(), "Received goal request with task_number %d", goal->task_number);
    (void)uuid;
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse cancelCallback(
      const std::shared_ptr<rclcpp_action::ServerGoalHandle<arduinobot_msgs::action::ArduinobotTask>> goal_handle)
  {
    RCLCPP_INFO(get_logger(), "Received request to cancel goal");
    if(arm_move_group_){
        arm_move_group_->stop();
    }
    if(gripper_move_group_){
        gripper_move_group_->stop();
    }
    (void)goal_handle;
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void acceptedCallback(
      const std::shared_ptr<rclcpp_action::ServerGoalHandle<arduinobot_msgs::action::ArduinobotTask>> goal_handle)
  {
    // this needs to return quickly to avoid blocking the executor, so spin up a new thread
    std::thread{ std::bind(&TaskServer::execute, this, _1), goal_handle }.detach();
  }

  bool planAndMove(std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group)
  {
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    bool success = (move_group->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);
    if (success) {
      move_group->move();
    }
    return success;
  }

  void executeDynamicPick(const std::shared_ptr<rclcpp_action::ServerGoalHandle<arduinobot_msgs::action::ArduinobotTask>> goal_handle)
  {
    const auto& target_x = goal_handle->get_goal()->target_x;
    const auto& target_y = goal_handle->get_goal()->target_y;
    const auto& target_z = goal_handle->get_goal()->target_z;
    const auto& target_color = goal_handle->get_goal()->target_color;

    geometry_msgs::msg::Pose current_pose = arm_move_group_->getCurrentPose().pose;

    size_t nearest_index = 0;
    double nearest_distance = std::numeric_limits<double>::max();

    for (size_t i = 0; i < target_x.size(); ++i)
    {
      double dx = target_x[i] - current_pose.position.x;
      double dy = target_y[i] - current_pose.position.y;
      double dz = target_z[i] - current_pose.position.z;
      double distance = std::sqrt(dx * dx + dy * dy + dz * dz);

      if (distance < nearest_distance)
      {
        nearest_distance = distance;
        nearest_index = i;
      }
    }

    double x = target_x[nearest_index];
    double y = target_y[nearest_index];
    double z = target_z[nearest_index];

    std::vector<double> gripper_open = {-0.2, 0.2};
    std::vector<double> gripper_closed = {-0.102, 0.102};

    auto result = std::make_shared<arduinobot_msgs::action::ArduinobotTask::Result>();

    std::vector<double> base_joint_goal = {0.0, 0.0, 0.0};


    gripper_move_group_->setStartState(*gripper_move_group_->getCurrentState());
    gripper_move_group_->setJointValueTarget(gripper_open);
    if (!planAndMove(gripper_move_group_)) {
      RCLCPP_ERROR(get_logger(), "Failed to open gripper");
      result->success = false;
      goal_handle->abort(result);
      return;
    }

    arm_move_group_->setStartState(*arm_move_group_->getCurrentState());
    arm_move_group_->setPositionTarget(x, y, z + 0.30, "gripper_tcp");
    if (!planAndMove(arm_move_group_)) {
      RCLCPP_ERROR(get_logger(), "Failed to reach approach pose");
      result->success = false;
      goal_handle->abort(result);
      return;
    }

    arm_move_group_->setStartState(*arm_move_group_->getCurrentState());
    arm_move_group_->setPositionTarget(x, y, z + 0.09, "gripper_tcp");
    if (!planAndMove(arm_move_group_)) {
      RCLCPP_ERROR(get_logger(), "Failed to descend to object");
      result->success = false;
      goal_handle->abort(result);
      return;
    }

    gripper_move_group_->setStartState(*gripper_move_group_->getCurrentState());
    gripper_move_group_->setJointValueTarget(gripper_closed);
    if (!planAndMove(gripper_move_group_)) {
      RCLCPP_ERROR(get_logger(), "Failed to close gripper");
      result->success = false;
      goal_handle->abort(result);
      return;
    }

    arm_move_group_->setStartState(*arm_move_group_->getCurrentState());
    arm_move_group_->setPositionTarget(x, y, z + 0.80, "gripper_tcp");
    if (!planAndMove(arm_move_group_)) {
      RCLCPP_ERROR(get_logger(), "Failed to lift object");
      result->success = false;
      goal_handle->abort(result);
      return;
    }

    auto drop_pose_it = drop_zone_poses_.find(target_color[nearest_index]);
    if (drop_pose_it == drop_zone_poses_.end()) {
      RCLCPP_ERROR(get_logger(), "Unknown drop zone color: %s", target_color[nearest_index].c_str());
      result->success = false;
      goal_handle->abort(result);
      return;
    }
    const auto& drop_pose = drop_pose_it->second;

    arm_move_group_->setStartState(*arm_move_group_->getCurrentState());
    arm_move_group_->setPositionTarget(drop_pose[0], drop_pose[1], drop_pose[2] + 0.72, "gripper_tcp");
    if (!planAndMove(arm_move_group_)) {
      RCLCPP_ERROR(get_logger(), "Failed to reach intermediate zone");
      result->success = false;
      goal_handle->abort(result);
      return;
    }

    arm_move_group_->setStartState(*arm_move_group_->getCurrentState());
    arm_move_group_->setPositionTarget(drop_pose[0], drop_pose[1], drop_pose[2] + 0.32, "gripper_tcp");
    if (!planAndMove(arm_move_group_)) {
      RCLCPP_ERROR(get_logger(), "Failed to reach drop zone");
      result->success = false;
      goal_handle->abort(result);
      return;
    }

    gripper_move_group_->setStartState(*gripper_move_group_->getCurrentState());
    gripper_move_group_->setJointValueTarget(gripper_open);
    if (!planAndMove(gripper_move_group_)) {
      RCLCPP_ERROR(get_logger(), "Failed to release block at drop zone");
      result->success = false;
      goal_handle->abort(result);
      return;
    }

    arm_move_group_->setStartState(*arm_move_group_->getCurrentState());
    arm_move_group_->setJointValueTarget(base_joint_goal);
    if (!planAndMove(arm_move_group_)) {
      RCLCPP_ERROR(get_logger(), "Failed to reach base pose");
      result->success = false;
      goal_handle->abort(result);
      return;
    }

    result->success = true;
    goal_handle->succeed(result);
  }

  void execute(const std::shared_ptr<rclcpp_action::ServerGoalHandle<arduinobot_msgs::action::ArduinobotTask>> goal_handle)
  {
    RCLCPP_INFO(get_logger(), "Executing goal");
    if(!arm_move_group_){
        arm_move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(shared_from_this(), "arm");
    }
    if(!gripper_move_group_){
        gripper_move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(shared_from_this(), "gripper");
    }
    if (goal_handle->get_goal()->task_number == 3) {
        executeDynamicPick(goal_handle);
        return;
    }

    auto result = std::make_shared<arduinobot_msgs::action::ArduinobotTask::Result>();

    if(goal_handle->get_goal()->task_number == 0){
        arm_joint_goal_= {0.0, 0.0, 0.0};
        gripper_joint_goal_= {-0.7, 0.7};
    }else if (goal_handle->get_goal()->task_number == 1){
        arm_joint_goal_ = {-1.14, -0.6, -0.07};
        gripper_joint_goal_ = {0.0, 0.0};
    } else if(goal_handle->get_goal()->task_number == 2){
        arm_joint_goal_ = {-1.57, -0.0, -0.9};
        gripper_joint_goal_ = {0.0, 0.0};
    } else {
        RCLCPP_ERROR(get_logger(), "Invalide Task Number");
        return;
    }

    arm_move_group_->setStartState(*arm_move_group_->getCurrentState());
    gripper_move_group_->setStartState(*gripper_move_group_->getCurrentState());

    bool arm_within_bounds = arm_move_group_->setJointValueTarget(arm_joint_goal_);
    bool gripper_within_bounds = gripper_move_group_->setJointValueTarget(gripper_joint_goal_);
    
    if(!arm_within_bounds && !gripper_within_bounds){
        RCLCPP_ERROR(get_logger(), "Target position out of boundaries");
        return;
    }

    moveit::planning_interface::MoveGroupInterface::Plan arm_plan, gripper_plan;
    bool arm_plan_sucess = (arm_move_group_->plan(arm_plan) == moveit::core::MoveItErrorCode::SUCCESS);
    bool gripper_plan_sucess = (gripper_move_group_->plan(gripper_plan) == moveit::core::MoveItErrorCode::SUCCESS);

    if(arm_plan_sucess && gripper_plan_sucess){
        arm_move_group_->move();
        gripper_move_group_->move();
    } else {
        RCLCPP_ERROR(get_logger(),"One or more planner failed");
        return;
    }

    result->success = true;
    goal_handle->succeed(result);

  }
};
}  // namespace arduinobot_remote

RCLCPP_COMPONENTS_REGISTER_NODE(arduinobot_remote::TaskServer)