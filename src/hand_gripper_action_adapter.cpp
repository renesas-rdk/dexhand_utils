// ********************************************************************************************************************
// Copyright [2025] Renesas Electronics Corporation and/or its licensors. All Rights Reserved.
//
// The contents of this file (the "contents") are proprietary and confidential to Renesas Electronics Corporation
// and/or its licensors ("Renesas") and subject to statutory and contractual protections.
//
// Unless otherwise expressly agreed in writing between Renesas and you: 1) you may not use, copy, modify, distribute,
// display, or perform the contents; 2) you may not use any name or mark of Renesas for advertising or publicity
// purposes or in connection with your use of the contents; 3) RENESAS MAKES NO WARRANTY OR REPRESENTATIONS ABOUT THE
// SUITABILITY OF THE CONTENTS FOR ANY PURPOSE; THE CONTENTS ARE PROVIDED "AS IS" WITHOUT ANY EXPRESS OR IMPLIED
// WARRANTY, INCLUDING THE IMPLIED WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE, AND
// NON-INFRINGEMENT; AND 4) RENESAS SHALL NOT BE LIABLE FOR ANY DIRECT, INDIRECT, SPECIAL, OR CONSEQUENTIAL DAMAGES,
// INCLUDING DAMAGES RESULTING FROM LOSS OF USE, DATA, OR PROJECTS, WHETHER IN AN ACTION OF CONTRACT OR TORT, ARISING
// OUT OF OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THE CONTENTS. Third-party contents included in this file may
// be subject to different terms.
// ********************************************************************************************************************

#include <algorithm>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <chrono>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "control_msgs/action/parallel_gripper_command.hpp"
#include "control_msgs/msg/gripper_command.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "yaml-cpp/yaml.h"

using namespace std::chrono_literals;

struct GripperMapping
{
  double gripper_width;
  std::vector<double> joint_positions;
};

class HandGripperActionAdapter : public rclcpp::Node
{
public:
  using ParallelGripperCommand = control_msgs::action::ParallelGripperCommand;
  using GoalHandleParallelGripperCommand = rclcpp_action::ServerGoalHandle<ParallelGripperCommand>;

  explicit HandGripperActionAdapter(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("hand_gripper_action_adapter", options)
  {
    // Declare parameters with default values
    this->declare_parameter("action_server_name", "hand_gripper_cmd");
    this->declare_parameter("gripper_command_topic", "hand_gripper_command");
    this->declare_parameter("position_controller_topic", "/dexhand_position_controller/commands");
    this->declare_parameter("mapping_config_file", "gripper_joint_mapping_3finger.yaml");
    this->declare_parameter("max_width_topic", "gripper_max_width");
    this->declare_parameter("execution_duration", 2.0);  // Hands need more time than grippers

    // Get parameters
    action_server_name_ = this->get_parameter("action_server_name").as_string();
    gripper_command_topic_ = this->get_parameter("gripper_command_topic").as_string();
    position_controller_topic_ = this->get_parameter("position_controller_topic").as_string();
    mapping_config_file_ = this->get_parameter("mapping_config_file").as_string();
    max_width_topic_ = this->get_parameter("max_width_topic").as_string();
    execution_duration_ = this->get_parameter("execution_duration").as_double();

    // Load gripper-to-joint mapping from YAML file
    if (!load_gripper_mapping()) {
      RCLCPP_ERROR(this->get_logger(), "Failed to load gripper mapping configuration");
      return;
    }

    // Create action server
    action_server_ = rclcpp_action::create_server<ParallelGripperCommand>(
      this, action_server_name_,
      std::bind(
        &HandGripperActionAdapter::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&HandGripperActionAdapter::handle_cancel, this, std::placeholders::_1),
      std::bind(&HandGripperActionAdapter::handle_accepted, this, std::placeholders::_1));

    // Create publisher for position commands
    position_command_pub_ =
      this->create_publisher<std_msgs::msg::Float64MultiArray>(position_controller_topic_, 10);

    auto max_width_qos = rclcpp::QoS(1).transient_local().reliable();
    max_width_pub_ =
      this->create_publisher<std_msgs::msg::Float64>(max_width_topic_, max_width_qos);
    publish_max_width(max_gripper_width_);

    // Create subscriber for simple gripper commands
    gripper_command_sub_ = this->create_subscription<control_msgs::msg::GripperCommand>(
      gripper_command_topic_, 10,
      std::bind(&HandGripperActionAdapter::gripper_command_callback, this, std::placeholders::_1));

    // Create subscriber for runtime gripper-mapping hot-reload requests.
    // transient_local so a late-joining subscriber latches the latest mapping
    // published by object_gripper_mapping_setter (which uses the same QoS).
    auto mapping_qos = rclcpp::QoS(1).transient_local().reliable();
    mapping_request_sub_ = this->create_subscription<std_msgs::msg::String>(
      "gripper_mapping_request", mapping_qos,
      std::bind(&HandGripperActionAdapter::mapping_request_callback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "Hand Gripper Action Adapter initialized");
    RCLCPP_INFO(this->get_logger(), "Action server: %s", action_server_name_.c_str());
    RCLCPP_INFO(this->get_logger(), "Gripper command topic: %s", gripper_command_topic_.c_str());
    RCLCPP_INFO(
      this->get_logger(), "Position controller topic: %s", position_controller_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "Max width topic: %s", max_width_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "Max gripper width: %.4f m", max_gripper_width_);
    RCLCPP_INFO(this->get_logger(), "Execution duration: %.1f seconds", execution_duration_);
    RCLCPP_INFO(this->get_logger(), "Loaded %zu gripper mapping points", gripper_mappings_.size());
  }

private:
  bool load_gripper_mapping()
  {
    try {
      // Get the path to the config file
      std::string package_share_directory =
        ament_index_cpp::get_package_share_directory("dexhand_utils");
      std::string config_path = package_share_directory + "/config/" + mapping_config_file_;

      RCLCPP_INFO(this->get_logger(), "Loading gripper mapping from: %s", config_path.c_str());

      YAML::Node config = YAML::LoadFile(config_path);

      if (!config["gripper_joint_mapping"]) {
        RCLCPP_ERROR(this->get_logger(), "Missing 'gripper_joint_mapping' in config file");
        return false;
      }

      const auto & mappings = config["gripper_joint_mapping"];
      gripper_mappings_.clear();

      for (const auto & mapping : mappings) {
        GripperMapping gm;
        gm.gripper_width = mapping["gripper_width"].as<double>();

        if (!mapping["joint_positions"] || !mapping["joint_positions"].IsSequence()) {
          RCLCPP_ERROR(
            this->get_logger(), "Invalid joint_positions for gripper_width: %f", gm.gripper_width);
          return false;
        }

        for (const auto & pos : mapping["joint_positions"]) {
          gm.joint_positions.push_back(pos.as<double>());
        }

        // Validate that we have exactly 6 joint positions
        if (gm.joint_positions.size() != 6) {
          RCLCPP_ERROR(
            this->get_logger(), "Expected 6 joint positions, got %zu for gripper_width: %f",
            gm.joint_positions.size(), gm.gripper_width);
          return false;
        }

        gripper_mappings_.push_back(gm);

        RCLCPP_DEBUG(
          this->get_logger(),
          "Loaded mapping: width=%.3f, joints=[%.3f, %.3f, %.3f, %.3f, %.3f, %.3f]",
          gm.gripper_width, gm.joint_positions[0], gm.joint_positions[1], gm.joint_positions[2],
          gm.joint_positions[3], gm.joint_positions[4], gm.joint_positions[5]);
      }

      // Sort mappings by gripper width for interpolation
      std::sort(
        gripper_mappings_.begin(), gripper_mappings_.end(),
        [](const GripperMapping & a, const GripperMapping & b) {
          return a.gripper_width < b.gripper_width;
        });

      // Set max gripper width from the last mapping
      if (!gripper_mappings_.empty()) {
        max_gripper_width_ = gripper_mappings_.back().gripper_width;
      } else {
        RCLCPP_ERROR(this->get_logger(), "No gripper mappings loaded");
        return false;
      }

      return true;

    } catch (const std::exception & e) {
      RCLCPP_ERROR(this->get_logger(), "Exception loading gripper mapping: %s", e.what());
      return false;
    }
  }

  std::vector<double> interpolate_joint_positions(double gripper_width)
  {
    // Guard against concurrent mutation from mapping_request_callback hot-reloads.
    std::lock_guard<std::mutex> lock(mappings_mutex_);

    // Clamp gripper width to valid range
    gripper_width = std::clamp(gripper_width, 0.0, max_gripper_width_);

    // Find the appropriate mapping points for interpolation
    if (gripper_width <= gripper_mappings_.front().gripper_width) {
      return gripper_mappings_.front().joint_positions;
    }

    if (gripper_width >= gripper_mappings_.back().gripper_width) {
      return gripper_mappings_.back().joint_positions;
    }

    // Find the two mapping points to interpolate between
    for (size_t i = 0; i < gripper_mappings_.size() - 1; ++i) {
      if (
        gripper_width >= gripper_mappings_[i].gripper_width &&
        gripper_width <= gripper_mappings_[i + 1].gripper_width) {
        const auto & lower = gripper_mappings_[i];
        const auto & upper = gripper_mappings_[i + 1];

        // Linear interpolation
        double alpha =
          (gripper_width - lower.gripper_width) / (upper.gripper_width - lower.gripper_width);

        std::vector<double> interpolated_positions(6);
        for (size_t j = 0; j < 6; ++j) {
          interpolated_positions[j] = lower.joint_positions[j] +
                                      alpha * (upper.joint_positions[j] - lower.joint_positions[j]);
        }

        return interpolated_positions;
      }
    }

    // Fallback (should not reach here)
    return gripper_mappings_.front().joint_positions;
  }

  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const ParallelGripperCommand::Goal> goal)
  {
    (void)uuid;

    RCLCPP_INFO(this->get_logger(), "Received hand gripper goal request");

    // Extract position from JointState command (assume single position value)
    double goal_position = 0.0;
    double goal_effort = 0.0;

    if (!goal->command.position.empty()) {
      goal_position = goal->command.position[0];
    }
    if (!goal->command.effort.empty()) {
      goal_effort = goal->command.effort[0];
    }

    RCLCPP_INFO(
      this->get_logger(), "Goal position: %.4f m, max_effort: %.2f N", goal_position, goal_effort);

    // Validate goal parameters (snapshot max_gripper_width_ under lock since
    // it can be mutated by mapping_request_callback hot-reloads).
    double current_max_width;
    {
      std::lock_guard<std::mutex> lock(mappings_mutex_);
      current_max_width = max_gripper_width_;
    }
    if (goal_position < 0.0 || goal_position > current_max_width) {
      RCLCPP_WARN(
        this->get_logger(), "Invalid gripper position: %.4f m. Valid range: [0.0, %.4f]",
        goal_position, current_max_width);
      return rclcpp_action::GoalResponse::REJECT;
    }

    if (goal_effort < 0.0) {
      RCLCPP_WARN(this->get_logger(), "Invalid max_effort: %.2f N. Must be >= 0.0", goal_effort);
      return rclcpp_action::GoalResponse::REJECT;
    }

    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(
    const std::shared_ptr<GoalHandleParallelGripperCommand> goal_handle)
  {
    RCLCPP_INFO(this->get_logger(), "Received request to cancel hand gripper goal");
    (void)goal_handle;
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandleParallelGripperCommand> goal_handle)
  {
    // Execute the goal in a separate thread
    std::thread{
      std::bind(&HandGripperActionAdapter::execute, this, std::placeholders::_1), goal_handle}
      .detach();
  }

  void gripper_command_callback(const control_msgs::msg::GripperCommand::SharedPtr msg)
  {
    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "Received simple hand gripper command: position=%.4f, max_effort=%.2f", msg->position,
      msg->max_effort);

    // Validate command parameters (snapshot max_gripper_width_ under lock
    // since it can be mutated by mapping_request_callback hot-reloads;
    // release before calling send_position_command, which locks internally).
    double current_max_width;
    {
      std::lock_guard<std::mutex> lock(mappings_mutex_);
      current_max_width = max_gripper_width_;
    }
    if (msg->position < 0.0 || msg->position > current_max_width) {
      RCLCPP_WARN(
        this->get_logger(), "Invalid gripper position: %.4f m. Valid range: [0.0, %.4f]",
        msg->position, current_max_width);
      return;
    }

    if (msg->max_effort < 0.0) {
      RCLCPP_WARN(
        this->get_logger(), "Invalid max_effort: %.2f N. Must be >= 0.0", msg->max_effort);
      return;
    }

    // Send position command directly (no action feedback needed for simple commands)
    send_position_command(msg->position);
  }

  // Hot-reload the gripper-to-joint mapping at runtime. The message payload
  // is the YAML filename relative to `dexhand_utils/config/` (same format as
  // the `mapping_config_file` launch parameter). On parse failure the
  // previous mapping is restored so the adapter stays in a usable state.
  void mapping_request_callback(const std_msgs::msg::String::SharedPtr msg)
  {
    if (msg->data.empty()) {
      RCLCPP_WARN(this->get_logger(), "Received empty gripper_mapping_request; ignoring.");
      return;
    }

    const std::string new_file = msg->data;
    double new_max_width = 0.0;

    {
      std::lock_guard<std::mutex> lock(mappings_mutex_);
      if (new_file == mapping_config_file_) {
        RCLCPP_DEBUG(
          this->get_logger(), "Mapping request '%s' matches current; skipping reload.",
          new_file.c_str());
        return;
      }
      const std::string previous_file = mapping_config_file_;
      mapping_config_file_ = new_file;
      if (!load_gripper_mapping()) {
        RCLCPP_ERROR(
          this->get_logger(), "Failed to hot-reload gripper mapping '%s'; reverting to '%s'.",
          new_file.c_str(), previous_file.c_str());
        mapping_config_file_ = previous_file;
        (void)load_gripper_mapping();
        return;
      }
      new_max_width = max_gripper_width_;
    }

    publish_max_width(new_max_width);
    RCLCPP_INFO(
      this->get_logger(), "Hot-reloaded gripper mapping: '%s' (max_width=%.4f m)", new_file.c_str(),
      new_max_width);
  }

  void publish_max_width(double max_width)
  {
    auto msg = std_msgs::msg::Float64();
    msg.data = max_width;
    max_width_pub_->publish(msg);
  }

  void send_position_command(double gripper_width)
  {
    // Convert gripper width to 6-joint hand positions using interpolation
    std::vector<double> joint_positions = interpolate_joint_positions(gripper_width);

    // Create and publish position command
    auto position_cmd = std_msgs::msg::Float64MultiArray();
    position_cmd.data = joint_positions;

    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "Sending hand position commands for gripper width %.4f: [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f]",
      gripper_width, joint_positions[0], joint_positions[1], joint_positions[2], joint_positions[3],
      joint_positions[4], joint_positions[5]);

    position_command_pub_->publish(position_cmd);
  }

  void execute(const std::shared_ptr<GoalHandleParallelGripperCommand> goal_handle)
  {
    RCLCPP_INFO(this->get_logger(), "Executing hand gripper goal");

    const auto goal = goal_handle->get_goal();
    auto feedback = std::make_shared<ParallelGripperCommand::Feedback>();
    auto result = std::make_shared<ParallelGripperCommand::Result>();

    // Extract position from JointState command
    double goal_position = 0.0;
    if (!goal->command.position.empty()) {
      goal_position = goal->command.position[0];
    }

    // Send position command using shared function
    send_position_command(goal_position);

    // Mock execution with configurable duration and periodic feedback
    auto start_time = this->now();
    rclcpp::Rate rate(10);          // 10 Hz feedback rate
    double current_position = 0.0;  // Start from closed position

    while (rclcpp::ok()) {
      // Check if goal was canceled
      if (goal_handle->is_canceling()) {
        RCLCPP_INFO(this->get_logger(), "Goal canceled");
        result->state.position = {current_position};
        result->state.effort = {0.0};
        result->stalled = false;
        result->reached_goal = false;
        goal_handle->canceled(result);
        return;
      }

      // Calculate progress (linear interpolation)
      double elapsed_time = (this->now() - start_time).seconds();
      double progress = std::min(elapsed_time / execution_duration_, 1.0);
      current_position = progress * goal_position;

      // Update feedback (using JointState structure)
      feedback->state.position = {current_position};
      feedback->state.effort = {0.0};  // Mock effort feedback
      bool reached_goal = (progress >= 1.0);

      goal_handle->publish_feedback(feedback);

      // Check if goal is reached
      if (reached_goal) {
        RCLCPP_INFO(this->get_logger(), "Goal reached successfully");
        result->state.position = {goal_position};
        result->state.effort = {0.0};
        result->stalled = false;
        result->reached_goal = true;
        goal_handle->succeed(result);
        return;
      }

      rate.sleep();
    }
  }

  // ROS 2 interfaces
  rclcpp_action::Server<ParallelGripperCommand>::SharedPtr action_server_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr position_command_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr max_width_pub_;
  rclcpp::Subscription<control_msgs::msg::GripperCommand>::SharedPtr gripper_command_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr mapping_request_sub_;

  // Parameters
  std::string action_server_name_;
  std::string gripper_command_topic_;
  std::string position_controller_topic_;
  std::string mapping_config_file_;
  std::string max_width_topic_;
  double execution_duration_;
  double max_gripper_width_;

  // Gripper mapping data. Guarded by mappings_mutex_ because
  // mapping_request_callback can rebuild it concurrently with
  // interpolate_joint_positions / handle_goal / gripper_command_callback.
  std::mutex mappings_mutex_;
  std::vector<GripperMapping> gripper_mappings_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<HandGripperActionAdapter>();

  RCLCPP_INFO(node->get_logger(), "Starting Hand Gripper Action Adapter node");

  rclcpp::spin(node);

  rclcpp::shutdown();
  return 0;
}
