// Copyright 2019 Intelligent Robotics Lab
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <optional>
#include <filesystem>
#include <iomanip>
#include <algorithm>
#include <string>
#include <sstream>
#include <vector>
#include <memory>
#include <chrono>

#include "behaviortree_cpp/json_export.h"
#include "behaviortree_cpp/utils/shared_library.h"
#include "std_msgs/msg/header.hpp"
#include "plansys2_bt_actions/BTAction.hpp"
#include "plansys2_bt_actions/BTUtils.hpp"
#include "plansys2_bt_actions/JSONUtils.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "lifecycle_msgs/msg/transition.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace plansys2
{

BTAction::BTAction(const std::string & action)
: BTAction(action, rclcpp::NodeOptions())
{
}

BTAction::BTAction(const rclcpp::NodeOptions & options)
: BTAction("default", options)
{
  // bt_action_node configures the action right after creating it, and the executor activates
  // it when a plan needs it. Nobody does the first step for a component: it does it itself,
  // once, as soon as the container spins
  configure_timer_ = create_wall_timer(
    std::chrono::milliseconds(100), [this]() {
      configure_timer_->cancel();
      const auto & state = trigger_transition(
        lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);
      if (state.id() != lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE) {
        RCLCPP_ERROR(
          get_logger(), "The BTAction component failed to configure and is %s: it will not run "
          "any action. Check its parameters (action_name, bt_xml_file, plugins)",
          state.label().c_str());
      } else if (bt_xml_file_.empty()) {
        // It configures without it, and only fails later, when a plan activates it
        RCLCPP_ERROR(get_logger(), "bt_xml_file is not set: the BTAction cannot run its action");
      }
    });
}

BTAction::BTAction(const std::string & action, const rclcpp::NodeOptions & options)
: ActionExecutorClient(action, options)
{
  declare_parameter<std::string>("bt_xml_file", "");
  declare_parameter<std::vector<std::string>>("plugins", std::vector<std::string>({}));
  declare_parameter<bool>("bt_file_logging", false);
  declare_parameter<bool>("bt_minitrace_logging", false);
  declare_parameter<bool>("enable_groot_monitoring", false);
  declare_parameter<int>("server_port", -1);
  declare_parameter<int>("server_timeout", 5000);
  declare_parameter<int>("wait_for_service_timeout", 1000);
}

BTAction::BTAction(const std::string & action, BT::Blackboard::Ptr parent)
: BTAction(action)
{
  parent_blackboard_ = parent;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
BTAction::on_configure(const rclcpp_lifecycle::State & previous_state)
{
  get_parameter("action_name", action_);
  get_parameter("bt_xml_file", bt_xml_file_);

  RCLCPP_INFO_STREAM(get_logger(), "action_name: [" << action_ << "]");
  RCLCPP_INFO_STREAM(get_logger(), "bt_xml_file: [" << bt_xml_file_ << "]");

  auto plugin_lib_names = get_parameter("plugins").as_string_array();
  for (auto plugin : plugin_lib_names) {
    RCLCPP_INFO_STREAM(get_logger(), "plugin: [" << plugin << "]");
  }

  // First, as it reads rate: bt_loop_duration_ comes from it
  auto ret = ActionExecutorClient::on_configure(previous_state);
  if (ret != rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS) {
    return ret;
  }

  int default_server_timeout = 0;
  get_parameter("server_timeout", default_server_timeout);
  default_server_timeout_ = std::chrono::milliseconds(default_server_timeout);
  int wait_for_service_timeout = 0;
  get_parameter("wait_for_service_timeout", wait_for_service_timeout);
  wait_for_service_timeout_ = std::chrono::milliseconds(wait_for_service_timeout);
  bt_loop_duration_ = std::chrono::duration_cast<std::chrono::milliseconds>(period_);

  BT::SharedLibrary loader;

  for (auto plugin : plugin_lib_names) {
    factory_.registerFromPlugin(loader.getOSName(plugin));
  }

  // Create the blackboard that will be shared by all of the nodes in the tree, and with other
  // BTActions through the parent, if given
  blackboard_ = parent_blackboard_ ? BT::Blackboard::create(parent_blackboard_) :
    BT::Blackboard::create();

  // Put items in the blackboard
  // The blackboard (and the BT nodes that copy this pointer) are owned by this node,
  // so they get a non-owning pointer to it: an owning one would keep the node alive
  // forever (#427)
  auto node = rclcpp_lifecycle::LifecycleNode::SharedPtr(
    rclcpp_lifecycle::LifecycleNode::SharedPtr(), this);
  blackboard_->set<rclcpp_lifecycle::LifecycleNode::SharedPtr>("node", node);
  blackboard_->set<std::chrono::milliseconds>("server_timeout", default_server_timeout_);
  blackboard_->set<std::chrono::milliseconds>(
    "wait_for_service_timeout", wait_for_service_timeout_);
  blackboard_->set<std::chrono::milliseconds>("bt_loop_duration", bt_loop_duration_);

  return ret;
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
BTAction::on_cleanup(const rclcpp_lifecycle::State & previous_state)
{
  plugin_list_.clear();
  blackboard_.reset();
  return ActionExecutorClient::on_cleanup(previous_state);
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
BTAction::on_activate(const rclcpp_lifecycle::State & previous_state)
{
  // If a new tree is created, than the Groot2 Publisher must be destroyed
  reset_groot_monitor();

  // Nothing of the previous activation: its message, its progress
  blackboard_->set<std::string>("out_msg", "");
  blackboard_->set<float>("completion", 0.0f);

  try {
    tree_ = factory_.createTreeFromFile(bt_xml_file_, blackboard_);
  } catch (const std::exception & ex) {
    RCLCPP_ERROR_STREAM(
      get_logger(),
      "Failed to create BT with exception: " << ex.what());
    RCLCPP_ERROR(get_logger(), "Transition to activate failed");
    return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::FAILURE;
  }

  for (size_t i = 0; i < get_arguments().size(); i++) {
    auto arg = get_arguments()[i];
    RCLCPP_DEBUG_STREAM(
      get_logger(),
      "Setting arg" << i << " [" << arg << "]");
    std::string argname = "arg" + std::to_string(i);
    blackboard_->set(argname, arg);
  }

  if (get_parameter("bt_file_logging").as_bool() ||
    get_parameter("bt_minitrace_logging").as_bool())
  {
    // In the temporary directory, one file per execution: two in the same second do not mix
    const auto dir = std::filesystem::temp_directory_path() / "plansys2" /
      std::filesystem::path(get_node_base_interface()->get_fully_qualified_name()).relative_path();
    std::filesystem::create_directories(dir);

    const auto now = std::chrono::system_clock::now();
    auto now_time_t = std::chrono::system_clock::to_time_t(now);
    const auto millis = std::chrono::duration_cast<std::chrono::milliseconds>(
      now.time_since_epoch()).count() % 1000;
    std::tm local_time {};
    localtime_r(&now_time_t, &local_time);  // localtime is not thread safe
    std::stringstream filename;
    filename << (dir / "bt_trace_").string();
    filename << std::put_time(&local_time, "%Y_%m_%d__%H_%M_%S") << "_" <<
      std::setw(3) << std::setfill('0') << millis;

    if (get_parameter("bt_file_logging").as_bool()) {
      std::string filename_extension = filename.str() + ".btlog";
      RCLCPP_INFO_STREAM(
        get_logger(),
        "Logging to file: " << filename_extension);
      bt_file_logger_ =
        std::make_unique<BT::FileLogger2>(tree_, filename_extension.c_str());
    }

    if (get_parameter("bt_minitrace_logging").as_bool()) {
      std::string filename_extension = filename.str() + ".json";
      RCLCPP_INFO_STREAM(
        get_logger(),
        "Logging to file: " << filename_extension);
      bt_minitrace_logger_ =
        std::make_unique<BT::MinitraceLogger>(tree_, filename_extension.c_str());
    }
  }

  bool enable_groot_monitoring = get_parameter("enable_groot_monitoring").as_bool();
  int server_port = get_parameter("server_port").as_int();
  if (enable_groot_monitoring) {
    if (server_port <= 0) {
      RCLCPP_WARN(get_logger(), "Groot2 monitoring port not provided, disabling it");
    } else {
      RCLCPP_INFO(get_logger(), "Enabling Groot2 monitoring on port: %d", server_port);
      add_groot_monitoring(&tree_, server_port);
    }
  }

  // Count leaf action nodes so we can track tree-level completion
  total_action_nodes_ = 0;
  tree_.applyVisitor(
    [this](BT::TreeNode * node) {
      if (node->type() == BT::NodeType::ACTION) {
        total_action_nodes_++;
      }
    });
  if (total_action_nodes_ == 0) {
    total_action_nodes_ = 1;  // avoid division by zero for trivial trees
  }

  finished_ = false;
  blackboard_->set<float>("completion", 0.0f);  // current node writes its local progress here
  return ActionExecutorClient::on_activate(previous_state);
}

rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn
BTAction::on_deactivate(const rclcpp_lifecycle::State & previous_state)
{
  bt_minitrace_logger_.reset();
  bt_file_logger_.reset();
  tree_.haltTree();
  reset_groot_monitor();

  return ActionExecutorClient::on_deactivate(previous_state);
}

void BTAction::do_work()
{
  if (!finished_) {
    BT::NodeStatus result = BT::NodeStatus::FAILURE;
    // An exception ends the action once: there is no result to look at
    try {
      result = tree_.rootNode()->executeTick();
    } catch (const BT::LogicError & e) {
      RCLCPP_ERROR_STREAM(get_logger(), e.what());
      finished_ = true;
      finish(false, 0.0, "BTAction behavior tree threw a BT::LogicError");
      return;
    } catch (const BT::RuntimeError & e) {
      RCLCPP_ERROR_STREAM(get_logger(), e.what());
      finished_ = true;
      finish(false, 0.0, "BTAction behavior tree threw a BT::RuntimeError");
      return;
    } catch (const std::exception & e) {
      RCLCPP_ERROR_STREAM(get_logger(), e.what());
      finished_ = true;
      finish(false, 0.0, "BTAction behavior tree threw an exception");
      return;
    }

    std::string out_msg;
    if (!blackboard_->get("out_msg", out_msg)) {
      out_msg = "";
    }

    switch (result) {
      case BT::NodeStatus::SUCCESS:
        finish(true, 1.0,
          out_msg.empty() ? "BTAction behavior tree returned SUCCESS" : out_msg);
        finished_ = true;
        break;
      case BT::NodeStatus::RUNNING:
        {
        // Count how many action nodes have already completed
          int completed_nodes = 0;
          tree_.applyVisitor(
            [&completed_nodes](BT::TreeNode * node) {
              if (node->type() == BT::NodeType::ACTION &&
              node->status() == BT::NodeStatus::SUCCESS)
              {
                completed_nodes++;
              }
          });

        // Read the currently-running node's local progress (0→1), written by each BT node
          float node_completion = 0.0f;
          (void)blackboard_->get<float>("completion", node_completion);

        // Overall: (fully-done nodes + fraction of current node) / total nodes
          float overall = (static_cast<float>(completed_nodes) + node_completion) /
            static_cast<float>(total_action_nodes_);
          send_feedback(overall,
            out_msg.empty() ? "BTAction behavior tree returned RUNNING" : out_msg);
          break;
        }
      case BT::NodeStatus::FAILURE:
        finish(false, 1.0,
          out_msg.empty() ? "BTAction behavior tree returned FAILURE" : out_msg);
        finished_ = true;
        break;
      case BT::NodeStatus::IDLE:
      case BT::NodeStatus::SKIPPED:
        break;
    }
  }
}

void BTAction::add_groot_monitoring(BT::Tree * tree, uint16_t server_port)
{
  // This logger publish status changes using Groot2
  groot_monitor_ = std::make_unique<BT::Groot2Publisher>(*tree, server_port);

  // Register common types JSON definitions
  BT::RegisterJsonDefinition<builtin_interfaces::msg::Time>();
  BT::RegisterJsonDefinition<std_msgs::msg::Header>();
}

void BTAction::reset_groot_monitor()
{
  if (groot_monitor_) {
    groot_monitor_.reset();
  }
}

}  // namespace plansys2

// Loadable in a component container: one DDS participant for several nodes
RCLCPP_COMPONENTS_REGISTER_NODE(plansys2::BTAction)
