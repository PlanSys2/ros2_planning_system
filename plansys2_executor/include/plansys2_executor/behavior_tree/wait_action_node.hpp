// Copyright 2020 Intelligent Robotics Lab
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

#ifndef PLANSYS2_EXECUTOR__BEHAVIOR_TREE__WAIT_ACTION_NODE_HPP_
#define PLANSYS2_EXECUTOR__BEHAVIOR_TREE__WAIT_ACTION_NODE_HPP_

#include <map>
#include <string>
#include <memory>


#include "behaviortree_cpp/action_node.h"

#include "plansys2_executor/ActionExecutor.hpp"
#include "plansys2_executor/BTBuilder.hpp"

#include "plansys2_executor/behavior_tree/execute_action_node.hpp"
#include "plansys2_executor/ExecutionTrace.hpp"

namespace plansys2
{

/**
 * @class plansys2::WaitAction
 * @brief BehaviorTree node that waits for a specified action to complete.
 */
class WaitAction : public BT::ActionNodeBase
{
public:
  /**
   * @brief Constructor for the WaitAction node.
   *
   * @param[in] xml_tag_name Name of the XML tag for this node in the BT definition.
   * @param[in] conf Node configuration including the blackboard.
   */
  WaitAction(const std::string & xml_tag_name, const BT::NodeConfig & conf);

  /**
   * @brief Halt method (required by the BT framework).
   */
  void halt() {}

  /**
   * @brief Main execution method for the BT node.
   *
   * @return BT::NodeStatus Status of tick execution
   */
  BT::NodeStatus tick() override;

  /**
   * @brief Creates list of BT ports
   * @return BT::PortsList Containing basic ports along with node-specific ports
   */
  static BT::PortsList providedPorts()
  {
    return BT::PortsList(
      {
        BT::InputPort<std::string>("action", "Action to be executed"),
      });
  }

private:
  std::shared_ptr<std::map<std::string, ActionExecutionInfo>> action_map_;
  Graph::Ptr action_graph_;
  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  bool relaxed_timing_ {true};
  std::shared_ptr<ExecutionTrace> trace_;  // Null outside an executor
  bool waiting_reported_ {false};  // Its wait, once
};

/**
 * @class plansys2::WaitActionStart
 * @brief Waits for the start of an action: for its at start effects to be applied.
 */
class WaitActionStart : public BT::ActionNodeBase
{
public:
  WaitActionStart(const std::string & xml_tag_name, const BT::NodeConfig & conf);

  void halt() {}
  BT::NodeStatus tick() override;

  static BT::PortsList providedPorts()
  {
    return BT::PortsList({BT::InputPort<std::string>("action", "Action whose start is awaited")});
  }

private:
  std::shared_ptr<std::map<std::string, ActionExecutionInfo>> action_map_;
};

}  // namespace plansys2

#endif  // PLANSYS2_EXECUTOR__BEHAVIOR_TREE__WAIT_ACTION_NODE_HPP_
