// Copyright 2025 Intelligent Robotics Lab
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

#ifndef PLANSYS2_EXECUTOR__BT_BUILDER_PLUGINS__HTN_BT_BUILDER_HPP_
#define PLANSYS2_EXECUTOR__BT_BUILDER_PLUGINS__HTN_BT_BUILDER_HPP_

#include <map>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "plansys2_executor/BTBuilder.hpp"
#include "plansys2_msgs/msg/plan.hpp"

namespace plansys2
{

/**
 * @class plansys2::HTNBTBuilder
 * @brief The behavior tree of a hierarchical (HTN) plan, as HDDL executes it.
 *
 * The tree is the decomposition of the plan (Plan.tasks), not a graph of its actions:
 * - every task is a node, named after the task and its method, that succeeds when all of its
 *   subtasks have, and fails, and fails those above it, when one of them fails;
 * - the precondition of its method is checked (CheckMethodPrecondition) when the plan applied
 *   it (PlanTask.applied: once the actions that end by then have ended, and among those that
 *   start or end at that very time where the plan says), and before its subtasks run: if the world is no longer as when the plan was made, the task fails there,
 *   before any of its actions start;
 * - the subtasks of a method run in the order the method gives them: one after another where
 *   it orders them all, at once where it does not;
 * - the actions are the leaves (the action template of the executor), each waiting for those
 *   that end before it starts in the plan: what the order of the methods leaves open is done as
 *   the planner found it, at once where the plan has times that overlap.
 *
 * A plan that replaces another has actions that started, or ended, before it arrived. They are
 * not what the plan says if something that has not taken place comes before them in the plan
 * and interferes with them, or if two that ended and interfere did so in the other order: the
 * plan is stale, and there is no tree for it.
 *
 * It needs a plan with its decomposition (an HDDL planner, such as Klimax), and the executor
 * uses it in HDDL mode only.
 */
class HTNBTBuilder : public BTBuilder
{
public:
  HTNBTBuilder() = default;

  void initialize(
    const std::string & bt_action_1 = "", const std::string & bt_action_2 = "",
    int precision = 3) override;
  std::string get_tree(const plansys2_msgs::msg::Plan & current_plan) override;
  plansys2::Graph::Ptr get_graph() override {return nullptr;}
  bool propagate(plansys2::Graph::Ptr) override {return true;}
  std::string get_dotgraph(
    std::shared_ptr<std::map<std::string, ActionExecutionInfo>> action_map,
    bool enable_legend = false, bool enable_print_graph = false) override;

  /// @brief The facts a happening of the plan (the start or the end of an action, the check
  /// of a method) reads and writes: "name arg1 arg2", or the bare name for all of its facts.
  struct Facts
  {
    std::set<std::string> reads;
    std::set<std::string> writes;
    bool unknown = false;  ///< Nothing is known of it: it may read and write anything

    /// @brief Whether the order of the two matters: one writes what the other reads or writes.
    bool interferes(const Facts & other) const;
  };

  /// @brief The facts of the start and of the end of each action of the plan, instead of
  /// those read from the actions the executor gave. Without either, nothing is known of them
  /// and every two happenings are taken to interfere.
  void set_item_facts(std::vector<std::pair<Facts, Facts>> facts) {given_facts_ = std::move(facts);}

  /// @brief The facts in a condition (all read) or in an effect (all written).
  static Facts facts_of(const plansys2_msgs::msg::Tree & tree, bool effect);

  /// @brief Whether the subtasks of a method are totally ordered by `ordering` (pairs, one
  /// after the other), and in which order.
  static std::optional<std::vector<size_t>> total_order(
    size_t subtasks, const std::vector<uint32_t> & ordering);

protected:
  // Whether the method of a task is checked in the tree (CheckMethodPrecondition)
  bool checked_in_tree(const plansys2_msgs::msg::PlanTask & task) const;
  // The tasks whose method checks an action waits for (WaitMethodCheck)
  std::vector<std::string> checks_before(size_t item) const;
  // Whether a precondition holds in the state the plan starts from (initial_state)
  bool holds_initially(const std::string & precondition) const;
  std::string task_xml(const std::string & id, int depth) const;
  std::string action_xml(size_t item, int depth) const;
  std::string waits_xml(const std::vector<size_t> & items, int depth) const;
  // The actions that end by `time`, but for those that end before another of them starts
  // (that one waits for them already); `item` itself left out
  std::vector<size_t> ended_by(double time, size_t item) const;
  // Whether an action had started, and had ended, when the method of a task was applied: by
  // their times, and at the same time as the plan says (PlanTask.applied_after_start_of,
  // applied_before_end_of)
  bool started_before(const plansys2_msgs::msg::PlanTask & task, size_t item) const;
  bool ended_before(const plansys2_msgs::msg::PlanTask & task, size_t item) const;
  // The actions the check of a method waits for: those that had ended, pruned as in ended_by
  std::vector<size_t> ended_before(const plansys2_msgs::msg::PlanTask & task) const;
  // `items` but for those that end before another of them starts
  std::vector<size_t> last_of(const std::vector<size_t> & items) const;

  std::string bt_action_;
  plansys2_msgs::msg::Plan plan_;
  std::map<std::string, const plansys2_msgs::msg::PlanTask *> tasks_;
  std::vector<std::vector<size_t>> waits_;  // per item: the items it waits for
  std::vector<std::vector<std::string>> checks_;  // per item: the method checks it waits for
  // What the plan orders by its times and the tree would not: happenings of actions that
  // overlap, and checks of methods applied while an action runs. Only if they interfere
  void order_what_interferes();
  bool ends_before(size_t j, size_t i) const;  // j ends by the start of i
  std::optional<std::vector<std::pair<Facts, Facts>>> given_facts_;
  std::vector<std::pair<Facts, Facts>> facts_;  // per item: of its start and of its end
  std::vector<std::string> before_start_;  // per item: more waits before it starts, as XML
  std::vector<std::string> before_end_;    // per item: waits before its end, as XML
  std::map<std::string, std::string> before_check_;  // per task: waits before its check
  std::map<std::string, Facts> check_facts_;  // per task checked in the tree: of its check
  // On a replan: why what has taken place already (the starts of the actions that go on, the
  // done ones) is not where the plan has it, among what interferes with it; "" if it is
  std::string stale() const;
};

}  // namespace plansys2

#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(plansys2::HTNBTBuilder, plansys2::BTBuilder)

#endif  // PLANSYS2_EXECUTOR__BT_BUILDER_PLUGINS__HTN_BT_BUILDER_HPP_
