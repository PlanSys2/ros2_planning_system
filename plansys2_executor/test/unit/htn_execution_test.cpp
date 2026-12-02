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

// HDDL mode: hierarchical (HTN) plans, executed by the tree of their decomposition

#include <algorithm>
#include <chrono>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "lifecycle_msgs/msg/transition.hpp"
#include "plansys2_core/PackagePaths.hpp"
#include "plansys2_core/TestUtils.hpp"
#include "plansys2_core/Utils.hpp"
#include "plansys2_domain_expert/DomainExpertClient.hpp"
#include "plansys2_domain_expert/DomainExpertNode.hpp"
#include "plansys2_executor/ActionExecutorClient.hpp"
#include "plansys2_executor/ExecutorClient.hpp"
#include "plansys2_executor/ExecutorNode.hpp"
#include "plansys2_executor/RemainingTasks.hpp"
#include "plansys2_executor/behavior_tree/wait_action_node.hpp"
#include "plansys2_executor/bt_builder_plugins/htn_bt_builder.hpp"
#include "plansys2_msgs/msg/execution_event.hpp"
#include "plansys2_pddl_parser/Utils.hpp"
#include "plansys2_problem_expert/ProblemExpertClient.hpp"
#include "plansys2_problem_expert/ProblemExpertNode.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;  // NOLINT
using Transition = lifecycle_msgs::msg::Transition;
using Event = plansys2_msgs::msg::ExecutionEvent;
using Result = plansys2_msgs::action::ExecutePlan::Result;

namespace
{

plansys2_msgs::msg::PlanItem item(double time, const std::string & action, double duration = 0)
{
  plansys2_msgs::msg::PlanItem i;
  i.time = time;
  i.action = action;
  i.duration = duration;
  return i;
}

plansys2_msgs::msg::PlanTask task(
  const std::string & id, const std::string & name, const std::string & method,
  const std::vector<std::string> & subtasks, const std::vector<uint32_t> & ordering = {},
  const std::string & precondition = "", double applied = -0.5)
{
  plansys2_msgs::msg::PlanTask t;
  t.applied = applied;
  t.id = id;
  t.task = name;
  t.method = method;
  t.subtasks = subtasks;
  t.ordering = ordering;
  t.precondition = precondition;
  return t;
}

// Two deliveries that the initial network does not order, done one after the other
plansys2_msgs::msg::Plan two_tasks()
{
  plansys2_msgs::msg::Plan plan;
  plan.items = {
    item(0, "(pick tiago cup kitchen)"), item(1, "(drop tiago cup bedroom)"),
    item(2, "(pick tiago book bedroom)"), item(3, "(drop tiago book kitchen)")};
  plan.tasks = {
    task("root", "", "", {"1", "2"}),
    task("1", "(deliver cup bedroom)", "m", {"item:0", "item:1"}, {0, 1}, "(free tiago)"),
    task("2", "(deliver book kitchen)", "m", {"item:2", "item:3"}, {0, 1}, "(free tiago)", 1.5)};
  return plan;
}

// The house of house.hddl: the plan of an HDDL planner (Klimax) for house_problem.hddl, the
// cup to the bedroom and the book to the kitchen, interleaved
plansys2_msgs::msg::Plan house_plan()
{
  plansys2_msgs::msg::Plan plan;
  const std::vector<std::string> actions = {
    "(move tiago hall kitchen)", "(move tiago kitchen hall)", "(move tiago hall bedroom)",
    "(pick tiago book bedroom)", "(move tiago bedroom hall)", "(move tiago hall kitchen)",
    "(drop tiago book kitchen)", "(pick tiago cup kitchen)", "(move tiago kitchen hall)",
    "(move tiago hall bedroom)", "(drop tiago cup bedroom)"};
  for (size_t i = 0; i < actions.size(); ++i) {
    plan.items.push_back(item(static_cast<double>(i), actions[i]));
  }
  // Each method applied once the actions before it have ended: `after` of them
  auto go = [](const std::string & id, const std::string & robot_at, const std::string & from,
    const std::string & to, const std::vector<std::string> & subtasks, int after) {
      return task(
        id, "(go_to tiago " + to + ")", "go_step", subtasks, {0, 1},
        "(and (robot_at tiago " + robot_at + ") (connected " + robot_at + " " + from +
        ") (not (robot_at tiago " + to + ")))", after - 0.5);
    };
  auto arrived = [](const std::string & id, const std::string & to, int after) {
      return task(
        id, "(go_to tiago " + to + ")", "go_arrived", {}, {}, "(robot_at tiago " + to + ")",
        after - 0.5);
    };
  const std::vector<uint32_t> in_a_row = {0, 1, 1, 2, 2, 3};
  plan.tasks = {
    task("root", "", "", {"cup", "book"}),
    task(
      "cup", "(deliver cup bedroom)", "deliver_item", {"g1", "item:7", "g2", "item:10"},
      in_a_row, "(and (item_at cup kitchen) (free tiago))"),
    go("g1", "hall", "kitchen", "kitchen", {"item:0", "g1b"}, 0), arrived("g1b", "kitchen", 1),
    go("g2", "kitchen", "hall", "bedroom", {"item:8", "g2b"}, 8),
    go("g2b", "hall", "bedroom", "bedroom", {"item:9", "g2c"}, 9), arrived("g2c", "bedroom", 10),
    task(
      "book", "(deliver book kitchen)", "deliver_item", {"g3", "item:3", "g4", "item:6"},
      in_a_row, "(and (item_at book bedroom) (free tiago))"),
    go("g3", "kitchen", "hall", "bedroom", {"item:1", "g3b"}, 1),
    go("g3b", "hall", "bedroom", "bedroom", {"item:2", "g3c"}, 2), arrived("g3c", "bedroom", 3),
    go("g4", "bedroom", "hall", "kitchen", {"item:4", "g4b"}, 4),
    go("g4b", "hall", "kitchen", "kitchen", {"item:5", "g4c"}, 5), arrived("g4c", "kitchen", 6)};
  return plan;
}

size_t count(const std::string & text, const std::string & what)
{
  size_t n = 0;
  for (auto at = text.find(what); at != std::string::npos; at = text.find(what, at + 1)) {
    ++n;
  }
  return n;
}

}  // namespace

TEST(htn_replanning, the_tasks_left_of_a_plan)
{
  const auto plan = house_plan();
  // Nothing done: the tasks of the problem, whole
  EXPECT_EQ(
    plansys2::remaining_task_network(plan, std::vector<bool>(11, false)),
    "(:htn :subtasks (and (t0 (deliver cup bedroom)) (t1 (deliver book kitchen))))");
  // Four actions done: of each delivery, what is left, in the order of its method; the book's
  // trip to the bedroom and its pick are done, and of the cup's, the first move
  std::vector<bool> ended(11, false);
  for (size_t i = 0; i < 4; ++i) {
    ended[i] = true;
  }
  EXPECT_EQ(
    plansys2::remaining_task_network(plan, ended),
    "(:htn :subtasks (and (t0 (pick tiago cup kitchen)) (t1 (go_to tiago bedroom))"
    " (t2 (drop tiago cup bedroom)) (t3 (go_to tiago kitchen)) (t4 (drop tiago book kitchen)))"
    " :ordering (and (< t0 t1) (< t0 t2) (< t1 t2) (< t3 t4)))");
  // All done: nothing left
  EXPECT_EQ(
    plansys2::remaining_task_network(plan, std::vector<bool>(11, true)),
    "(:htn :subtasks (and))");
  // A plan of PDDL has no tasks to say
  EXPECT_EQ(plansys2::remaining_task_network(plansys2_msgs::msg::Plan(), {}), "");
}

TEST(htn_replanning, the_state_before_the_actions_under_way)
{
  auto change = [](const std::string & fact, uint8_t modifier, double before, double after) {
      plansys2::FactChange c;
      c.fact = plansys2::Function(fact);
      c.modifier_type = modifier;
      c.value_before = before;
      c.value_after = after;
      return c;
    };
  plansys2::FactChange added;
  added.fact = plansys2::Predicate("(robot_at tiago kitchen)");
  added.existed_before = false;
  plansys2::FactChange deleted;
  deleted.fact = plansys2::Predicate("(robot_at tiago hall)");
  deleted.existed_before = true;

  std::vector<plansys2::Predicate> predicates = {plansys2::Predicate("(robot_at tiago kitchen)")};
  std::vector<plansys2::Function> functions = {
    plansys2::Function("(= (battery tiago) 70)"), plansys2::Function("(= (speed tiago) 2)")};
  // Facts and what was added to a fluent go back, whatever else changed it since: the battery
  // went from 90 to 80 by the action, and to 70 by itself
  EXPECT_TRUE(
    plansys2::undo_in_state(
      {deleted, added, change("(battery tiago)", plansys2_msgs::msg::Node::DECREASE, 90, 80),
        change("(speed tiago)", plansys2_msgs::msg::Node::ASSIGN, 1, 2)}, predicates, functions));
  ASSERT_EQ(predicates.size(), 1u);
  EXPECT_EQ(parser::pddl::toString(predicates[0]), "(robot_at tiago hall)");
  EXPECT_DOUBLE_EQ(functions[0].value, 80.0);
  EXPECT_DOUBLE_EQ(functions[1].value, 1.0);
  // A fluent assigned, and changed by something else since: what it was cannot be told
  functions[1].value = 3.0;
  EXPECT_FALSE(
    plansys2::undo_in_state(
      {change("(speed tiago)", plansys2_msgs::msg::Node::ASSIGN, 1, 2)}, predicates, functions));
  EXPECT_DOUBLE_EQ(functions[1].value, 3.0);
}

TEST(htn_replanning, the_task_network_of_a_problem)
{
  EXPECT_EQ(
    plansys2::with_task_network(
      "(define (problem p) (:domain d) (:htn :subtasks (and (a (t x)))) (:init (f)))", "(:htn N)"),
    "(define (problem p) (:domain d) (:htn N) (:init (f)))");
  // Without one, it goes before :init
  EXPECT_EQ(
    plansys2::with_task_network("(define (problem p) (:domain d) (:init (f)))", "(:htn N)"),
    "(define (problem p) (:domain d) (:htn N)\n(:init (f)))");
}

TEST(htn_bt_builder, total_order)
{
  using plansys2::HTNBTBuilder;
  EXPECT_EQ(HTNBTBuilder::total_order(1, {}), (std::vector<size_t>{0}));
  EXPECT_EQ(HTNBTBuilder::total_order(3, {0, 1, 1, 2}), (std::vector<size_t>{0, 1, 2}));
  EXPECT_EQ(HTNBTBuilder::total_order(3, {2, 0, 0, 1}), (std::vector<size_t>{2, 0, 1}));
  // Transitive pairs too
  EXPECT_EQ(HTNBTBuilder::total_order(3, {0, 1, 0, 2, 1, 2}), (std::vector<size_t>{0, 1, 2}));
  EXPECT_FALSE(HTNBTBuilder::total_order(2, {}));
  EXPECT_FALSE(HTNBTBuilder::total_order(3, {0, 1, 0, 2}));
  EXPECT_FALSE(HTNBTBuilder::total_order(2, {0, 1, 1, 0}));  // a cycle
  EXPECT_FALSE(HTNBTBuilder::total_order(2, {0, 5}));
}

TEST(htn_bt_builder, on_a_replan_the_methods_applied_at_the_start_are_checked_there)
{
  // The state the new plan starts from: the one before the actions that go on began, which
  // have changed the current one since
  plansys2::HTNBTBuilder builder;
  builder.initialize();
  builder.set_initial_state({plansys2::Predicate("(free tiago)")}, {});
  const std::string tree = builder.get_tree(two_tasks());
  // The cup's method, applied at the start, holds there: checked, not in the tree. The book's,
  // applied once the cup is dropped, at runtime
  EXPECT_EQ(count(tree, "<CheckMethodPrecondition"), 1u) << tree;
  EXPECT_NE(tree.find("<CheckMethodPrecondition task=\"(deliver book kitchen)\""),
    std::string::npos) << tree;
  // One that does not hold there stays, and fails its task at runtime
  plansys2::HTNBTBuilder other;
  other.initialize();
  other.set_initial_state({}, {});
  EXPECT_EQ(count(other.get_tree(two_tasks()), "<CheckMethodPrecondition"), 2u);
}

TEST(htn_bt_builder, an_action_done_before_the_plan_arrived_is_not_in_the_tree)
{
  plansys2::HTNBTBuilder builder;
  builder.initialize();
  builder.set_initial_state({plansys2::Predicate("(free tiago)")}, {});
  builder.set_done_items({0});
  const std::string tree = builder.get_tree(two_tasks());
  // The pick of the cup is done: not executed, and the others still wait for it by its id
  EXPECT_EQ(count(tree, "<ExecuteAction action=\"(pick tiago cup kitchen):0\""), 0u) << tree;
  EXPECT_EQ(count(tree, "<AlwaysSuccess name=\"(pick tiago cup kitchen):0\""), 1u) << tree;
  EXPECT_EQ(count(tree, "<WaitAction action=\"(pick tiago cup kitchen):0\""), 1u) << tree;
  EXPECT_EQ(count(tree, "<ExecuteAction"), 3u) << tree;
}

namespace
{

using Facts = plansys2::HTNBTBuilder::Facts;

Facts facts(const std::set<std::string> & reads, const std::set<std::string> & writes)
{
  Facts f;
  f.reads = reads;
  f.writes = writes;
  return f;
}

// Two robots at once: a charges from 0 to 10, b moves from 2 to 6. One task, not ordered; a
// method applied at 4, while both run
plansys2_msgs::msg::Plan two_at_once()
{
  plansys2_msgs::msg::Plan plan;
  plan.items = {item(0, "(charge r1)", 10), item(2, "(move r2 a b)", 4)};
  plan.tasks = {
    task("root", "", "", {"item:0", "item:1", "t"}),
    task("t", "(report)", "m", {}, {}, "(charging r1)", 4.0)};
  return plan;
}

// The line of the tree with `what`, and where it is; npos if it is not there
size_t at(const std::string & tree, const std::string & what) {return tree.find(what);}

}  // namespace

TEST(htn_bt_builder, facts_that_interfere)
{
  const Facts moves = facts({"at r2 a"}, {"at r2 a", "at r2 b"});
  EXPECT_TRUE(moves.interferes(facts({"at r2 b"}, {})));       // reads what it writes
  EXPECT_TRUE(moves.interferes(facts({}, {"at r2 a"})));       // both write it
  EXPECT_FALSE(moves.interferes(facts({"at r1 a"}, {"at r1 c"})));  // another robot
  EXPECT_FALSE(facts({"at r2 a"}, {}).interferes(facts({"at r2 a"}, {})));  // both only read
  // A fact inside a quantifier is all the facts of its name
  EXPECT_TRUE(moves.interferes(facts({"at"}, {})));
  EXPECT_FALSE(moves.interferes(facts({"battery"}, {})));
  Facts unknown;
  unknown.unknown = true;
  EXPECT_TRUE(unknown.interferes(facts({}, {})));
  // In a condition every fact is read; in an effect, written
  const auto tree = parser::pddl::fromString("(and (at r2 a) (not (free r2)))");
  EXPECT_EQ(plansys2::HTNBTBuilder::facts_of(tree, false).reads.count("at r2 a"), 1u);
  EXPECT_EQ(plansys2::HTNBTBuilder::facts_of(tree, false).reads.count("free r2"), 1u);
  EXPECT_TRUE(plansys2::HTNBTBuilder::facts_of(tree, false).writes.empty());
  EXPECT_EQ(plansys2::HTNBTBuilder::facts_of(tree, true).writes.size(), 2u);
}

TEST(htn_bt_builder, actions_that_overlap_and_do_not_interfere_are_not_ordered)
{
  plansys2::HTNBTBuilder builder;
  builder.initialize();
  // Each robot its own facts; the method reads none of them
  builder.set_item_facts(
    {{facts({}, {"charging r1"}), facts({}, {"charging r1", "battery r1"})},
      {facts({"at r2 a"}, {"at r2 a"}), facts({}, {"at r2 b"})}});
  auto plan = two_at_once();
  plan.tasks[1].precondition = "(ready)";
  const std::string tree = builder.get_tree(plan);
  EXPECT_EQ(count(tree, "<WaitActionStart"), 0u) << tree;
  EXPECT_EQ(count(tree, "<WaitAction "), 0u) << tree;
  EXPECT_EQ(count(tree, "<WaitMethodCheck"), 0u) << tree;
}

TEST(htn_bt_builder, happenings_that_interfere_keep_the_order_of_the_plan)
{
  plansys2::HTNBTBuilder builder;
  builder.initialize();
  // The move ends at 6 leaving the dock free; the charge, which ends at 10, takes it as it
  // ends: its end waits for the end of the move, however soon the charger is done
  builder.set_item_facts(
    {{facts({}, {"charging r1"}), facts({"dock free"}, {"charging r1", "dock free"})},
      {facts({"at r2 a"}, {"at r2 a"}), facts({}, {"at r2 b", "dock free"})}});
  auto plan = two_at_once();
  const std::string tree = builder.get_tree(plan);
  // In the unit of the charge, before its end
  const size_t charge = at(tree, "<Sequence name=\"(charge r1):0\"");
  const size_t move = at(tree, "<Sequence name=\"(move r2 a b):2000\"");
  ASSERT_NE(charge, std::string::npos) << tree;
  ASSERT_NE(move, std::string::npos) << tree;
  const size_t wait = at(tree, "<WaitAction action=\"(move r2 a b):2000\"");
  ASSERT_NE(wait, std::string::npos) << tree;
  EXPECT_GT(wait, at(tree, "<ExecuteAction action=\"(charge r1):0\""));
  EXPECT_LT(wait, at(tree, "<ApplyAtEndEffect action=\"(charge r1):0\""));
  // The method was applied while the charge ran, and reads what it does: its check waits for
  // the charge to start, and the charge does not end before the check
  const size_t check = at(tree, "<CheckMethodPrecondition");
  const size_t started = at(tree, "<WaitActionStart action=\"(charge r1):0\"");
  ASSERT_NE(started, std::string::npos) << tree;
  EXPECT_LT(started, check);
  const size_t checked = at(tree, "<WaitMethodCheck id=\"t\"");
  ASSERT_NE(checked, std::string::npos) << tree;
  EXPECT_GT(checked, at(tree, "<ExecuteAction action=\"(charge r1):0\""));
  EXPECT_LT(checked, at(tree, "<ApplyAtEndEffect action=\"(charge r1):0\""));
  // The move does nothing the method reads: neither waits for the other
  EXPECT_EQ(count(tree, "<WaitActionStart action=\"(move r2 a b):2000\""), 0u) << tree;
}

TEST(htn_bt_builder, what_is_not_known_is_taken_to_interfere)
{
  plansys2::HTNBTBuilder builder;
  builder.initialize();
  const std::string tree = builder.get_tree(two_at_once());
  // The move starts and ends after the charge started, and so is the method checked; the
  // charge ends after the move ended
  EXPECT_EQ(count(tree, "<WaitActionStart action=\"(charge r1):0\""), 3u) << tree;
  EXPECT_EQ(count(tree, "<WaitAction action=\"(move r2 a b):2000\""), 1u) << tree;
}

// A plan that arrives with some of it done: what has taken place must be where the plan has
// it, among what interferes with it
TEST(htn_bt_builder, a_plan_is_stale_if_what_is_done_comes_too_early_for_it)
{
  // The move, which the plan ends at 6, has ended and left the dock free
  const std::pair<Facts, Facts> move = {facts({"at r2 a"}, {"at r2 a"}), facts({}, {"dock free"})};
  auto tree_of = [&](const Facts & charge_start, const std::string & precondition,
    const std::set<size_t> & going_on) {
      plansys2::HTNBTBuilder builder;
      builder.initialize();
      builder.set_item_facts({{charge_start, facts({}, {"charging r1"})}, move});
      builder.set_done_items({1});
      builder.set_taken_place(going_on, {1});
      auto plan = two_at_once();
      plan.tasks[1].precondition = precondition;
      return builder.get_tree(plan);
    };
  // Nothing before that end has to do with it
  EXPECT_FALSE(tree_of(facts({}, {"charging r1"}), "(charging r1)", {0}).empty());
  // The charge, which the plan starts before, needs the dock taken: under way it saw it so,
  // not started it would not
  EXPECT_FALSE(tree_of(facts({"dock free"}, {"charging r1"}), "(charging r1)", {0}).empty());
  EXPECT_TRUE(tree_of(facts({"dock free"}, {"charging r1"}), "(charging r1)", {}).empty());
  // A method that the plan applies at 4, before that end, and reads what it changed
  EXPECT_TRUE(tree_of(facts({}, {"charging r1"}), "(not (dock free))", {0}).empty());

  // Two that ended in the order opposite to the plan's, and write the same
  plansys2_msgs::msg::Plan plan;
  plan.items = {item(0, "(fill tank)", 2.0), item(0, "(drain tank)", 4.0)};
  plan.tasks = {task("root", "", "", {"item:0", "item:1"})};
  for (const auto & order : {std::vector<size_t>{0, 1}, std::vector<size_t>{1, 0}}) {
    plansys2::HTNBTBuilder builder;
    builder.initialize();
    builder.set_item_facts(
      {{facts({}, {}), facts({}, {"full tank"})}, {facts({}, {}), facts({}, {"full tank"})}});
    builder.set_done_items({0, 1});
    builder.set_taken_place({}, order);
    EXPECT_EQ(builder.get_tree(plan).empty(), order.front() == 1u);
  }
}

// A method applied at the time an action starts or ends: the plan says on which side
TEST(htn_bt_builder, a_method_applied_among_what_happens_at_once_is_checked_there)
{
  // The light is on once it is held, and the method needs it: applied at 0, after that start
  plansys2_msgs::msg::Plan plan;
  plan.items = {item(0, "(hold)", 5.0), item(1, "(look)", 1.0)};
  plan.tasks = {
    task("root", "", "", {"item:0", "1"}),
    task("1", "(see)", "by_light", {"item:1"}, {}, "(light)", 0.0)};
  const std::vector<std::pair<Facts, Facts>> held = {
    {facts({}, {"light"}), facts({}, {"light"})}, {facts({}, {}), facts({}, {"seen"})}};
  auto tree_of = [](const plansys2_msgs::msg::Plan & of,
    const std::vector<std::pair<Facts, Facts>> & item_facts) {
      plansys2::HTNBTBuilder builder;
      builder.initialize();
      builder.set_item_facts(item_facts);
      return builder.get_tree(of);
    };
  // Not said: before what starts then. Holding waits for the check
  std::string tree = tree_of(plan, held);
  EXPECT_EQ(count(tree, "<WaitActionStart"), 0u) << tree;
  size_t checked = at(tree, "<WaitMethodCheck id=\"1\"");
  ASSERT_NE(checked, std::string::npos) << tree;
  EXPECT_LT(checked, at(tree, "<ApplyAtStartEffect action=\"(hold):0\""));
  // Said: the check waits for that start, and that end for the check
  plan.tasks[1].applied_after_start_of = {0};
  tree = tree_of(plan, held);
  const size_t check = at(tree, "<CheckMethodPrecondition");
  const size_t started = at(tree, "<WaitActionStart action=\"(hold):0\"");
  ASSERT_NE(started, std::string::npos) << tree;
  EXPECT_LT(started, check);
  EXPECT_EQ(count(tree, "<WaitMethodCheck id=\"1\""), 2u) << tree;  // the end of hold, look
  checked = at(tree, "<WaitMethodCheck id=\"1\"");
  EXPECT_GT(checked, at(tree, "<ExecuteAction action=\"(hold):0\""));
  EXPECT_LT(checked, at(tree, "<ApplyAtEndEffect action=\"(hold):0\""));

  // Dry once heated, at 2, when the rain puts the light out: applied between those two ends
  plan.items = {item(0, "(heat)", 2.0), item(0, "(rain)", 2.0), item(3, "(look)", 1.0)};
  plan.tasks = {
    task("root", "", "", {"item:0", "item:1", "1"}),
    task("1", "(see)", "by_light", {"item:2"}, {}, "(and (light) (dry))", 2.0)};
  const std::vector<std::pair<Facts, Facts>> wet = {
    {facts({}, {}), facts({}, {"dry"})}, {facts({}, {}), facts({}, {"light"})},
    {facts({}, {}), facts({}, {"seen"})}};
  // Not said: once both have ended (looking waits for both too)
  tree = tree_of(plan, wet);
  EXPECT_EQ(count(tree, "<WaitAction action=\"(heat):0\""), 2u) << tree;
  EXPECT_EQ(count(tree, "<WaitAction action=\"(rain):0\""), 2u) << tree;
  // Said: the check waits for the heat only, and the end of the rain for the check
  plan.tasks[1].applied_before_end_of = {1};
  tree = tree_of(plan, wet);
  EXPECT_EQ(count(tree, "<WaitAction action=\"(heat):0\""), 2u) << tree;
  EXPECT_LT(at(tree, "<WaitAction action=\"(heat):0\""), at(tree, "<CheckMethodPrecondition"));
  EXPECT_EQ(count(tree, "<WaitAction action=\"(rain):0\""), 1u) << tree;
  EXPECT_GT(at(tree, "<WaitAction action=\"(rain):0\""), at(tree, "<CheckMethodPrecondition"));
  checked = at(tree, "<WaitMethodCheck id=\"1\"");
  ASSERT_NE(checked, std::string::npos) << tree;
  EXPECT_GT(checked, at(tree, "<ExecuteAction action=\"(rain):0\""));
  EXPECT_LT(checked, at(tree, "<ApplyAtEndEffect action=\"(rain):0\""));
}

// An action that lasts nothing at the time a method is applied starts after it, if not said
TEST(htn_bt_builder, an_action_that_lasts_nothing_when_a_method_is_applied)
{
  plansys2_msgs::msg::Plan plan;
  plan.items = {item(0, "(open)", 2.0), item(2, "(enter)")};
  plan.tasks = {
    task("root", "", "", {"item:0", "1"}, {0, 1}),
    task("1", "(go_in)", "through", {"item:1"}, {}, "(is_open)", 2.0)};
  plansys2::HTNBTBuilder builder;
  builder.initialize();
  std::string tree = builder.get_tree(plan);
  // The check does not wait for its own action, which waits for it
  const size_t check = at(tree, "<CheckMethodPrecondition");
  ASSERT_NE(check, std::string::npos) << tree;
  EXPECT_EQ(count(tree, "<WaitAction action=\"(enter):2000\""), 0u) << tree;
  EXPECT_LT(at(tree, "<WaitAction action=\"(open):0\""), check);
  // Said to come before: the check waits for it
  plan.tasks = {
    task("root", "", "", {"item:0", "item:1", "1"}, {0, 1}),
    task("1", "(go_in)", "through", {}, {}, "(is_open)", 2.0)};
  plan.tasks[1].applied_after_start_of = {1};
  tree = builder.get_tree(plan);
  EXPECT_LT(at(tree, "<WaitAction action=\"(enter):2000\""), at(tree, "<CheckMethodPrecondition"));
}

TEST(htn_bt_builder, a_method_applied_as_an_action_ends_waits_for_it)
{
  // The times of the items are float32: 101.011 + 5 is a little later than the time, a double,
  // at which the method was applied, the end of the move. It is the same time: the check waits
  plansys2_msgs::msg::Plan plan;
  plan.items = {
    item(101.011, "(move tiago hall kitchen)", 5.0), item(106.012, "(pick tiago cup kitchen)")};
  plan.tasks = {
    task("root", "", "", {"1"}),
    task("1", "(deliver cup bedroom)", "m", {"item:0", "2", "item:1"}, {0, 1, 1, 2}),
    task("2", "(ready tiago)", "here", {}, {}, "(robot_at tiago kitchen)", 106.011)};
  plansys2::HTNBTBuilder builder;
  builder.initialize();
  const std::string tree = builder.get_tree(plan);
  const auto check = tree.find("<CheckMethodPrecondition task=\"(ready tiago)\"");
  ASSERT_NE(check, std::string::npos) << tree;
  const auto wait = tree.rfind("<WaitAction action=\"(move tiago hall kitchen)", check);
  ASSERT_NE(wait, std::string::npos) << tree;
  EXPECT_GT(wait, tree.find("<Sequence name=\"(ready tiago) \u2190 here\">")) << tree;
}

TEST(htn_bt_builder, a_method_applied_as_several_actions_end_waits_for_all)
{
  // The factory: three pieces brought at once, and the robot that brought one is then ready
  plansys2_msgs::msg::Plan plan;
  plan.items = {
    item(0, "(transport r2d2 wheel_1 wheels_zone assembly_zone)", 5.0),
    item(0, "(transport c3po body_car_1 body_car_zone assembly_zone)", 5.0),
    item(0, "(transport bb8 steering_wheel_1 steering_wheels_zone assembly_zone)", 5.0),
    item(5.001, "(assemble r2d2 assembly_zone wheel_1 body_car_1 steering_wheel_1 car_1)", 5.0)};
  plan.tasks = {
    task("root", "", "", {"1"}),
    task("1", "(build car_1)", "build_car", {"2", "3", "4", "5", "item:3"},
      {0, 4, 1, 4, 2, 4, 3, 4}, "", 0.0),
    task("2", "(fetch wheel_1 assembly_zone)", "fetch_carry", {"item:0"}, {}, "", 0.0),
    task("3", "(fetch body_car_1 assembly_zone)", "fetch_carry", {"item:1"}, {}, "", 0.0),
    task("4", "(fetch steering_wheel_1 assembly_zone)", "fetch_carry", {"item:2"}, {}, "", 0.0),
    task("5", "(ready r2d2 assembly_zone)", "ready_here", {}, {},
      "(robot_at r2d2 assembly_zone)", 5.0)};
  plansys2::HTNBTBuilder builder;
  builder.initialize();
  const std::string tree = builder.get_tree(plan);
  const auto check = tree.find("<CheckMethodPrecondition task=\"(ready r2d2 assembly_zone)\"");
  ASSERT_NE(check, std::string::npos) << tree;
  const auto sequence = tree.rfind("<Sequence", check);
  for (const char * robot : {"r2d2", "c3po", "bb8"}) {
    const auto wait = tree.rfind(std::string("<WaitAction action=\"(transport ") + robot, check);
    ASSERT_NE(wait, std::string::npos) << robot << "\n" << tree;
    EXPECT_GT(wait, sequence) << robot << "\n" << tree;
  }
}

// What waits for an action waits for its at end effects: its executor finishes before
// ApplyAtEndEffect applies them, and a method checked in between did not see them
TEST(htn_bt_builder, waiting_for_an_action_is_waiting_for_its_effects)
{
  auto node = rclcpp_lifecycle::LifecycleNode::make_shared("wait_for_effects");
  const std::string id = "(transport r2d2 wheel_1 wheels_zone assembly_zone):0";
  auto action_map = std::make_shared<std::map<std::string, plansys2::ActionExecutionInfo>>();
  (*action_map)[id].action_executor = plansys2::ActionExecutor::make_shared(
    "(transport r2d2 wheel_1 wheels_zone assembly_zone)", node);
  (*action_map)[id].action_executor->set_internal_status(plansys2::ActionExecutor::SUCCESS);
  auto blackboard = BT::Blackboard::create();
  blackboard->set("action_map", action_map);
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<plansys2::WaitAction>("WaitAction");
  auto tree = factory.createTreeFromText(
    "<root BTCPP_format=\"4\"><BehaviorTree ID=\"MainTree\"><WaitAction action=\"" + id +
    "\"/></BehaviorTree></root>", blackboard);
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::RUNNING);
  (*action_map)[id].at_end_effects_applied = true;
  EXPECT_EQ(tree.tickOnce(), BT::NodeStatus::SUCCESS);
}

TEST(htn_bt_builder, actions_after_a_method_wait_for_its_check)
{
  // B's method is applied once the first move ends, with tiago in the kitchen; then A's second
  // move takes tiago away. That move must not start before B's method is checked
  plansys2_msgs::msg::Plan plan;
  plan.items = {
    item(0.0, "(move tiago hall kitchen)", 1.0), item(1.001, "(move tiago kitchen hall)", 1.0),
    item(2.002, "(pick tiago cup kitchen)")};
  plan.tasks = {
    task("root", "", "", {"A", "B"}),
    task("A", "(tour tiago)", "there_and_back", {"item:0", "item:1"}, {0, 1}),
    task("B", "(fetch cup)", "take", {"item:2"}, {}, "(robot_at tiago kitchen)", 1.0)};
  plansys2::HTNBTBuilder builder;
  builder.initialize();
  const std::string tree = builder.get_tree(plan);
  EXPECT_NE(tree.find("<CheckMethodPrecondition task=\"(fetch cup)\" method=\"take\""),
    std::string::npos) << tree;
  EXPECT_NE(tree.find(" id=\"B\"/>"), std::string::npos) << tree;
  // Only the move that starts after it waits: the pick waits for that move already
  EXPECT_EQ(count(tree, "<WaitMethodCheck id=\"B\"/>"), 1u) << tree;
  const auto wait = tree.find("<WaitMethodCheck id=\"B\"/>");
  const auto second_move = tree.find("(move tiago kitchen hall)");
  const auto pick = tree.find("(pick tiago cup kitchen)");
  EXPECT_LT(second_move, wait) << tree;
  EXPECT_LT(wait, pick) << tree;
}

TEST(htn_bt_builder, the_tree_is_the_decomposition)
{
  plansys2::HTNBTBuilder builder;
  builder.initialize();
  const std::string tree = builder.get_tree(two_tasks());
  // A node per task, with its method; the precondition of each method is checked at runtime
  EXPECT_NE(tree.find("<Sequence name=\"initial task network\">"), std::string::npos) << tree;
  EXPECT_NE(tree.find("<Sequence name=\"(deliver cup bedroom) ← m\">"), std::string::npos);
  EXPECT_EQ(count(tree, "<CheckMethodPrecondition"), 2u) << tree;
  // Not ordered by the network: at once, each action waiting for the one before in the plan
  EXPECT_EQ(count(tree, "<Parallel success_count=\"2\" failure_count=\"1\">"), 1u) << tree;
  EXPECT_EQ(count(tree, "<ExecuteAction"), 4u) << tree;
  EXPECT_NE(
    tree.find("<WaitAction action=\"(drop tiago cup bedroom):1000\"/>"), std::string::npos) << tree;
  // The second delivery checks its method once the first is done
  const auto check = tree.find("task=\"(deliver book kitchen)\"");
  const auto wait = tree.rfind("<WaitAction action=\"(drop tiago cup bedroom):1000\"/>", check);
  EXPECT_NE(wait, std::string::npos) << tree;
  EXPECT_LT(tree.find("(deliver cup bedroom) ←"), wait) << tree;

  // With times that overlap, the two picks start at once and wait for nothing; each drop
  // waits for what ends before it starts
  auto timed = two_tasks();
  timed.tasks[2].applied = 0.0;  // both deliveries at the start
  timed.items = {
    item(0, "(pick tiago cup kitchen)", 2), item(2, "(drop tiago cup bedroom)", 2),
    item(0, "(pick tiago book bedroom)", 1), item(1, "(drop tiago book kitchen)", 1)};
  // Nothing of one delivery touches what the other does: only the order of the tasks counts
  builder.set_item_facts(std::vector<std::pair<Facts, Facts>>(4));
  const std::string at_once = builder.get_tree(timed);
  EXPECT_EQ(count(at_once, "<WaitAction"), 3u) << at_once;
  const auto book = at_once.find("<Sequence name=\"(pick tiago book bedroom):0\">");
  ASSERT_NE(book, std::string::npos) << at_once;
  const auto starts = at_once.find("<WaitAtStartReq", book);
  ASSERT_NE(starts, std::string::npos) << at_once;
  EXPECT_EQ(at_once.substr(book, starts - book).find("<WaitAction"), std::string::npos) << at_once;

  // A method with no subtasks, applied once an action has ended: its check waits for it, even
  // where nothing orders it after that action (as a robot that has to be there already)
  auto waiting = two_tasks();
  waiting.tasks[0].subtasks.push_back("3");
  waiting.tasks.push_back(
    task("3", "(ready tiago)", "here", {}, {}, "(robot_at tiago bedroom)", 1.5));
  const std::string ready = builder.get_tree(waiting);
  const auto here = ready.find("task=\"(ready tiago)\"");
  ASSERT_NE(here, std::string::npos) << ready;
  const auto before = ready.rfind("<WaitAction action=\"(drop tiago cup bedroom):1000\"/>", here);
  ASSERT_NE(before, std::string::npos) << ready;
  EXPECT_GT(before, ready.find("<Sequence name=\"(ready tiago) \u2190 here\">")) << ready;

  // Not a hierarchical plan, or one whose decomposition names what is not in it
  EXPECT_TRUE(builder.get_tree(plansys2_msgs::msg::Plan()).empty());
  auto wrong = two_tasks();
  wrong.tasks[1].subtasks.push_back("item:9");
  EXPECT_TRUE(builder.get_tree(wrong).empty());
}

namespace
{

// Does any action at once: the executor applies its effects
class Performer : public plansys2::ActionExecutorClient
{
public:
  // Done in `ticks` of 20 ms
  Performer(const std::string & node_name, const std::string & action, int ticks = 1)
  : ActionExecutorClient(node_name), ticks_(ticks)
  {
    set_parameter({"action_name", action});
    set_parameter({"rate", 50.0});
  }

private:
  void do_work() override
  {
    if (++done_ < ticks_) {
      send_feedback(static_cast<float>(done_) / static_cast<float>(ticks_), "going");
      return;
    }
    done_ = 0;
    finish(true, 1.0, "done");
  }

  int ticks_;
  int done_ = 0;
};

// PlanSys2 in HDDL mode, and a performer per action of the house. The plan is given: no
// planner of HDDL is needed
struct House
{
  // Each action done in so many ticks of 20 ms: the moves in `move_ticks`, or as `ticks` says
  explicit House(
    const std::string & bt_builder = "HTNBTBuilder", const std::string & domain = "house.hddl",
    int move_ticks = 1, const std::string & problem = "house_problem.hddl",
    std::map<std::string, int> ticks = {})
  {
    if (ticks.empty()) {
      ticks = {{"move", move_ticks}, {"pick", 1}, {"drop", 1}};
    }
    const std::string pkg = plansys2::share_path("plansys2_executor").string();
    domain_node = std::make_shared<plansys2::DomainExpertNode>();
    problem_node = std::make_shared<plansys2::ProblemExpertNode>();
    executor_node = std::make_shared<plansys2::ExecutorNode>();
    domain_node->set_parameter({"model_file", pkg + "/pddl/" + domain});
    problem_node->set_parameter({"model_file", pkg + "/pddl/" + domain});
    problem_node->set_parameter({"problem_file", pkg + "/pddl/" + problem});
    executor_node->set_parameter({"bt_builder_plugin", bt_builder});
    experts = {domain_node, problem_node, executor_node};
    for (auto & node : experts) {
      exe.add_node(node->get_node_base_interface());
    }
    listener = rclcpp::Node::make_shared("htn_trace");
    trace_sub = listener->create_subscription<Event>(
      "executor/execution_trace", rclcpp::QoS(1000), [this](Event::SharedPtr event) {
        std::lock_guard<std::mutex> lock(trace_mutex);
        trace.push_back(*event);
      });
    exe.add_node(listener);
    for (const auto & [action, done_in] : ticks) {
      performers.push_back(std::make_shared<Performer>("htn_" + action, action, done_in));
      exe.add_node(performers.back()->get_node_base_interface());
    }
    spinner = std::make_unique<plansys2::testing::ExecutorThread>(exe);
    for (auto transition : {Transition::TRANSITION_CONFIGURE, Transition::TRANSITION_ACTIVATE}) {
      for (auto & node : experts) {
        node->trigger_transition(transition);
      }
    }
    for (auto & performer : performers) {
      performer->trigger_transition(Transition::TRANSITION_CONFIGURE);
    }
    client_node = rclcpp::Node::make_shared("htn_client");
    client_spinner = std::make_unique<plansys2::testing::NodeSpinner>(client_node);
    domain_client = std::make_shared<plansys2::DomainExpertClient>(client_node);
    problem_client = std::make_shared<plansys2::ProblemExpertClient>(client_node);
    executor_client = std::make_shared<plansys2::ExecutorClient>(client_node);
  }

  ~House()
  {
    spinner.reset();
  }

  bool active() const
  {
    return std::all_of(
      experts.begin(), experts.end(), [](const auto & node) {
        return node->get_current_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
      });
  }


  // Runs it to its end: the result, or nullopt if it does not end
  std::optional<int8_t> execute(const plansys2_msgs::msg::Plan & plan)
  {
    if (!executor_client->start_plan_execution(plan)) {
      return std::nullopt;
    }
    if (!plansys2::testing::wait_for(
        [&]() {return !executor_client->execute_and_check_plan();}, 20s))
    {
      executor_client->cancel_plan_execution();
      return std::nullopt;
    }
    auto result = executor_client->getResult();
    return result ? std::optional<int8_t>(result->result) : std::nullopt;
  }

  // Waits for an event of an action in the trace
  bool saw(uint8_t type, const std::string & action)
  {
    return plansys2::testing::wait_for(
      [&]() {
        std::lock_guard<std::mutex> lock(trace_mutex);
        return std::any_of(
          trace.begin(), trace.end(), [&](const Event & e) {
            return e.type == type && e.action == action;
          });
      }, 10s);
  }

  std::vector<Event> events()
  {
    plansys2::testing::wait_for(
      [&]() {
        std::lock_guard<std::mutex> lock(trace_mutex);
        return !trace.empty() && trace.back().type == Event::PLAN_END;
      }, 2s);
    std::lock_guard<std::mutex> lock(trace_mutex);
    return trace;
  }

  std::shared_ptr<plansys2::DomainExpertNode> domain_node;
  std::shared_ptr<plansys2::ProblemExpertNode> problem_node;
  std::shared_ptr<plansys2::ExecutorNode> executor_node;
  std::vector<rclcpp_lifecycle::LifecycleNode::SharedPtr> experts;
  std::vector<std::shared_ptr<plansys2::ActionExecutorClient>> performers;
  rclcpp::executors::MultiThreadedExecutor exe;
  std::unique_ptr<plansys2::testing::ExecutorThread> spinner;
  rclcpp::Node::SharedPtr listener;
  rclcpp::Subscription<Event>::SharedPtr trace_sub;
  std::mutex trace_mutex;
  std::vector<Event> trace;
  rclcpp::Node::SharedPtr client_node;
  std::unique_ptr<plansys2::testing::NodeSpinner> client_spinner;
  std::shared_ptr<plansys2::DomainExpertClient> domain_client;
  std::shared_ptr<plansys2::ProblemExpertClient> problem_client;
  std::shared_ptr<plansys2::ExecutorClient> executor_client;
};

}  // namespace

TEST(htn_execution, a_plan_runs_by_its_decomposition)
{
  {
    House house;
    ASSERT_TRUE(house.active());
    auto plan = std::optional<plansys2_msgs::msg::Plan>(house_plan());
    EXPECT_EQ(house.execute(*plan), Result::SUCCESS);
    EXPECT_TRUE(
      house.problem_client->existPredicate(
        parser::pddl::fromStringPredicate("(item_at cup bedroom)")));
    EXPECT_TRUE(
      house.problem_client->existPredicate(
        parser::pddl::fromStringPredicate("(item_at book kitchen)")));
  }
  plansys2::drain_ros(200ms);
}

// Two robots at once. The plan ends the charge after the move, which clears the way out the
// charge needs as it ends; the charger is done long before the other robot arrives
TEST(htn_execution, two_robots_at_once_keep_the_order_of_what_interferes)
{
  {
    House house("HTNBTBuilder", "dock.hddl", 1, "dock_problem.hddl", {{"charge", 1}, {"move", 40}});
    ASSERT_TRUE(house.active());
    plansys2_msgs::msg::Plan plan;
    plan.items = {item(0, "(charge r1 a)", 10), item(2, "(move r2 a b)", 4)};
    // A method applied at 4, while both run, that needs the robot charging
    plan.tasks = {
      task("root", "", "", {"item:0", "item:1", "t"}),
      task("t", "(report r1)", "while_charging", {}, {}, "(charging r1)", 4.0)};
    ASSERT_TRUE(house.executor_client->start_plan_execution(plan));
    // Both under way at once: neither waits for the other to start
    ASSERT_TRUE(house.saw(Event::START, "(charge r1 a):0"));
    ASSERT_TRUE(house.saw(Event::START, "(move r2 a b):2000"));
    EXPECT_FALSE(
      house.problem_client->existPredicate(parser::pddl::fromStringPredicate("(at r2 b)")));
    // The charge is not over until the move is: its end waits for the end it depends on
    EXPECT_FALSE(
      house.problem_client->existPredicate(parser::pddl::fromStringPredicate("(charged r1)")));
    ASSERT_TRUE(
      plansys2::testing::wait_for(
        [&]() {return !house.executor_client->execute_and_check_plan();}, 30s));
    auto result = house.executor_client->getResult();
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result->result, Result::SUCCESS);
    for (const auto & event : house.events()) {
      EXPECT_NE(event.type, Event::FAILURE) << event.action << ": " << event.detail;
    }
    EXPECT_TRUE(
      house.problem_client->existPredicate(parser::pddl::fromStringPredicate("(charged r1)")));
    EXPECT_TRUE(
      house.problem_client->existPredicate(parser::pddl::fromStringPredicate("(at r2 b)")));
    EXPECT_FALSE(
      house.problem_client->existPredicate(parser::pddl::fromStringPredicate("(charging r1)")));
  }
  plansys2::drain_ros(200ms);
}

TEST(htn_execution, a_new_plan_keeps_the_action_that_goes_on)
{
  {
    // Moving takes half a second, and the robot leaves where it was as it starts
    House house("HTNBTBuilder", "house_timed.hddl", 25);
    ASSERT_TRUE(house.active());
    // The house plan with times: each action two units after the one before, a move lasting
    // one; each method applied between the actions it comes after and the next
    auto plan = house_plan();
    for (size_t i = 0; i < plan.items.size(); ++i) {
      plan.items[i].time = 2.0f * static_cast<float>(i);
      plan.items[i].duration = plan.items[i].action.rfind("(move", 0) == 0 ? 1.0f : 0.0f;
    }
    for (auto & task : plan.tasks) {
      task.applied = 2.0 * task.applied + 0.5;
    }
    ASSERT_TRUE(house.executor_client->start_plan_execution(plan));
    // While the first move runs, a new plan that starts with it, as one planned from the
    // replanning problem would
    ASSERT_TRUE(
      plansys2::testing::wait_for(
        [&]() {
          std::lock_guard<std::mutex> lock(house.trace_mutex);
          return std::any_of(
            house.trace.begin(), house.trace.end(), [](const Event & e) {
              return e.type == Event::START && e.action == "(move tiago hall kitchen):0";
            });
        }, 10s));
    ASSERT_TRUE(house.executor_client->start_plan_execution(plan));
    ASSERT_TRUE(
      plansys2::testing::wait_for(
        [&]() {return !house.executor_client->execute_and_check_plan();}, 30s));
    auto result = house.executor_client->getResult();
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result->result, Result::SUCCESS);
    // The move went on, not started again, and no method was found not to apply: those applied
    // at the start were checked where the plan began, before the move left the hall
    size_t moves = 0;
    for (const auto & event : house.events()) {
      EXPECT_NE(event.type, Event::FAILURE) << event.action << ": " << event.detail;
      moves += event.type == Event::START && event.action == "(move tiago hall kitchen):0";
    }
    EXPECT_EQ(moves, 1u);
    EXPECT_TRUE(
      house.problem_client->existPredicate(
        parser::pddl::fromStringPredicate("(item_at cup bedroom)")));
  }
  plansys2::drain_ros(200ms);
}

TEST(htn_execution, a_new_plan_does_not_do_again_the_action_that_ended_meanwhile)
{
  {
    // Moving takes half a second, and the robot leaves where it was as it starts
    House house("HTNBTBuilder", "house_timed.hddl", 25);
    ASSERT_TRUE(house.active());
    auto plan = house_plan();
    for (size_t i = 0; i < plan.items.size(); ++i) {
      plan.items[i].time = 2.0f * static_cast<float>(i);
      plan.items[i].duration = plan.items[i].action.rfind("(move", 0) == 0 ? 1.0f : 0.0f;
    }
    for (auto & task : plan.tasks) {
      task.applied = 2.0 * task.applied + 0.5;
    }
    ASSERT_TRUE(house.executor_client->start_plan_execution(plan));
    // A new plan that starts with the first move, as one planned from the replanning problem
    // while it ran would: its problem was read then, and it arrives when the move has ended
    ASSERT_TRUE(house.saw(Event::START, "(move tiago hall kitchen):0"));
    plan.stamp = house.executor_node->now();
    ASSERT_TRUE(house.saw(Event::END, "(move tiago hall kitchen):0"));
    ASSERT_TRUE(house.executor_client->start_plan_execution(plan));
    ASSERT_TRUE(
      plansys2::testing::wait_for(
        [&]() {return !house.executor_client->execute_and_check_plan();}, 40s));
    auto result = house.executor_client->getResult();
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result->result, Result::SUCCESS);
    // The move that was done counts as done in the new plan, with the tasks still on their
    // actions; the plan goes to the kitchen once more later, and that one is done
    size_t first = 0, to_kitchen = 0;
    bool said = false;
    for (const auto & event : house.events()) {
      EXPECT_NE(event.type, Event::FAILURE) << event.action << ": " << event.detail;
      said = said || (event.type == Event::REPLAN &&
        event.detail.find("done meanwhile: (move tiago hall kitchen):0") != std::string::npos);
      if (event.type == Event::START) {
        first += event.action == "(move tiago hall kitchen):0";
        to_kitchen += event.action.rfind("(move tiago hall kitchen):", 0) == 0;
      }
    }
    EXPECT_TRUE(said);
    EXPECT_EQ(first, 1u);
    EXPECT_EQ(to_kitchen, 2u);
    EXPECT_TRUE(
      house.problem_client->existPredicate(
        parser::pddl::fromStringPredicate("(item_at cup bedroom)")));
    EXPECT_TRUE(
      house.problem_client->existPredicate(
        parser::pddl::fromStringPredicate("(item_at book kitchen)")));
  }
  plansys2::drain_ros(200ms);
}

TEST(htn_execution, a_new_plan_made_for_a_world_that_is_gone_is_not_run)
{
  {
    House house("HTNBTBuilder", "house_timed.hddl", 25);
    ASSERT_TRUE(house.active());
    auto plan = house_plan();
    ASSERT_TRUE(house.executor_client->start_plan_execution(plan));
    // Its problem was read while the first move ran. When it arrives the second move, which
    // the planner did not see start, has ended too: the robot is not where the plan has it
    ASSERT_TRUE(house.saw(Event::START, "(move tiago hall kitchen):0"));
    plan.stamp = house.executor_node->now();
    ASSERT_TRUE(house.saw(Event::END, "(move tiago kitchen hall):1000"));
    ASSERT_TRUE(house.executor_client->start_plan_execution(plan));
    ASSERT_TRUE(
      plansys2::testing::wait_for(
        [&]() {return !house.executor_client->execute_and_check_plan();}, 20s));
    auto result = house.executor_client->getResult();
    ASSERT_TRUE(result.has_value());
    EXPECT_EQ(result->result, Result::FAILURE);
    // Nothing of the new plan started
    bool replaced = false;
    for (const auto & event : house.events()) {
      replaced = replaced || event.type == Event::REPLAN;
      EXPECT_FALSE(replaced && event.type == Event::START) << event.action;
    }
  }
  plansys2::drain_ros(200ms);
}

TEST(htn_execution, a_method_that_no_longer_applies_fails_its_task)
{
  {
    House house;
    ASSERT_TRUE(house.active());
    auto plan = std::optional<plansys2_msgs::msg::Plan>(house_plan());
    // After planning, the cup is no longer in the kitchen: its delivery does not apply
    ASSERT_TRUE(
      house.problem_client->removePredicate(
        parser::pddl::fromStringPredicate("(item_at cup kitchen)")));
    ASSERT_TRUE(
      house.problem_client->addPredicate(
        parser::pddl::fromStringPredicate("(item_at cup hall)")));
    EXPECT_EQ(house.execute(*plan), Result::FAILURE);
    // The task fails, before any of its actions: the trace says which and why
    bool said = false;
    for (const auto & event : house.events()) {
      if (event.type == Event::FAILURE && event.action == "(deliver cup bedroom)") {
        said = event.detail.find("deliver_item") != std::string::npos;
      }
      EXPECT_FALSE(event.type == Event::START && event.action.rfind("(pick tiago cup", 0) == 0);
    }
    EXPECT_TRUE(said);
  }
  plansys2::drain_ros(200ms);
}

TEST(htn_execution, a_hierarchical_plan_needs_the_htn_builder)
{
  {
    House house("STNBTBuilder");
    ASSERT_TRUE(house.active());
    EXPECT_NE(house.execute(house_plan()), Result::SUCCESS);
  }
  plansys2::drain_ros(200ms);
}

TEST(htn_execution, the_htn_builder_needs_a_hierarchical_plan)
{
  {
    House house;
    ASSERT_TRUE(house.active());
    auto plan = house_plan();
    plan.tasks.clear();
    EXPECT_NE(house.execute(plan), Result::SUCCESS);
    // Nothing was done
    EXPECT_TRUE(
      house.problem_client->existPredicate(
        parser::pddl::fromStringPredicate("(item_at cup kitchen)")));
  }
  plansys2::drain_ros(200ms);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
