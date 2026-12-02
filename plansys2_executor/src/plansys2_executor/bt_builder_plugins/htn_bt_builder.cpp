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

#include "plansys2_executor/bt_builder_plugins/htn_bt_builder.hpp"

#include <algorithm>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "plansys2_pddl_parser/Utils.hpp"
#include "plansys2_problem_expert/Utils.hpp"

namespace plansys2
{

namespace
{

// The same time: the times of the items are float32 (2e-6 apart at 25 s, 6e-5 at 1000 s) and
// the plan's happenings 0.001 apart
constexpr double kSame = 5e-4;

// The text of an XML attribute
std::string escaped(const std::string & text)
{
  std::string out;
  for (char c : text) {
    switch (c) {
      case '<': out += "&lt;"; break;
      case '>': out += "&gt;"; break;
      case '&': out += "&amp;"; break;
      case '"': out += "&quot;"; break;
      default: out += c;
    }
  }
  return out;
}

bool is_item(const std::string & ref) {return ref.rfind("item:", 0) == 0;}

size_t item_of(const std::string & ref) {return std::stoul(ref.substr(5));}

}  // namespace

void HTNBTBuilder::initialize(
  const std::string & bt_action_1, const std::string & bt_action_2, int precision)
{
  (void)bt_action_2;
  action_time_precision_ = precision;
  bt_action_ = !bt_action_1.empty() ? bt_action_1 :
    R""""(
<Sequence name="ACTION_ID">
WAIT_PREV_ACTIONS
  <WaitAtStartReq action="ACTION_ID"/>
  <ApplyAtStartEffect action="ACTION_ID"/>
  <ReactiveSequence name="ACTION_ID">
      <CheckOverAllReq action="ACTION_ID"/>
      <ExecuteAction action="ACTION_ID"/>
  </ReactiveSequence>
WAIT_BEFORE_END
  <CheckAtEndReq action="ACTION_ID"/>
  <ApplyAtEndEffect action="ACTION_ID"/>
</Sequence>
)"""";
}

namespace
{

// "name arg1 arg2", or the bare name if an argument is a variable (inside a quantifier)
std::string fact_key(const plansys2_msgs::msg::Node & node)
{
  std::string key = node.name;
  for (const auto & param : node.parameters) {
    if (param.name.empty() || param.name.front() == '?') {
      return node.name;
    }
    key += " " + param.name;
  }
  return key;
}

std::string name_of(const std::string & key) {return key.substr(0, key.find(' '));}

bool touch(const std::set<std::string> & a, const std::set<std::string> & b)
{
  for (const auto & x : a) {
    // The same fact, or all the facts of its name on one side
    if (b.count(x) > 0 || b.count(name_of(x)) > 0) {
      return true;
    }
    if (x.find(' ') == std::string::npos) {
      for (const auto & y : b) {
        if (name_of(y) == x) {
          return true;
        }
      }
    }
  }
  return false;
}

}  // namespace

bool HTNBTBuilder::Facts::interferes(const Facts & other) const
{
  if (unknown || other.unknown) {
    return true;
  }
  return touch(writes, other.writes) || touch(writes, other.reads) || touch(reads, other.writes);
}

HTNBTBuilder::Facts HTNBTBuilder::facts_of(const plansys2_msgs::msg::Tree & tree, bool effect)
{
  Facts facts;
  for (const auto & node : tree.nodes) {
    if (node.node_type == plansys2_msgs::msg::Node::PREDICATE ||
      node.node_type == plansys2_msgs::msg::Node::FUNCTION)
    {
      // In an effect every fact counts as written: those it only reads (a condition of a
      // conditional effect, the terms of an expression) are few, and this is the safe side
      (effect ? facts.writes : facts.reads).insert(fact_key(node));
    }
  }
  return facts;
}

bool HTNBTBuilder::ends_before(size_t j, size_t i) const
{
  const auto & a = plan_.items[j];
  const auto & b = plan_.items[i];
  return a.time + a.duration <= b.time + kSame && (a.time < b.time - kSame || j < i);
}

void HTNBTBuilder::order_what_interferes()
{
  const size_t n = plan_.items.size();
  before_start_.assign(n, "");
  before_end_.assign(n, "");
  before_check_.clear();
  check_facts_.clear();

  // What each happening reads and writes: given, from the actions of the executor, or unknown
  Facts unknown;
  unknown.unknown = true;
  facts_.assign(n, {unknown, unknown});
  std::set<std::string> derived;
  if (given_facts_ && given_facts_->size() == n) {
    facts_ = *given_facts_;
  } else if (action_map_) {
    for (const auto & d : domain_client()->getDerivedPredicates()) {
      derived.insert(d.predicate.name);
    }
    for (size_t i = 0; i < n; ++i) {
      const auto found = action_map_->find(to_action_id(plan_.items[i], action_time_precision_));
      if (found == action_map_->end() || found->second.action_info.is_empty()) {
        continue;
      }
      const auto & info = found->second.action_info;
      auto add = [](Facts & to, const Facts & from) {
          to.reads.insert(from.reads.begin(), from.reads.end());
          to.writes.insert(from.writes.begin(), from.writes.end());
        };
      Facts start, end;
      add(start, facts_of(info.get_at_start_requirements(), false));
      add(start, facts_of(info.get_overall_requirements(), false));
      add(start, facts_of(info.get_at_start_effects(), true));
      add(end, facts_of(info.get_at_end_requirements(), false));
      add(end, facts_of(info.get_overall_requirements(), false));
      add(end, facts_of(info.get_at_end_effects(), true));
      facts_[i] = {start, end};
    }
  }
  // What reads a derived predicate reads what it is derived from: anything, for what we know
  auto reads_derived = [&](const Facts & f) {
      return std::any_of(
        f.reads.begin(), f.reads.end(), [&](const std::string & key) {
          return derived.count(name_of(key)) > 0;
        });
    };
  for (auto & [start, end] : facts_) {
    start.unknown = start.unknown || reads_derived(start);
    end.unknown = end.unknown || reads_derived(end);
  }

  auto id = [&](size_t i) {return escaped(to_action_id(plan_.items[i], action_time_precision_));};
  auto wait_start = [&](size_t j) {
      return add_tabs(1) + "<WaitActionStart action=\"" + id(j) + "\"/>\n";
    };
  auto wait_end = [&](size_t j) {
      return add_tabs(1) + "<WaitAction action=\"" + id(j) + "\"/>\n";
    };
  auto start_of = [&](size_t i) {return static_cast<double>(plan_.items[i].time);};
  auto end_of = [&](size_t i) {
      return static_cast<double>(plan_.items[i].time) + plan_.items[i].duration;
    };

  // Two actions that overlap: the tree orders neither, and the plan orders their starts and
  // their ends by its times
  for (size_t i = 0; i < n; ++i) {
    for (size_t j = 0; j < n; ++j) {
      if (i == j || ends_before(j, i) || ends_before(i, j)) {
        continue;
      }
      // What of j comes before what of i
      if (start_of(j) < start_of(i) - kSame && facts_[j].first.interferes(facts_[i].first)) {
        before_start_[i] += wait_start(j);
      }
      if (start_of(j) < end_of(i) - kSame && facts_[j].first.interferes(facts_[i].second)) {
        before_end_[i] += wait_start(j);
      }
      if (end_of(j) < end_of(i) - kSame && facts_[j].second.interferes(facts_[i].second)) {
        before_end_[i] += wait_end(j);
      }
    }
  }

  // A method applied while an action runs, or between what happens at one time: after that
  // start, before that end
  for (const auto & task : plan_.tasks) {
    if (!checked_in_tree(task)) {
      continue;
    }
    Facts check = facts_of(parser::pddl::fromString(task.precondition), false);
    check.unknown = reads_derived(check);
    check_facts_[task.id] = check;
    for (size_t i = 0; i < n; ++i) {
      if (started_before(task, i) && !ended_before(task, i)) {
        if (facts_[i].first.interferes(check)) {
          before_check_[task.id] += add_tabs(1) + "<WaitActionStart action=\"" + id(i) + "\"/>\n";
        }
        if (facts_[i].second.interferes(check)) {
          before_end_[i] += add_tabs(1) + "<WaitMethodCheck id=\"" + escaped(task.id) + "\"/>\n";
        }
      }
    }
  }
}

std::string HTNBTBuilder::stale() const
{
  const size_t n = plan_.items.size();
  auto done = [&](size_t i) {return done_items_.count(i) > 0;};
  auto started = [&](size_t i) {return done(i) || going_on_items_.count(i) > 0;};
  auto start_of = [&](size_t i) {return static_cast<double>(plan_.items[i].time);};
  auto end_of = [&](size_t i) {
      return static_cast<double>(plan_.items[i].time) + plan_.items[i].duration;
    };
  auto id = [&](size_t i) {return to_action_id(plan_.items[i], action_time_precision_);};
  // Something not started, or not ended, that the plan has before an end that has taken place
  for (size_t i = 0; i < n; ++i) {
    if (!done(i)) {
      continue;
    }
    for (size_t j = 0; j < n; ++j) {
      if (j == i) {
        continue;
      }
      if (!started(j) && start_of(j) < end_of(i) - kSame &&
        facts_[j].first.interferes(facts_[i].second))
      {
        return id(i) + " has ended, and the plan starts " + id(j) + " before that";
      }
      if (!done(j) && end_of(j) < end_of(i) - kSame &&
        facts_[j].second.interferes(facts_[i].second))
      {
        return id(i) + " has ended, and the plan ends " + id(j) + " before that";
      }
    }
  }
  // A method that the plan applies before a start or an end that has taken place
  for (const auto & [task_id, check] : check_facts_) {
    const auto & task = *tasks_.at(task_id);
    for (size_t i = 0; i < n; ++i) {
      if (started(i) && !started_before(task, i) && check.interferes(facts_[i].first)) {
        return id(i) + " has started, and the plan applies " + task.method + " to " +
               task.task + " before that";
      }
      if (done(i) && !ended_before(task, i) && check.interferes(facts_[i].second)) {
        return id(i) + " has ended, and the plan applies " + task.method + " to " +
               task.task + " before that";
      }
    }
  }
  // Two that ended in the other order
  for (size_t a = 0; a < done_order_.size(); ++a) {
    for (size_t b = a + 1; b < done_order_.size(); ++b) {
      const size_t first = done_order_[a];
      const size_t second = done_order_[b];
      if (first < n && second < n && end_of(second) < end_of(first) - kSame &&
        facts_[first].second.interferes(facts_[second].second))
      {
        return id(first) + " ended before " + id(second) + ", and in the plan it ends after";
      }
    }
  }
  return "";
}

std::optional<std::vector<size_t>> HTNBTBuilder::total_order(
  size_t subtasks, const std::vector<uint32_t> & ordering)
{
  std::vector<std::vector<size_t>> after(subtasks);
  std::vector<size_t> pending(subtasks, 0);
  for (size_t k = 0; k + 1 < ordering.size(); k += 2) {
    if (ordering[k] >= subtasks || ordering[k + 1] >= subtasks) {
      return std::nullopt;
    }
    after[ordering[k]].push_back(ordering[k + 1]);
    ++pending[ordering[k + 1]];
  }
  // A total order is the one way to sort them: at each step a single subtask is free
  std::vector<size_t> order;
  std::vector<bool> done(subtasks, false);
  while (order.size() < subtasks) {
    std::optional<size_t> next;
    for (size_t s = 0; s < subtasks; ++s) {
      if (!done[s] && pending[s] == 0) {
        if (next) {
          return std::nullopt;  // two could go first
        }
        next = s;
      }
    }
    if (!next) {
      return std::nullopt;  // a cycle
    }
    done[*next] = true;
    order.push_back(*next);
    for (size_t b : after[*next]) {
      --pending[b];
    }
  }
  return order;
}

std::vector<size_t> HTNBTBuilder::ended_by(double time, size_t item) const
{
  const size_t n = plan_.items.size();
  auto end = [&](size_t j) {return plan_.items[j].time + plan_.items[j].duration;};
  std::vector<size_t> before;
  for (size_t j = 0; j < n; ++j) {
    if (j != item && end(j) <= time + kSame &&
      (item >= n || plan_.items[j].time < time - kSame || j < item))
    {
      before.push_back(j);
    }
  }
  return last_of(before);
}

std::vector<size_t> HTNBTBuilder::last_of(const std::vector<size_t> & items) const
{
  auto end = [&](size_t j) {return plan_.items[j].time + plan_.items[j].duration;};
  std::vector<size_t> out;
  for (size_t j : items) {
    const bool implied = std::any_of(
      items.begin(), items.end(), [&](size_t k) {
        return k != j && plan_.items[k].time + kSame >= end(j) &&
               (plan_.items[k].time > end(j) + kSame || k > j);
      });
    if (!implied) {
      out.push_back(j);
    }
  }
  return out;
}

bool HTNBTBuilder::started_before(
  const plansys2_msgs::msg::PlanTask & task, size_t item) const
{
  const double start = plan_.items[item].time;
  if (start < task.applied - kSame) {
    return true;
  }
  // At that very time: after the method, unless the plan says otherwise
  const auto & said = task.applied_after_start_of;
  return start <= task.applied + kSame &&
         std::find(said.begin(), said.end(), item) != said.end();
}

bool HTNBTBuilder::ended_before(const plansys2_msgs::msg::PlanTask & task, size_t item) const
{
  const double end = static_cast<double>(plan_.items[item].time) + plan_.items[item].duration;
  if (end < task.applied - kSame) {
    return true;
  }
  // At that very time: before the method if it had started, unless the plan says otherwise
  const auto & said = task.applied_before_end_of;
  return end <= task.applied + kSame && started_before(task, item) &&
         std::find(said.begin(), said.end(), item) == said.end();
}

std::vector<size_t> HTNBTBuilder::ended_before(const plansys2_msgs::msg::PlanTask & task) const
{
  std::vector<size_t> before;
  for (size_t j = 0; j < plan_.items.size(); ++j) {
    if (ended_before(task, j)) {
      before.push_back(j);
    }
  }
  return last_of(before);
}

std::string HTNBTBuilder::waits_xml(const std::vector<size_t> & items, int depth) const
{
  std::string out;
  for (size_t before : items) {
    out += add_tabs(depth) + "<WaitAction action=\"" +
      escaped(to_action_id(plan_.items[before], action_time_precision_)) + "\"/>\n";
  }
  return out;
}

std::string HTNBTBuilder::action_xml(size_t item, int depth) const
{
  if (done_items_.count(item) > 0) {
    // Done before this plan arrived: it is in the plan, not in the tree
    return add_tabs(depth) + "<AlwaysSuccess name=\"" +
           escaped(to_action_id(plan_.items[item], action_time_precision_)) + "\"/>\n";
  }
  std::string text = bt_action_;
  replace(text, "ACTION_ID", escaped(to_action_id(plan_.items[item], action_time_precision_)));
  std::string waits = waits_xml(waits_[item], 1);
  for (const auto & id : checks_[item]) {
    waits += add_tabs(1) + "<WaitMethodCheck id=\"" + escaped(id) + "\"/>\n";
  }
  waits += before_start_[item];
  replace(text, "WAIT_PREV_ACTIONS", waits);
  // Before its end: where the template says, or before its at end requirements
  if (text.find("WAIT_BEFORE_END") != std::string::npos) {
    replace(text, "WAIT_BEFORE_END", before_end_[item]);
  } else if (!before_end_[item].empty()) {
    auto at = text.find("<CheckAtEndReq");
    at = at != std::string::npos ? at : text.find("<ApplyAtEndEffect");
    if (at == std::string::npos) {
      std::cerr << "HTNBTBuilder: the action tree has no at end effects to wait before" <<
        std::endl;
    } else {
      text.insert(text.rfind('\n', at) + 1, before_end_[item]);
    }
  }
  std::string out;
  std::istringstream lines(text);
  for (std::string line; std::getline(lines, line); ) {
    if (!line.empty()) {
      out += add_tabs(depth) + line + "\n";
    }
  }
  return out;
}

bool HTNBTBuilder::checked_in_tree(const plansys2_msgs::msg::PlanTask & task) const
{
  if (task.precondition.empty()) {
    return false;
  }
  // On a replan, a method applied before anything of the new plan starts was applied in the
  // state the planner started from: the one before the actions that go on began, which have
  // changed it since. It is checked there, when the tree is built: not in the tree if it holds
  for (size_t i = 0; i < plan_.items.size(); ++i) {
    if (started_before(task, i)) {
      return true;
    }
  }
  return !(has_initial_state() && holds_initially(task.precondition));
}

std::vector<std::string> HTNBTBuilder::checks_before(size_t item) const
{
  // The methods applied before the action starts, whose check is in the tree. Not those
  // applied before an action it waits for starts: that one waits for them
  std::vector<std::string> out;
  for (const auto & task : plan_.tasks) {
    if (started_before(task, item)) {
      continue;
    }
    const bool implied = std::any_of(
      waits_[item].begin(), waits_[item].end(), [&](size_t j) {
        return !started_before(task, j);
      });
    if (!implied && checked_in_tree(task)) {
      out.push_back(task.id);
    }
  }
  return out;
}

bool HTNBTBuilder::holds_initially(const std::string & precondition) const
{
  auto predicates = initial_predicates();
  auto functions = initial_functions();
  return plansys2::check(parser::pddl::fromString(precondition), predicates, functions);
}

std::string HTNBTBuilder::task_xml(const std::string & id, int depth) const
{
  const plansys2_msgs::msg::PlanTask & task = *tasks_.at(id);
  const std::string name = task.task.empty() ? "initial task network" :
    task.task + " ← " + task.method;
  std::string out = add_tabs(depth) + "<Sequence name=\"" + escaped(name) + "\">\n";
  if (checked_in_tree(task)) {
    // In the state the plan applied the method in: once what ended by then has ended
    out += waits_xml(ended_before(task), depth + 1);
    const auto more = before_check_.find(task.id);
    if (more != before_check_.end()) {
      std::istringstream lines(more->second);
      for (std::string line; std::getline(lines, line); ) {
        out += add_tabs(depth) + line + "\n";
      }
    }
    out += add_tabs(depth + 1) + "<CheckMethodPrecondition task=\"" + escaped(task.task) +
      "\" method=\"" + escaped(task.method) + "\" precondition=\"" +
      escaped(task.precondition) + "\" id=\"" + escaped(task.id) + "\"/>\n";
  }
  auto child = [&](const std::string & ref, int d) {
      return is_item(ref) ? action_xml(item_of(ref), d) : task_xml(ref, d);
    };
  const auto order = total_order(task.subtasks.size(), task.ordering);
  if (task.subtasks.empty()) {
    out += add_tabs(depth + 1) + "<AlwaysSuccess/>\n";
  } else if (order) {
    // One after another, as the method orders them
    for (size_t s : *order) {
      out += child(task.subtasks[s], depth + 1);
    }
  } else {
    // At once where the method does not order them: the actions wait for what the plan put
    // before them
    out += add_tabs(depth + 1) + "<Parallel success_count=\"" +
      std::to_string(task.subtasks.size()) + "\" failure_count=\"1\">\n";
    for (const auto & ref : task.subtasks) {
      out += child(ref, depth + 2);
    }
    out += add_tabs(depth + 1) + "</Parallel>\n";
  }
  out += add_tabs(depth) + "</Sequence>\n";
  return out;
}

std::string HTNBTBuilder::get_tree(const plansys2_msgs::msg::Plan & current_plan)
{
  plan_ = current_plan;
  tasks_.clear();
  if (plan_.tasks.empty()) {
    std::cerr << "HTNBTBuilder: the plan has no decomposition: it needs an HDDL planner" <<
      std::endl;
    return "";
  }
  for (const auto & task : plan_.tasks) {
    tasks_[task.id] = &task;
  }
  // Every subtask is a task of the plan or one of its actions
  for (const auto & task : plan_.tasks) {
    for (const auto & ref : task.subtasks) {
      if (is_item(ref) ? item_of(ref) >= plan_.items.size() : tasks_.count(ref) == 0) {
        std::cerr << "HTNBTBuilder: " << ref << " is not in the plan" << std::endl;
        return "";
      }
    }
  }
  // Each action waits for those that end before it starts
  waits_.assign(plan_.items.size(), {});
  for (size_t i = 0; i < plan_.items.size(); ++i) {
    waits_[i] = ended_by(plan_.items[i].time, i);
  }
  // And for the checks of the methods applied before it: what it changes could break them
  checks_.assign(plan_.items.size(), {});
  for (size_t i = 0; i < plan_.items.size(); ++i) {
    checks_[i] = checks_before(i);
  }
  order_what_interferes();
  if (const std::string why = stale(); !why.empty()) {
    std::cerr << "HTNBTBuilder: the new plan is stale: " << why << std::endl;
    return "";
  }
  return std::string("<root BTCPP_format=\"4\" main_tree_to_execute=\"MainTree\">\n") +
         add_tabs(1) + "<BehaviorTree ID=\"MainTree\">\n" +
         task_xml(plan_.tasks.front().id, 2) +
         add_tabs(1) + "</BehaviorTree>\n</root>\n";
}

std::string HTNBTBuilder::get_dotgraph(
  std::shared_ptr<std::map<std::string, ActionExecutionInfo>> action_map, bool enable_legend,
  bool enable_print_graph)
{
  (void)enable_legend;
  // The decomposition: tasks as boxes with their method, actions coloured by their state
  std::stringstream ss;
  ss << "digraph plan {\n";
  for (size_t t = 0; t < plan_.tasks.size(); ++t) {
    const auto & task = plan_.tasks[t];
    ss << "\"" << task.id << "\" [shape=box,label=\"" <<
      (task.task.empty() ? std::string("initial task network") : task.task + "\\n" + task.method) <<
      "\"];\n";
    for (const auto & ref : task.subtasks) {
      ss << "\"" << task.id << "\" -> \"" << ref << "\";\n";
    }
  }
  for (size_t i = 0; i < plan_.items.size(); ++i) {
    const auto id = to_action_id(plan_.items[i], action_time_precision_);
    ss << "\"item:" << i << "\" [label=\"" << plan_.items[i].action << "\",style=filled";
    auto status = ActionExecutor::IDLE;
    if (action_map) {
      auto it = action_map->find(id);
      if (it != action_map->end() && it->second.action_executor) {
        status = it->second.action_executor->get_internal_status();
      }
    }
    switch (status) {
      case ActionExecutor::RUNNING: ss << ",color=blue,fillcolor=skyblue"; break;
      case ActionExecutor::SUCCESS: ss << ",color=green4,fillcolor=seagreen2"; break;
      case ActionExecutor::FAILURE:
      case ActionExecutor::CANCELLED: ss << ",color=red,fillcolor=pink"; break;
      default: ss << ",color=yellow3,fillcolor=lightgoldenrod1"; break;
    }
    ss << "];\n";
  }
  ss << "}\n";
  if (enable_print_graph) {
    std::cout << ss.str() << std::endl;
  }
  return ss.str();
}

}  // namespace plansys2
