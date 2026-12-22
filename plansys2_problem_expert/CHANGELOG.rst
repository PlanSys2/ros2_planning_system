^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package plansys2_problem_expert
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* Declared the dependencies of the launch files: ``launch`` and ``launch_ros`` (`#528 <https://github.com/PlanSys2/ros2_planning_system/issues/528>`_)

4.0.0 (2026-10-21)
------------------
* One version for Humble, Jazzy, Kilted and Lyrical (`#509 <https://github.com/PlanSys2/ros2_planning_system/pull/509>`_)
* Robust PlanSys2: one node per component, clients that wait, retry and see a lost plan (`#507 <https://github.com/PlanSys2/ros2_planning_system/pull/507>`_)
* Execute everything Kairos plans: conditional effects, durations, timed literals, object fluents, recursive derived predicates, PDDL+ and constraints (`#504 <https://github.com/PlanSys2/ros2_planning_system/pull/504>`_)
* Fixes in the executor, the build, the tests and the CI (`#502 <https://github.com/PlanSys2/ros2_planning_system/pull/502>`_)
* Fixes in the PDDL parser and the problem expert (`#498 <https://github.com/PlanSys2/ros2_planning_system/pull/498>`_)
* Domain change: done once the problem expert has the new domain (`#494 <https://github.com/PlanSys2/ros2_planning_system/pull/494>`_)
* Executor robustness: Ctrl-C, BT nodes, one-call checks, replanning (`#492 <https://github.com/PlanSys2/ros2_planning_system/pull/492>`_)
* Take back the at start effects of actions that do not end (`#486 <https://github.com/PlanSys2/ros2_planning_system/pull/486>`_)
* Problem expert client: tell a missing answer apart from "no" (`#484 <https://github.com/PlanSys2/ros2_planning_system/pull/484>`_)
* Numbers keep their precision in numeric effects and in the PDDL text (`#478 <https://github.com/PlanSys2/ros2_planning_system/pull/478>`_)
* Kairos plan solver, and Kairos as the default planner (`#465 <https://github.com/PlanSys2/ros2_planning_system/pull/465>`_)
* forall and imply in conditions, goals and effects (`#462 <https://github.com/PlanSys2/ros2_planning_system/pull/462>`_)
* Accept objects of any descendant type, not only of direct subtypes (`#461 <https://github.com/PlanSys2/ros2_planning_system/pull/461>`_)
* Negation and numeric equality in evaluate() (`#459 <https://github.com/PlanSys2/ros2_planning_system/pull/459>`_)
* Problem metric: minimize or maximize any numeric expression (`#457 <https://github.com/PlanSys2/ros2_planning_system/pull/457>`_)
* Tests discover only nodes on this host (`#455 <https://github.com/PlanSys2/ros2_planning_system/pull/455>`_)
* Replace the deprecated EventsExecutor with SingleThreadedExecutor (`#452 <https://github.com/PlanSys2/ros2_planning_system/pull/452>`_)
* ProblemExpertClient: getProblem(true) no longer returns the problem from before the client's own changes (`#440 <https://github.com/PlanSys2/ros2_planning_system/pull/440>`_)
* Reject instance names that are not PDDL names (`#429 <https://github.com/PlanSys2/ros2_planning_system/pull/429>`_)
* Use 32-bit node ids and validate trees before walking them (`#425 <https://github.com/PlanSys2/ros2_planning_system/pull/425>`_)
* Reject malformed PDDL instead of crashing (`#424 <https://github.com/PlanSys2/ros2_planning_system/pull/424>`_)
* Update domain during execution (`#414 <https://github.com/PlanSys2/ros2_planning_system/pull/414>`_)
* Contributors: Francisco Martín Rico

3.1.0 (2026-07-28)
------------------
* Deprecate BTAction with rate. Fix all warnings
* Merge pull request `#392 <https://github.com/PlanSys2/ros2_planning_system/issues/392>`_ from fmrico/fix_ci_2
  Fix ci 2
* Set C++23 as default
* derived_name.name -> derived_name.predicate.name
* fix evaluate_not test
* Added optional dependency
* Improve doc for domain and problem
* Doc for problem expert
* Merge branch 'rolling' into getExpr
* Contributors: Alberto Tudela, Eshan Savla, Francisco Martín Rico, Gustavo, Gustavo Rezende

3.0.0 (2025-06-06)
------------------
* Remove unnecessary depends
* Revamp CMake and clean unused headers
* Update install
* Remove unused dependencies
* Update CMakeLists to manage dependencies more efficiently in various packages.
* Update CI adding BT.CPP as source dependecy
* Fix deprecation of ament_target_dependencies
* Multiple plans and replanning stability
* Linting and fixing tests
* Add getProblemWithTimestamp to Problem Expert
* Replanning
* Adaptation of the rest of the packages
* Add chached getDomain() and getProblem()
* Add chached getDomain()
* Change to EventsExecutor
* 🎨 linter for plansys2_pddl_parser
* Add support for ParamExpression and ConstExpression
* Support for existential preconditions
* evaluate exists use_state==false
* fix code style
* evaluate exsits w/ problem_client
* add replace_children_param
* Support negation of CompositeExpression
* Add support for derived predicates
* return derived predicates in getPredicates
* add cart_produdct and replace_children_param
* fix bug in ParamExpression getTree
* support for ParamExpression and ConstExpression
* add test for negated comp expression
* negate evaluation of comp expression
* add test problem_expert.exist_precidate
* in existPredicate check if derived predicate is satisfied
* Fix to have constants and numeric fluents in the goal
* Fix CI after BT-CPP v4
* Remove cmake warning
* Fixed support for constants in predicates/functions/goals more fixes
* Fixed support for constants in predicates/functions/goals
* Use separate problem pddl for problem expert.
* Make problemExpert case-insensitive to Instance types
* Use separate problem pddl for problem expert.
* Fix goal structure issue 205
* Minor changes to the tests to comply with some change in the generated output
* Fixed some errors and some tests to comply with the revised output
* Duplicate instances
* Check instance types and associated tests
* [problem_expert] AddInstance successeeds if instance already exists
* Fixed support for the complex goal parsing both from the terminal and from file
* [problem_expert] AddInstance successeeds if instance already exists
* Contributors: Alberto Tudela, Ashton Larkin, Francisco Martín Rico, Gustavo, Josh Zapf, Marco Roveri, Mostafa Gomaa, Splinter1984, adfea625


2.0.9 (2022-07-10)
------------------
* Humble Upgrade
* Fix possible bug https://github.com/ros2/rclcpp/issues/1968
* Contributors: Francisco Martín Rico

2.0.8 (2022-05-04)
------------------

2.0.7 (2022-05-04)
------------------

2.0.6 (2022-05-03)
------------------

2.0.5 (2022-05-03)
------------------
* Fix ROS2 Buildfarm error due to Threads
* Contributors: Francisco Martín Rico, Jake Keller

2.0.4 (2022-05-03)
------------------
* Fix version
* Fix ROS2 Buildfarm error due to Threads
* Merge branch 'IntelligentRoboticsLabs:master' into master
* Contributors: Francisco Martín Rico, Jake Keller

2.0.3 (2022-04-03)
------------------
* Fix conflicts
* Qt5 dependencies
* Contributors: Francisco Martín Rico

2.0.2 (2022-04-03)
------------------
* Full supportr for (= _ _) PDDL constraints, added possibility to refer to constants, added initial test cases
* set_decimal_precision: Use std::setprecision to avoid incompatible scientific notation.
* [problem_expert] clearGoal on clearing knowledge
* [problem_expert] test constants parsing as part of problem
* [problem_expert] add constants as instances while parsing problem.pddl
* Contributors: Francisco Martín Rico, Jake Keller, Josh Zapf, Marco Roveri, Mostafa Gomaa

2.0.1 (2022-02-03)
------------------
* Update deprecated APIs in launchers and parameters
* get-domain-name: Added service for retrieving domain name. Concatenating domain names when using multiple domains.
* Update launcher param names
* remove-invalid-goals: Removing invalid goals when instances are removed. Keep track of update time in problem expert.
* Merge galactic-devel
* Contributors: Francisco Martín Rico, Josh Zapf

2.0.0 (2021-07-04)
------------------
* Compile for ROS2 Galactic
* Contributors: Francisco Martín Rico, Jonatan Olofsson

1.0.10 (2021-07-03)
-------------------
* Remove node parameter in client constructors
* Adding comments specifying how the syntax is wrong in unexpected_syntax problem file.
* Adding unit tests for new functions in plansys2_problem_expert.
* Add ability to read in pddl problem files to plansys2 and a new AddProblem service to the plansys2_problem_expert.
  Adding problem_file node parameter to plansys2_problem_expert to load a single problem file at launch.
* ros2-plan-msg: Adding functions to plansys2_msgs/Knowledge message.
* pddl-tree-messages: Deleting unused function declarations. Adding explicit specifier to single param constructors in plansys2_core/Types.hpp.
* Suggestion for `#118 <https://github.com/IntelligentRoboticsLabs/ros2_planning_system/issues/118>`_
* pddl-tree-messages: Extending action string parsing utilities in plansys2_problem_expert/Utils.cpp.
* pddl-tree-messages: Performing some minor cleanup.
* pddl-tree-messages: Using explicit specifier for single parameter constructors in plansys2_core/Types.hpp.
* pddl-tree-messages: Replacing user access function calls with shorter versions where possible.
* pddl-tree-messages: Adding user access functions to domain expert client.
* pddl-tree-messages: Adding goal user access functions to problem expert client.
* pddl-tree-messages: Adding predicate user access functions to problem expert client.
* pddl-tree-messages: Adding predicate user access functions to problem expert client.
* pddl-tree-messages: Using helper functions in problem expert client to handle user interactions.
* pddl-tree-messages: Updating getInstance and getInstances calls to use helper classes.
* pddl-tree-messages: Updating addInstance and removeInstance calls to use helper classes.
* pddl-tree-messages: Replacing hard coded node equality check with function call.
* pddl-tree-messages: Using ROS messages to define the PDDL construct trees.
* Adding support for PDDL addition and subtraction expressions. Courtesy of @jjzapf
* Update version
* Contributors: Alexander Xydes, Francisco Martín Rico, Josh Zapf

1.0.9 (2021-03-15)
------------------

1.0.8 (2021-03-12)
------------------
* Add unit test checking that an empty goal is not valid.
* Add check for empty pointer prior to accessing pointer. Applies to checking the tree types of a predicate, involved in checking if a goal is valid.
* Fix typo in comment string to stop LCOV exclusion block.
* Update API for FutureReturnCode
* Action execution refactoring
* Adding unit tests for the Utils file. Fixing bug in plansys2_pddl_parser when getting predicate or function name that has no params it used to include the closing parenthesis in the name, which was incorrect. Making truth value false for expression arithmetic variants. fixing bug: not applying function modifier if trying to divide by zero.
* Adding isGoalSatisfied function and unit tests to the problem expert api.
* Moving Utils file to plansys2_problem_expert since all the functions are checking information in the problem or modifying the problem.
* Fixing typo in message name.
* Add support for numeric conditions and effects.
* Publish knownledge content
* PDDL transparent merge
* Fix the call of the get_problem_instance service
* Contributors: Alexander Xydes, Fabrice Larribe, Francisco Martin Rico, Josh Zapf, Thomas Denewiler

1.0.7 (2021-01-04)
------------------
* Making explicit dependencies
* Contributors: Francisco Martín Rico
1.0.6 (2020-12-29)
------------------

1.0.5 (2020-12-28)
------------------
* Migration to c++17
* Contributors: Francisco Martín Rico

1.0.4 (2020-12-24)
------------------

1.0.3 (2020-12-23)
------------------

1.0.2 (2020-12-23)
------------------
* Plan solvers as plugins
* Contributors: Fabrice Larribe, Francisco Martin Rico, f269858

1.0.1 (2020-07-19)
------------------

1.0.0 (2020-07-19)
------------------
* Foxy initial version
* Contributors: Francisco Martin Rico


0.0.8 (2020-07-18)
------------------
* Boost:optional
* Contributors: Francisco Martin Rico

0.0.7 (2020-03-26)
------------------
* Fix warning in last cmake versions
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* Contributors: Francisco Martín Rico
0.0.6 (2020-03-23)
------------------
* Run in separate namespaces. Monolothic node
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* Add multi domain
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* Contributors: Francisco Martin Rico

0.0.5 (2020-01-12)
------------------

0.0.4 (2020-01-09)
------------------
* Adding missing action dependencies
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* Contributors: Francisco Martín Rico
0.0.3 (2020-01-09)
------------------

0.0.2 (2020-01-08)
------------------
* Merge pull request `#16 <https://github.com/IntelligentRoboticsLabs/ros2_planning_system/issues/16>`_ from IntelligentRoboticsLabs/pddl_parser_rename
  Rename pddl_parser
* Rename pddl_parser
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* Merge pull request `#8 <https://github.com/IntelligentRoboticsLabs/ros2_planning_system/issues/8>`_ from IntelligentRoboticsLabs/patrol_example
  Patrol example
* Patrol example
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* Packages.xml description
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* Adding documentation
  Signed-off-by: Francisco Martin Rico <fmartin@gsyc.urjc.es>
* Setting CI
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* Setting CI
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* Setting CI
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* Setting CI
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* Execute actions independiently. Example
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* Change to lowercasegit
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* First version of planner complete
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* Update notification in problem
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* Problem expert complete with terminal support
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* Problem expert client and node
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* Goals in problem generation
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* ProblemExpert local complete
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* Using shred_ptr. First commit Problem
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* Predicate Tree and types changed
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* Contributors: Francisco Martin Rico
