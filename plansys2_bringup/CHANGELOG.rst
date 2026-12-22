^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package plansys2_bringup
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* Added ``plansys2_bringup_launch_composable.py``, which loads PlanSys2 (and optionally a ``BTAction``) as components in a multi-threaded container with intra-process communication, and a test that plans and executes with it.

4.0.0 (2026-10-21)
------------------
* One version for Humble, Jazzy, Kilted and Lyrical (`#509 <https://github.com/PlanSys2/ros2_planning_system/pull/509>`_)
* Robust PlanSys2: one node per component, clients that wait, retry and see a lost plan (`#507 <https://github.com/PlanSys2/ros2_planning_system/pull/507>`_)
* Execute everything Kairos plans: conditional effects, durations, timed literals, object fluents, recursive derived predicates, PDDL+ and constraints (`#504 <https://github.com/PlanSys2/ros2_planning_system/pull/504>`_)
* Fixes in the executor, the build, the tests and the CI (`#502 <https://github.com/PlanSys2/ros2_planning_system/pull/502>`_)
* Clean Ctrl-C with a plan in execution (`#475 <https://github.com/PlanSys2/ros2_planning_system/pull/475>`_)
* Optional problem_file in both bringups (`#476 <https://github.com/PlanSys2/ros2_planning_system/pull/476>`_)
* Domain validation independent of the executor, and one executor per node in the monolithic bringup (`#473 <https://github.com/PlanSys2/ros2_planning_system/pull/473>`_)
* Lifecycle manager: bounded waits and checked states at startup (`#471 <https://github.com/PlanSys2/ros2_planning_system/pull/471>`_)
* Monolithic bringup: a multi-threaded executor, so the planner does not block the rest (`#469 <https://github.com/PlanSys2/ros2_planning_system/pull/469>`_)
* Kairos plan solver, and Kairos as the default planner (`#465 <https://github.com/PlanSys2/ros2_planning_system/pull/465>`_)
* Make STNBTBuilder work again (`#453 <https://github.com/PlanSys2/ros2_planning_system/pull/453>`_)
* Replace the deprecated EventsExecutor with SingleThreadedExecutor (`#452 <https://github.com/PlanSys2/ros2_planning_system/pull/452>`_)
* Contributors: Francisco Martín Rico

3.1.0 (2026-07-28)
------------------
* Set C++23 as default
* Fix formats
* Contributors: Alberto Tudela, Eshan Savla, Francisco Martín Rico, Gustavo, Gustavo Rezende

3.0.0 (2025-06-06)
------------------
* Revamp CMake and clean unused headers
* Update CMakeLists to manage dependencies more efficiently in various packages.
* Update CI adding BT.CPP as source dependency
* Fix deprecation of ament_target_dependencies
* Multiple plans and replanning stability
* Option to execute in Real Time
* Remove unnecessary specification for C++17
* Change to EventsExecutor
* Add parameter for timeout of plan solver
* Integrated feedback, and fixes to have tests to pass
* Added support for configuring the planner timeout
* Use separate problem pddl for problem expert.
* Use separate problem pddl for problem expert.
* Simplifying bound checkin logic.
* Fix bt node
* Make explicit which BTCreator is being used
* New BT Builder and Plugin Interface
* bt-builder-plugins: Setting default BT builder plugin to SimpleBTBuilder.
* bt-builder-plugins: Creating BT builder plugin interface. Moving current BT builder to plugin named SimpleBTBuilder. Adding new and improved STN-based BT builder plugin named STNBTBuilder.
* add system status check
* revert if statement
* Merge remote-tracking branch 'upstream/master'
* Contributors: Alberto Tudela, Francisco Martín Rico, Josh Zapf, Marco Roveri, Splinter1984, adfea625

2.0.9 (2022-07-10)
------------------
* Expose lifecyclemanager timeout as a parameter, other misc fixes/features
* Change bringup node to return an error on failure
* Add timeout to startup_function
* Rename function 'startup_script'
* change 'startup_script'... function return to bool
* Contributors: Francisco Martín Rico, Jake Keller

2.0.8 (2022-05-04)
------------------

2.0.7 (2022-05-04)
------------------

2.0.6 (2022-05-03)
------------------

2.0.5 (2022-05-03)
------------------

2.0.4 (2022-05-03)
------------------
* Fix version
* Fix ROS2 Buildfarm error due to Threads
* Contributors: Francisco Martín Rico

2.0.3 (2022-04-03)
------------------

2.0.2 (2022-04-03)
------------------

2.0.1 (2022-02-03)
------------------
* Update deprecated APIs in launchers and parameters
* Update launcher param names
* Merge galactic-devel
* Contributors: Francisco Martín Rico

2.0.0 (2021-07-04)
------------------
* Compile for ROS2 Galactic
* Contributors: Francisco Martín Rico, Jonatan Olofsson

1.0.10 (2021-07-03)
-------------------
* pddl-tree-messages: Merging master and resolving conflicts.
* Using custom behavior tree to enable action timeouts.
* pddl-tree-messages: Merging upstream master and resolving conflicts.
* Making TFD plugin type match popf.
* linting
* Configurable action BT
* Configurable BT Action
* Update version
* Contributors: Alexander Xydes, Francisco Martín Rico, Josh Zapf

1.0.9 (2021-03-15)
------------------

1.0.8 (2021-03-12)
------------------
* Update API for FutureReturnCode
* Add support for numeric conditions and effects.
* Contributors: Fabrice Larribe, Francisco Martin Rico, Josh Zapf

1.0.7 (2021-01-04)
------------------

1.0.6 (2020-12-29)
------------------
* Disable boost functions
* Contributors: Francisco Martín Rico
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
* Contributors: Fabrice Larribe, Francisco Martin Rico, Stephen Balakirsky

1.0.1 (2020-07-19)
------------------

1.0.0 (2020-07-19)
------------------
* Foxy initial version
* Boost:optional
* Contributors: Francisco Martin Rico

0.0.8 (2020-07-18)
------------------
* Foxy initial version
* Contributors: Francisco Martin Rico

0.0.7 (2020-03-26)
------------------
* Fix warning in last cmake versions
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* Contributors: Francisco Martín Rico
0.0.6 (2020-03-23)
------------------
* Make mandatory to specify model
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* Run in separate namespaces. Monolothic node
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* Contributors: Francisco Martin Rico

0.0.5 (2020-01-12)
------------------

0.0.4 (2020-01-09)
------------------

0.0.3 (2020-01-09)
------------------

0.0.2 (2020-01-08)
------------------
* Merge pull request `#8 <https://github.com/IntelligentRoboticsLabs/ros2_planning_system/issues/8>`_ from IntelligentRoboticsLabs/patrol_example
  Patrol example
* Patrol example
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* Packages.xml description
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* Execute actions independiently. Example
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* Executor initial version
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* First version of planner complete
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* Bringup and lifecycle manager
  Signed-off-by: Francisco Martin Rico <fmrico@gmail.com>
* Contributors: Francisco Martin Rico
