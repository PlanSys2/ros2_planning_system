# ROS2 Planning System

<p align="center">
  <img src="plansys2_docs/plansys2_logo.png" alt="PlanSys2 Logo">
</p>

<p align="center">
  <a href="https://github.com/PlanSys2/ros2_planning_system/actions/workflows/rolling.yaml?query=branch%3Arolling"><img src="https://github.com/PlanSys2/ros2_planning_system/actions/workflows/rolling.yaml/badge.svg?branch=rolling" alt="rolling"></a>
  <a href="https://github.com/PlanSys2/ros2_planning_system/actions/workflows/lyrical-devel.yaml?query=branch%3Alyrical-devel"><img src="https://github.com/PlanSys2/ros2_planning_system/actions/workflows/lyrical-devel.yaml/badge.svg?branch=lyrical-devel" alt="lyrical-devel"></a>
  <a href="https://github.com/PlanSys2/ros2_planning_system/actions/workflows/kilted-devel.yaml?query=branch%3Akilted-devel"><img src="https://github.com/PlanSys2/ros2_planning_system/actions/workflows/kilted-devel.yaml/badge.svg?branch=kilted-devel" alt="kilted-devel"></a>
  <a href="https://github.com/PlanSys2/ros2_planning_system/actions/workflows/jazzy-devel.yaml?query=branch%3Ajazzy-devel"><img src="https://github.com/PlanSys2/ros2_planning_system/actions/workflows/jazzy-devel.yaml/badge.svg?branch=jazzy-devel" alt="jazzy-devel"></a>
  <a href="https://github.com/PlanSys2/ros2_planning_system/actions/workflows/humble-devel.yaml?query=branch%3Ahumble-devel"><img src="https://github.com/PlanSys2/ros2_planning_system/actions/workflows/humble-devel.yaml/badge.svg?branch=humble-devel" alt="humble-devel"></a>
</p>

<p align="center">
  <a href="https://codecov.io/gh/PlanSys2/ros2_planning_system"><img src="https://codecov.io/gh/PlanSys2/ros2_planning_system/branch/rolling/graph/badge.svg" alt="codecov"></a>
  <a href="https://docs.ros.org"><img src="https://img.shields.io/badge/ROS%202-Humble%20%7C%20Jazzy%20%7C%20Kilted%20%7C%20Lyrical%20%7C%20Rolling-22314E?logo=ros&logoColor=white" alt="ROS 2"></a>
  <img src="https://img.shields.io/badge/C%2B%2B-20-00599C?logo=cplusplus&logoColor=white" alt="C++20">
  <a href="LICENSE"><img src="https://img.shields.io/badge/license-Apache%202.0-blue" alt="License"></a>
  <a href="https://plansys2.github.io"><img src="https://img.shields.io/badge/docs-plansys2.github.io-brightgreen" alt="Docs"></a>
  <a href="https://doi.org/10.1109/IROS51168.2021.9636544"><img src="https://img.shields.io/badge/paper-IROS%202021-b31b1b" alt="Paper"></a>
  <a href="https://github.com/PlanSys2/ros2_planning_system/stargazers"><img src="https://img.shields.io/github/stars/PlanSys2/ros2_planning_system?style=social" alt="Stars"></a>
</p>

ROS2 Planning System (**plansys2** in short) is a project whose objective is to provide Robotics developers with a reliable, simple, and efficient PDDL-based planning system. It is implemented in ROS2, applying the latest concepts developed in this currently de-facto standard in Robotics.

This project is the result of several years of experience in the development of robotic behaviors using [ROSPlan](https://github.com/KCL-Planning/ROSPlan). ROSPlan has greatly inspired this project. In addition to the migration to ROS2, we contribute to key aspects: ease of use, efficiency, and new tools, such as our terminal.

We hope that this software helps to include planning in more Robotics projects, offering simple and powerful software to generate intelligent behaviors for robots.

Please, cite us if you use PlanSys2 in your reseach:

``` 
@INPROCEEDINGS
 {PlanSys2,
    author    = "Francisco Mart{\'{\i}}n and Jonatan Gin{\'{e}}s and Francisco J. Rodr{\'{i}}guez and Vicente Matell{\'{a}}n",
    title     = "PlanSys2: A Planning System Framework for ROS2",
    booktitle = "{{IEEE/RSJ} International Conference on Intelligent Robots and Systems,  {IROS} 2021, Prague, Czech Republic, September 27 - October 1, 2021}",
    year      = "2021",
    publisher = "{IEEE}"
}
```

We want to invite you to contribute to this Open Source project !!


## Loading PlanSys2 as components

`DomainExpertNode`, `ProblemExpertNode`, `PlannerNode`, `ExecutorNode` and `BTAction` are ROS 2 components, so they can share one process (and one DDS participant):

```bash
ros2 launch plansys2_bringup plansys2_bringup_launch_composable.py model_file:=/path/to/domain.pddl
# with a BTAction for the PDDL action 'move'
ros2 launch plansys2_bringup plansys2_bringup_launch_composable.py model_file:=/path/to/domain.pddl action_name:=move bt_xml_file:=/path/to/move.xml
```

The lifecycle manager configures and activates them, as in the distributed bringup. A `BTAction` configures itself and the executor activates it.

The launch file loads them with intra-process communication in `component_container --executor-type multi-threaded`, which needs ROS 2 Lyrical or newer. The container needs more than one thread: the nodes call each other while they are inside their callbacks, so with a single thread a node that waits for another one blocks the thread that has to answer (with `validate_using_planner_node` the domain expert never configures), and a long planning request stalls every node.

To load them in your own container, name each node as above (`domain_expert`, `problem_expert`, `planner`, `executor`), so that the parameters file and the lifecycle manager find them.

**Visit the [Web Page](https://plansys2.github.io) for tutorials, videos and more!!**


<img src="plansys2_docs/plansys2_logo.png" alt="drawing" width="200"/>
