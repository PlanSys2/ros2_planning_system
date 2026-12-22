cmake_minimum_required(VERSION 3.16)

project(plansys2_tools)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra)
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(pluginlib REQUIRED)
find_package(plansys2_msgs REQUIRED)
find_package(qt_gui_cpp REQUIRED)
find_package(rqt_gui_cpp REQUIRED)
find_package(plansys2_problem_expert REQUIRED)
find_package(plansys2_pddl_parser REQUIRED)

# Newer qt_gui_cpp is Qt6-only and no longer sets this variable, but it does
# find Qt6 for us: follow whatever Qt it brought in
if(NOT DEFINED qt_gui_cpp_USE_QT_MAJOR_VERSION)
  if(TARGET Qt6::Widgets)
    set(qt_gui_cpp_USE_QT_MAJOR_VERSION 6)
  else()
    set(qt_gui_cpp_USE_QT_MAJOR_VERSION 5)
  endif()
endif()
find_package(Qt${qt_gui_cpp_USE_QT_MAJOR_VERSION} REQUIRED COMPONENTS Widgets)

# Find includes in corresponding build directories
set(CMAKE_INCLUDE_CURRENT_DIR ON)

add_library(plansys2_logger SHARED src/plansys2_logger/LoggerNode.cpp)
target_include_directories(plansys2_logger PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)
target_link_libraries(plansys2_logger
  PUBLIC
  ${plansys2_msgs_TARGETS}
  rclcpp::rclcpp
)

add_executable(logger src/logger.cpp)
target_include_directories(logger PRIVATE
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)
target_link_libraries(logger
  PRIVATE
  plansys2_logger
  rclcpp::rclcpp
)

# RQT Knowledge
set(rqt_plansys2_knowledge_SRCS
  src/rqt_plansys2_knowledge/RQTKnowledge.cpp
  src/rqt_plansys2_knowledge/KnowledgeTree.cpp
)

set(rqt_plansys2_knowledge_HDRS
  include/rqt_plansys2_knowledge/RQTKnowledge.hpp
  include/rqt_plansys2_knowledge/KnowledgeTree.hpp
)

set(rqt_plansys2_knowledge_UIS
  src/rqt_plansys2_knowledge/rqt_plansys2_knowledge.ui
)

cmake_language(CALL "qt${qt_gui_cpp_USE_QT_MAJOR_VERSION}_wrap_cpp" rqt_plansys2_knowledge_MOCS ${rqt_plansys2_knowledge_HDRS})
cmake_language(CALL "qt${qt_gui_cpp_USE_QT_MAJOR_VERSION}_wrap_ui" rqt_plansys2_knowledge_UIS_H ${rqt_plansys2_knowledge_UIS})

add_library(rqt_plansys2_knowledge SHARED
  ${rqt_plansys2_knowledge_SRCS}
  ${rqt_plansys2_knowledge_MOCS}
  ${rqt_plansys2_knowledge_UIS_H}
)
target_include_directories(rqt_plansys2_knowledge PUBLIC
  ${Qt${qt_gui_cpp_USE_QT_MAJOR_VERSION}Widgets_INCLUDE_DIRS}
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)
target_link_libraries(rqt_plansys2_knowledge
  PUBLIC
  plansys2_problem_expert::plansys2_problem_expert
  plansys2_pddl_parser::plansys2_pddl_parser
  ${plansys2_msgs_TARGETS}
  rqt_gui_cpp::rqt_gui_cpp
  rclcpp::rclcpp
  Qt${qt_gui_cpp_USE_QT_MAJOR_VERSION}::Widgets
  PRIVATE
  pluginlib::pluginlib
)

# RQT Performers
set(rqt_plansys2_performers_SRCS
  src/rqt_plansys2_performers/RQTPerformers.cpp
  src/rqt_plansys2_performers/PerformersTree.cpp
)

set(rqt_plansys2_performers_HDRS
  include/rqt_plansys2_performers/RQTPerformers.hpp
  include/rqt_plansys2_performers/PerformersTree.hpp
)

set(rqt_plansys2_performers_UIS
  src/rqt_plansys2_performers/rqt_plansys2_performers.ui
)

cmake_language(CALL "qt${qt_gui_cpp_USE_QT_MAJOR_VERSION}_wrap_cpp" rqt_plansys2_performers_MOCS ${rqt_plansys2_performers_HDRS})
cmake_language(CALL "qt${qt_gui_cpp_USE_QT_MAJOR_VERSION}_wrap_ui" rqt_plansys2_performers_UIS_H ${rqt_plansys2_performers_UIS})

add_library(rqt_plansys2_performers SHARED
  ${rqt_plansys2_performers_SRCS}
  ${rqt_plansys2_performers_MOCS}
  ${rqt_plansys2_performers_UIS_H}
)
target_include_directories(rqt_plansys2_performers PUBLIC
  ${Qt${qt_gui_cpp_USE_QT_MAJOR_VERSION}Widgets_INCLUDE_DIRS}
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)
target_link_libraries(rqt_plansys2_performers
  PUBLIC
  plansys2_problem_expert::plansys2_problem_expert
  ${plansys2_msgs_TARGETS}
  rqt_gui_cpp::rqt_gui_cpp
  rclcpp::rclcpp
  Qt${qt_gui_cpp_USE_QT_MAJOR_VERSION}::Widgets
  PRIVATE
  pluginlib::pluginlib
)

# RQT Plan
set(rqt_plansys2_plan_SRCS
  src/rqt_plansys2_plan/RQTPlan.cpp
  src/rqt_plansys2_plan/PlanTree.cpp
)

set(rqt_plansys2_plan_HDRS
  include/rqt_plansys2_plan/RQTPlan.hpp
  include/rqt_plansys2_plan/PlanTree.hpp
)

set(rqt_plansys2_plan_UIS
  src/rqt_plansys2_plan/rqt_plansys2_plan.ui
)

cmake_language(CALL "qt${qt_gui_cpp_USE_QT_MAJOR_VERSION}_wrap_cpp" rqt_plansys2_plan_MOCS ${rqt_plansys2_plan_HDRS})
cmake_language(CALL "qt${qt_gui_cpp_USE_QT_MAJOR_VERSION}_wrap_ui" rqt_plansys2_plan_UIS_H ${rqt_plansys2_plan_UIS})

add_library(rqt_plansys2_plan SHARED
  ${rqt_plansys2_plan_SRCS}
  ${rqt_plansys2_plan_MOCS}
  ${rqt_plansys2_plan_UIS_H}
)
target_include_directories(rqt_plansys2_plan PUBLIC
  ${Qt${qt_gui_cpp_USE_QT_MAJOR_VERSION}Widgets_INCLUDE_DIRS}
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)
target_link_libraries(rqt_plansys2_plan
  PUBLIC
  ${plansys2_msgs_TARGETS}
  rqt_gui_cpp::rqt_gui_cpp
  rclcpp::rclcpp
  Qt${qt_gui_cpp_USE_QT_MAJOR_VERSION}::Widgets
  PRIVATE
  pluginlib::pluginlib
)

install(TARGETS
  plansys2_logger logger
  rqt_plansys2_knowledge
  rqt_plansys2_performers
  rqt_plansys2_plan
  EXPORT rqt_plansys2
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# Where ros2 run looks for them
install(PROGRAMS
  scripts/rqt_plansys2_knowledge
  scripts/rqt_plansys2_performers
  scripts/rqt_plansys2_plan
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES plugin_knowledge.xml plugin_performers.xml plugin_plan.xml
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # Humble's uncrustify (0.72) formats otherwise than the newer one this code follows
  if("$ENV{ROS_DISTRO}" STREQUAL "humble")
    set(ament_cmake_uncrustify_FOUND TRUE)
  endif()
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
endif()

pluginlib_export_plugin_description_file(rqt_gui "plugin_knowledge.xml")
pluginlib_export_plugin_description_file(rqt_gui "plugin_performers.xml")
pluginlib_export_plugin_description_file(rqt_gui "plugin_plan.xml")
ament_export_targets(rqt_plansys2)
ament_export_dependencies(
  rclcpp
  plansys2_msgs
  qt_gui_cpp
  rqt_gui_cpp
  plansys2_problem_expert
  plansys2_pddl_parser
)

# Qt needs its components named: the extras find the Widgets of the Qt this was built with
ament_package(CONFIG_EXTRAS "cmake/plansys2_tools-extras.cmake.in")
