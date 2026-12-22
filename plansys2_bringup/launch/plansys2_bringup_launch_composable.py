# Copyright 2026 Intelligent Robotics Lab
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
PlanSys2 loaded as components in one container, and its lifecycle manager apart.

The nodes share one process (one DDS participant) and talk with intra-process communication. The
container is multi-threaded: a callback that waits for another node of the container would
otherwise wait for the thread it blocks. With action_name and bt_xml_file, a BTAction is loaded
too.
"""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode


def load_nodes(context):
    """Load all the components in one action: loaded in parallel, the container fails."""
    model_file = LaunchConfiguration('model_file')
    namespace = LaunchConfiguration('namespace')
    params_file = LaunchConfiguration('params_file')
    action_name = LaunchConfiguration('action_name').perform(context)

    def component(package, plugin, name, parameters):
        # The last parameters win: params_file over the arguments
        return ComposableNode(
            package=package, plugin=plugin, name=name, namespace=namespace,
            parameters=parameters + [params_file],
            extra_arguments=[{'use_intra_process_comms': True}])

    components = [
        component(
            'plansys2_domain_expert', 'plansys2::DomainExpertNode', 'domain_expert',
            [{'model_file': model_file}]),
        component(
            'plansys2_problem_expert', 'plansys2::ProblemExpertNode', 'problem_expert',
            [{'model_file': model_file, 'problem_file': LaunchConfiguration('problem_file')}]),
        component('plansys2_planner', 'plansys2::PlannerNode', 'planner', []),
        component(
            'plansys2_executor', 'plansys2::ExecutorNode', 'executor',
            [{
                'default_action_bt_xml_filename': LaunchConfiguration('action_bt_file'),
                'default_start_action_bt_xml_filename':
                    LaunchConfiguration('start_action_bt_file'),
                'default_end_action_bt_xml_filename':
                    LaunchConfiguration('end_action_bt_file'),
                'bt_builder_plugin': LaunchConfiguration('bt_builder_plugin'),
            }]),
    ]
    if action_name:
        components.append(component(
            'plansys2_bt_actions', 'plansys2::BTAction', action_name,
            [{'action_name': action_name, 'bt_xml_file': LaunchConfiguration('bt_xml_file')}]))

    return [LoadComposableNodes(
        target_container=[namespace, '/plansys2_container'],
        composable_node_descriptions=components)]


def generate_launch_description():
    bt_dir = os.path.join(get_package_share_directory('plansys2_executor'), 'behavior_trees')
    default_params = os.path.join(
        get_package_share_directory('plansys2_bringup'), 'params', 'plansys2_params.yaml')

    namespace = LaunchConfiguration('namespace')

    arguments = [
        ('model_file', None, 'PDDL Model file'),
        ('problem_file', '', 'PDDL Problem file (optional)'),
        ('namespace', '', 'Namespace'),
        ('params_file', default_params,
         'Full path to the ROS 2 parameters file of all the nodes'),
        ('action_bt_file', os.path.join(bt_dir, 'plansys2_action_bt.xml'),
         'BT representing a PDDL action'),
        ('start_action_bt_file', os.path.join(bt_dir, 'plansys2_start_action_bt.xml'),
         'BT representing a PDDL start action'),
        ('end_action_bt_file', os.path.join(bt_dir, 'plansys2_end_action_bt.xml'),
         'BT representing a PDDL end action'),
        ('bt_builder_plugin', 'STNBTBuilder', 'Behavior tree builder plugin'),
        ('action_name', '', 'PDDL action of a BTAction to load (empty: none)'),
        ('bt_xml_file', '', 'BT of that BTAction'),
    ]

    plansys2_container = Node(
        name='plansys2_container',
        namespace=namespace,
        package='rclcpp_components',
        executable='component_container',
        arguments=['--executor-type', 'multi-threaded'],
        output='screen')

    lifecycle_manager = Node(
        package='plansys2_lifecycle_manager',
        executable='lifecycle_manager_node',
        namespace=namespace,
        output='screen',
        parameters=[LaunchConfiguration('params_file')])

    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=default, description=description)
         for name, default, description in arguments] +
        [plansys2_container, OpaqueFunction(function=load_nodes), lifecycle_manager])
