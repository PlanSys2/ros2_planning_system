# Copyright 2026 Intelligent Robotics Lab
# Copyright (c) 2026 Alberto J. Tudela Roldán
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

"""The five components, in a container, get a plan and execute it."""

import os
import tempfile
import unittest

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
import launch
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from plansys2_msgs.action import ExecutePlan
from plansys2_msgs.srv import GetDomain, GetPlan, GetProblem
import pytest
import rclpy
from rclpy.action import ActionClient
import yaml

PDDL_DIR = os.path.join(get_package_share_directory('plansys2_popf_plan_solver'), 'pddl')
NODES = ['domain_expert', 'problem_expert', 'planner', 'executor']

# A goal that only needs the action 'move', the one of the BTAction
PROBLEM = """(define (problem composable)
  (:domain simple)
  (:objects leia - robot kitchen bedroom - room)
  (:init (robot_at leia kitchen))
  (:goal (and (robot_at leia bedroom))))
"""
ACTION_BT = """<root BTCPP_format="4" main_tree_to_execute="MainTree">
  <BehaviorTree ID="MainTree">
    <AlwaysSuccess/>
  </BehaviorTree>
</root>
"""


def write(directory, name, content):
    path = os.path.join(directory, name)
    with open(path, 'w') as f:
        f.write(content)
    return path


@pytest.mark.launch_test
def generate_test_description():
    directory = tempfile.mkdtemp(prefix='plansys2_composable_')
    params = {
        '/**/planner': {'ros__parameters': {
            'plan_solver_plugins': ['POPF'], 'POPF': {'plugin': 'plansys2/POPFPlanSolver'}}},
        # The domain expert asks the planner, in the same container, while it configures
        '/**/domain_expert': {'ros__parameters': {'validate_using_planner_node': True}},
    }
    arguments = {
        'model_file': os.path.join(PDDL_DIR, 'domain_simple.pddl'),
        'problem_file': write(directory, 'problem.pddl', PROBLEM),
        'params_file': write(directory, 'params.yaml', yaml.safe_dump(params)),
        'action_name': 'move',
        'bt_xml_file': write(directory, 'move.xml', ACTION_BT),
    }
    bringup = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('plansys2_bringup'), 'launch',
            'plansys2_bringup_launch_composable.py')),
        launch_arguments=arguments.items())
    return launch.LaunchDescription([bringup, launch_testing.actions.ReadyToTest()])


class TestComposableBringup(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_composable_bringup')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def wait(self, future, timeout):
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        self.assertTrue(future.done(), 'no answer')
        return future.result()

    def call(self, srv_type, name, request):
        client = self.node.create_client(srv_type, name)
        self.assertTrue(client.wait_for_service(timeout_sec=60.0), name + ' not available')
        return self.wait(client.call_async(request), 20.0)

    def wait_until_active(self, name):
        deadline = self.node.get_clock().now().nanoseconds + 60e9
        while self.node.get_clock().now().nanoseconds < deadline:
            state = self.call(GetState, '/' + name + '/get_state', GetState.Request())
            if state.current_state.id == State.PRIMARY_STATE_ACTIVE:
                return
            rclpy.spin_once(self.node, timeout_sec=0.2)
        self.fail(name + ' is not active')

    def test_plans_and_executes(self):
        for name in NODES:
            self.wait_until_active(name)

        domain = self.call(GetDomain, '/domain_expert/get_domain', GetDomain.Request())
        problem = self.call(GetProblem, '/problem_expert/get_problem', GetProblem.Request())
        plan = self.call(
            GetPlan, '/planner/get_plan',
            GetPlan.Request(domain=domain.domain, problem=problem.problem))
        self.assertTrue(plan.success, plan.error_info)
        self.assertEqual(len(plan.plan.items), 1)

        client = ActionClient(self.node, ExecutePlan, 'execute_plan')
        self.assertTrue(client.wait_for_server(timeout_sec=20.0))
        goal = self.wait(client.send_goal_async(ExecutePlan.Goal(plan=plan.plan)), 20.0)
        self.assertTrue(goal.accepted)
        response = self.wait(goal.get_result_async(), 60.0)
        self.assertEqual(response.status, GoalStatus.STATUS_SUCCEEDED)
        self.assertEqual(response.result.result, ExecutePlan.Result.SUCCESS)


@launch_testing.post_shutdown_test()
class TestComposableShutdown(unittest.TestCase):

    def test_clean_exit(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
