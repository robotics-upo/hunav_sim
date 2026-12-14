"""Headless HuNavSim demo (replication add-on).

Starts the three HuNavSim core nodes of this repository
  * hunav_loader          (reads the agents scenario YAML)
  * hunav_agent_manager   (behavior trees + Social Force Model, /compute_agents)
  * hunav_evaluator_node  (social-navigation metrics -> CSV)
plus docker/demo/headless_sim.py, a GUI-less stand-in for a simulator wrapper.
The launch ends when the headless simulator exits.

Results go to $HUNAV_RESULTS_DIR if set, otherwise to a fresh temporary directory.
"""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (EmitEvent, ExecuteProcess, LogInfo, RegisterEventHandler,
                            TimerAction)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node

DEMO_DIR = os.path.dirname(os.path.realpath(__file__))


def generate_launch_description():
    scenario = os.environ.get("HUNAV_SCENARIO", os.path.join(DEMO_DIR, "scenario.yaml"))
    result_dir = os.environ.get("HUNAV_RESULTS_DIR") or tempfile.mkdtemp(prefix="hunav_results_")
    os.makedirs(result_dir, exist_ok=True)
    metrics_yaml = os.path.join(
        get_package_share_directory("hunav_evaluator"), "config", "metrics.yaml")

    loader = Node(
        package="hunav_agent_manager", executable="hunav_loader",
        output="screen", parameters=[scenario])
    manager = Node(
        package="hunav_agent_manager", executable="hunav_agent_manager",
        name="hunav_agent_manager", output="screen",
        parameters=[{"use_sim_time": True}])
    evaluator = Node(
        package="hunav_evaluator", executable="hunav_evaluator_node",
        output="screen",
        parameters=[metrics_yaml, {
            "use_sim_time": True,
            "frequency": 0.0,
            "result_file": "metrics",
            "result_path": result_dir,
        }])
    sim = ExecuteProcess(
        cmd=["python3", os.path.join(DEMO_DIR, "headless_sim.py"), "--ros-args",
             "-p", f"scenario:={scenario}",
             "-p", f"result_dir:={result_dir}",
             "-p", "result_file:=metrics"],
        name="headless_sim", output="screen")

    return LaunchDescription([
        LogInfo(msg=f"[demo] scenario: {scenario}"),
        LogInfo(msg=f"[demo] results directory: {result_dir}"),
        loader,
        TimerAction(period=2.0, actions=[manager, evaluator]),
        TimerAction(period=4.0, actions=[sim]),
        RegisterEventHandler(OnProcessExit(
            target_action=sim,
            on_exit=[EmitEvent(event=Shutdown(reason="headless simulation finished"))])),
    ])
