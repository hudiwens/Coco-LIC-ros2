# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 hudiwens
"""Run Coco-LIC on a ROS 2 bag.

ros2 launch coco_lic odometry.launch.py config:=fastlivo2 bag:=/data/CBD_Building_01 output:=/data/results
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGUMENTS = (
    ("config", None, "name of a configuration, for example fastlivo2, or a file .../config/ct_odometry_*.yaml"),
    ("bag", None, "directory of the ROS 2 bag"),
    ("start", "", "start in the bag in seconds (default: that of the configuration)"),
    ("duration", "", "duration in seconds, negative: up to the end (default: that of the configuration)"),
    ("output", ".", "directory for the trajectory"),
    ("recording", "", "new ROS 2 bag for the inputs of Gaussian-LIC (default: none)"),
)


def start_node(context):
    value = {name: LaunchConfiguration(name).perform(context) for name, _, _ in ARGUMENTS}
    config = Path(value["config"])
    if config.suffix != ".yaml":
        config = Path(get_package_share_directory("coco_lic")) / "config" / ("ct_odometry_%s.yaml" % config)
    output = Path(value["output"]).resolve()
    output.mkdir(parents=True, exist_ok=True)
    parameters = {"config_path": str(config.resolve()), "bag_path": str(Path(value["bag"]).resolve()),
                  "output_path": str(output)}
    parameters.update({name: float(value[name]) for name in ("start", "duration") if value[name]})
    if value["recording"]:
        parameters["recording"] = str(Path(value["recording"]).resolve())
    return [Node(package="coco_lic", executable="odometry_node", output="screen", parameters=[parameters],
                 on_exit=Shutdown())]


def generate_launch_description():
    arguments = [DeclareLaunchArgument(name, default_value=default, description=description)
                 for name, default, description in ARGUMENTS]  # without a default (None), the argument is required
    return LaunchDescription([*arguments, OpaqueFunction(function=start_node)])
