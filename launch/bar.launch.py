"""Launch FADAR with a free glass, counter geometry and simulation trajectory controllers."""

import os
from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_share_directory
from bmmx_common.launching import python_default
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def include(package, filename, **arguments):
    path = Path(get_package_share_directory(package)) / "launch" / filename
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items()
    )


def start(context):
    backend = LaunchConfiguration("backend").perform(context)
    gui = LaunchConfiguration("gui").perform(context)
    moveit = LaunchConfiguration("moveit").perform(context) == "true"
    cache = Path(os.environ.get("XDG_CACHE_HOME", Path.home() / ".cache")) / (
        "fadar_" + os.environ["ROS_DISTRO"]
    )
    python = os.environ.get("FADAR_SIM_PYTHON") or python_default()
    command = [
        python,
        "-m",
        "fadar_bartender.scene",
        "--engine",
        backend,
        "--cache",
        str(cache),
    ]
    if gui == "true":
        command.append("--gui")
    result = subprocess.run(command, capture_output=True, text=True)
    if result.returncode:
        raise RuntimeError(result.stderr)
    manifest = result.stdout.strip().splitlines()[-1]
    simulator = include(
        "fadar_" + backend,
        "simulation.launch.py",
        scene_manifest=manifest,
        gui=gui,
        controller="trajectory",
        platform_mode="kinematic",
        rviz="false",
    )
    planner = (
        include(
            "fadar_moveit",
            "planning.launch.py",
            backend=backend,
            start_simulation="false",
            rviz=LaunchConfiguration("rviz").perform(context),
        )
        if moveit
        else include("fadar_planning", "execution.launch.py")
    )
    return [simulator, planner]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "backend", default_value="mujoco", choices=["mujoco", "gazebo"]
            ),
            DeclareLaunchArgument(
                "gui", default_value="true", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "moveit", default_value="false", choices=["true", "false"]
            ),
            DeclareLaunchArgument(
                "rviz", default_value="false", choices=["true", "false"]
            ),
            OpaqueFunction(function=start),
        ]
    )
