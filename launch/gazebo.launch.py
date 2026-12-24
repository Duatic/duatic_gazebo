# Copyright 2026 Duatic AG
#
# Redistribution and use in source and binary forms, with or without modification, are permitted provided that
# the following conditions are met:
#
# 1. Redistributions of source code must retain the above copyright notice, this list of conditions, and
#    the following disclaimer.
#
# 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions, and
#    the following disclaimer in the documentation and/or other materials provided with the distribution.
#
# 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or
#    promote products derived from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED
# WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A
# PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR
# ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED
# TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION)
# HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
# NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

import os

from ament_index_python.packages import get_packages_with_prefixes

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    OpaqueFunction,
    AppendEnvironmentVariable,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import FindExecutable, LaunchConfiguration

from launch_ros.actions import Node

from duatic_gazebo.utils import join_env_paths


def launch_setup(context, *args, **kwargs):
    # Packages Directories
    gz_extra_paths = LaunchConfiguration("gz_models_path").perform(context)

    # Expand Gazebo resource path
    gz_pkg_paths = []
    for pkg_name, pkg_prefix in get_packages_with_prefixes().items():
        # We could add all of these, but for readability, only
        #   add the existing ones and do not clutter the path
        pkg_share_dir = os.path.join(pkg_prefix, "share")
        if not os.path.isdir(pkg_share_dir):
            continue  # micro-optimization
        if pkg_share_dir not in gz_pkg_paths:
            gz_pkg_paths.append(pkg_share_dir)

        for subdir in ["worlds", "models"]:
            subdir_path = os.path.join(pkg_share_dir, pkg_name, subdir)
            if os.path.isdir(subdir_path) and subdir_path not in gz_pkg_paths:
                gz_pkg_paths.append(subdir_path)

    gz_resource_path = AppendEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=join_env_paths(gz_extra_paths, os.pathsep.join(gz_pkg_paths)),
        prepend=True,
    )

    # Let Gazebo find system plugins such as gz_ros2_control (as ros_gz_sim's gz_sim.launch.py does)
    gz_plugin_path = AppendEnvironmentVariable(
        name="GZ_SIM_SYSTEM_PLUGIN_PATH",
        value=join_env_paths(os.environ.get("LD_LIBRARY_PATH", "")),
    )

    # Launch Gazebo headless or with GUI. The world starts PAUSED (no -r):
    # gravity acting before ros2_control claims the joints lets the arms fall
    # limp and drag the hip over on slow starts. unpause_sim.py resumes
    # physics once the hardware components in wait_hardware are active (or
    # immediately if none are given).
    # Started without a shell (unlike ros_gz_sim's gz_sim.launch.py): a shell does not forward the shutdown signals,
    # so Gazebo would outlive the launch.
    gz_cmd = [
        FindExecutable(name="gz"),
        "sim",
        [LaunchConfiguration("world"), ".sdf"],
        "-v",
        LaunchConfiguration("log_level"),
    ]

    gazebo = GroupAction(
        [
            ExecuteProcess(
                name="gazebo",
                cmd=gz_cmd,
                output="screen",
                condition=UnlessCondition(LaunchConfiguration("headless")),
            ),
            ExecuteProcess(
                name="gazebo",
                cmd=gz_cmd + ["-s"],
                output="screen",
                condition=IfCondition(LaunchConfiguration("headless")),
            ),
        ]
    )

    # Clock bridge node
    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="clock_bridge",
        output="screen",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
    )

    # Unpause once the requested controllers are active (see gz_args comment)
    unpause = Node(
        package="duatic_gazebo",
        executable="unpause_sim.py",
        name="unpause_sim",
        namespace=LaunchConfiguration("namespace"),
        output="screen",
        parameters=[
            {
                "world": LaunchConfiguration("world"),
                "wait_hardware": LaunchConfiguration("wait_hardware"),
                "timeout": 60.0,
                # Must keep running while the paused world holds the clock still.
                "use_sim_time": False,
            }
        ],
    )

    # The world as markers and poses, for viewers other than Gazebo's own window
    world_view = Node(
        package="duatic_gazebo",
        executable="world_view_node",
        name="world_view",
        output="screen",
        parameters=[{"world": LaunchConfiguration("world")}],
        remappings=[
            ("robot_description", [LaunchConfiguration("namespace"), "/robot_description"])
        ],
    )

    return [gz_resource_path, gz_plugin_path, gazebo, clock_bridge, unpause, world_view]


def generate_launch_description():
    # Declare Launch Arguments
    declared_arguments = [
        DeclareLaunchArgument("world", default_value="empty", description="Simulation World"),
        DeclareLaunchArgument(
            "headless",
            default_value="false",
            choices=["false", "true"],
            description="Run the simulation headless",
        ),
        DeclareLaunchArgument(
            "gz_models_path",
            default_value="",
            description="A ':'-separated list of Gazebo resource search paths",
        ),
        DeclareLaunchArgument(
            "log_level",
            default_value="1",
            description="Gazebo log level(debug:4, info:3, warn:2, error:1, fatal:0)",
        ),
        DeclareLaunchArgument(
            "namespace",
            default_value="",
            description=(
                "Namespace the robot's controller_manager lives in. unpause_sim "
                "looks for its services there."
            ),
        ),
        DeclareLaunchArgument(
            "wait_hardware",
            default_value="",
            description=(
                "Comma-separated ros2_control hardware component names that must be "
                "active before the paused simulation is resumed. Empty = unpause "
                "immediately."
            ),
        ),
    ]

    # Add nodes to LaunchDescription
    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
