#!/usr/bin/env python3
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
"""
Run the Gazebo server as a ROS node, with the worlds and models of the installed packages on its resource path.

The first argument is the world: a path to an SDF file, or the name of one on the resource path, with or
without '.sdf'. The rest goes to ros_gz_sim's gzserver, which takes the world as its parameter world_sdf_file.
"""

import os
import sys

from ament_index_python.packages import get_package_prefix

from duatic_gazebo.utils import find_world, gz_resource_paths, join_env_paths


def main():
    if len(sys.argv) < 2 or sys.argv[1].startswith("-"):
        sys.exit("usage: gz_server.py <world> [--ros-args ...]")
    paths = gz_resource_paths()
    world = find_world(sys.argv[1], paths)
    if world is None:
        sys.exit(f"gz_server.py: no world '{sys.argv[1]}' in the installed packages")
    os.environ["GZ_SIM_RESOURCE_PATH"] = join_env_paths(
        os.pathsep.join(paths), os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    )
    # As gazebo.launch.py does, so that Gazebo finds system plugins such as gz_ros2_control
    os.environ["GZ_SIM_SYSTEM_PLUGIN_PATH"] = join_env_paths(
        os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH", ""), os.environ.get("LD_LIBRARY_PATH", "")
    )
    ros_arguments = sys.argv[2:]
    if "--ros-args" not in ros_arguments:
        ros_arguments.append("--ros-args")
    server = os.path.join(get_package_prefix("ros_gz_sim"), "lib", "ros_gz_sim", "gzserver")
    os.execv(server, [server, *ros_arguments, "-p", f"world_sdf_file:={world}"])


if __name__ == "__main__":
    main()
