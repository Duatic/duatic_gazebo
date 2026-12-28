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
Bridge the topics of a robot between Gazebo and ROS, as ros_gz_bridge.launch.py does.

Arguments: the bridge config file, the world and the robot's model name, which replace the placeholders
<world_namespace> and <robot_namespace> in the file. Without --images it runs ros_gz_bridge's
parameter_bridge for every topic that is not an image, with --images ros_gz_image's image_bridge for the
images. The rest of the command line goes to that bridge.
"""

import os
import sys

from ament_index_python.packages import get_package_prefix

from duatic_gazebo.utils import split_bridge_params


def executable(package, name):
    return os.path.join(get_package_prefix(package), "lib", package, name)


def main():
    arguments = [argument for argument in sys.argv[1:] if argument != "--images"]
    images = "--images" in sys.argv[1:]
    if len(arguments) < 3 or any(argument.startswith("-") for argument in arguments[:3]):
        sys.exit("usage: gz_bridge.py <config file> <world> <robot> [--images] [--ros-args ...]")
    config_file, world, robot = arguments[:3]
    ros_arguments = arguments[3:]
    if "--ros-args" not in ros_arguments:
        ros_arguments.append("--ros-args")
    params_file, image_topics, image_remappings = split_bridge_params(robot, world, config_file)
    if images:
        if not image_topics:
            sys.exit(f"gz_bridge.py: {config_file} bridges no images")
        bridge = executable("ros_gz_image", "image_bridge")
        remaps = [rule for gz, ros in image_remappings for rule in ("-r", f"{gz}:={ros}")]
        os.execv(bridge, [bridge, *image_topics, *ros_arguments, *remaps])
    if not params_file:
        sys.exit(f"gz_bridge.py: {config_file} bridges only images, run it with --images")
    bridge = executable("ros_gz_bridge", "parameter_bridge")
    os.execv(bridge, [bridge, *ros_arguments, "-p", f"config_file:={params_file}"])


if __name__ == "__main__":
    main()
