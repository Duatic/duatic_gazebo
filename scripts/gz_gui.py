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
Run the Gazebo GUI client, with the worlds and models of the installed packages on its resource path.

It connects to the server that runs on this machine, such as gz_server.py, and needs the gz command. ROS
arguments are left out, so that a process manager can start it like a node.
"""

import itertools
import os
import shutil
import sys

from duatic_gazebo.utils import gz_resource_paths, join_env_paths


def main():
    gz = shutil.which("gz")
    if gz is None:
        sys.exit("gz_gui.py: the gz command is not installed")
    os.environ["GZ_SIM_RESOURCE_PATH"] = join_env_paths(
        os.pathsep.join(gz_resource_paths()), os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    )
    arguments = list(itertools.takewhile(lambda argument: argument != "--ros-args", sys.argv[1:]))
    os.execv(gz, [gz, "sim", "-g", *arguments])


if __name__ == "__main__":
    main()
