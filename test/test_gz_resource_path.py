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

from itertools import product
import os

from duatic_gazebo.utils import find_world, join_env_paths, split_bridge_params


def test_join_env_paths():
    test_paths = ["", "p1", os.pathsep + "p2", "p3" + os.pathsep, "p4" + os.pathsep + "p5"]
    for a, b in product(test_paths, test_paths):
        joined = join_env_paths(a, b)
        context = f"join_env_paths({a!r}, {b!r}) = {joined!r}"
        assert joined.strip(os.pathsep) == joined, f"leading/trailing '{os.pathsep}' for {context}"
        assert 2 * os.pathsep not in joined, f"double '{os.pathsep}' (empty path) for {context}"
        assert all(
            [len(entry) in [0, 2] for entry in joined.split(os.pathsep)]
        ), f"entries not separated by '{os.pathsep}' for {context}"


def test_find_world(tmp_path):
    worlds = tmp_path / "worlds"
    worlds.mkdir()
    (worlds / "office.sdf").write_text("<sdf/>")
    assert find_world("office", [str(tmp_path), str(worlds)]) == str(worlds / "office.sdf")
    assert find_world("office.sdf", [str(worlds)]) == str(worlds / "office.sdf")
    assert find_world(str(worlds / "office.sdf"), []) == str(worlds / "office.sdf")
    assert find_world("warehouse", [str(worlds)]) is None


def test_split_bridge_params(tmp_path):
    config = tmp_path / "bridge.yaml"
    config.write_text(
        """
- ros_topic_name: scan
  gz_topic_name: /world/<world_namespace>/model/<robot_namespace>/scan
  ros_type_name: sensor_msgs/msg/LaserScan
  gz_type_name: gz.msgs.LaserScan
  direction: GZ_TO_ROS
- ros_topic_name: camera/image
  gz_topic_name: /world/<world_namespace>/model/<robot_namespace>/image
  ros_type_name: sensor_msgs/msg/ImageCompressed
  gz_type_name: gz.msgs.Image
  direction: GZ_TO_ROS
"""
    )
    params_file, image_topics, remappings = split_bridge_params("rover", "office", str(config))
    with open(params_file) as standard:
        assert "/world/office/model/rover/scan" in standard.read()
    assert image_topics == ["/world/office/model/rover/image"]
    assert ("/world/office/model/rover/image", "/camera/image") in remappings
    assert ("/world/office/model/rover/image/compressed", "/camera/image/compressed") in remappings
