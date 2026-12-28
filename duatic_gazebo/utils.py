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
import tempfile

import yaml


def join_env_paths(*paths: str) -> str:
    """
    Join a list of env paths into an os.pathsep-separated string, filtering
    out empty strings and stripping leading/trailing os.pathsep characters.
    """
    return os.pathsep.join(filter(None, [path.strip(os.pathsep) for path in paths]))


def gz_resource_paths() -> list[str]:
    """
    Return the share directory of every installed package, and the worlds and models directories it has.

    Gazebo resolves model:// and package:// URIs through these, as GZ_SIM_RESOURCE_PATH.
    """
    from ament_index_python.packages import get_packages_with_prefixes

    paths = []
    for name, prefix in get_packages_with_prefixes().items():
        share = os.path.join(prefix, "share")
        if not os.path.isdir(share):
            continue
        if share not in paths:
            paths.append(share)
        for subdir in ["worlds", "models"]:
            path = os.path.join(share, name, subdir)
            if os.path.isdir(path) and path not in paths:
                paths.append(path)
    return paths


def find_world(world: str, paths: list[str]) -> str | None:
    """
    Return the SDF file of a world: a path to one, or the name of one in the given directories.

    The name may leave out '.sdf'. Returns None when no such file exists.
    """
    if os.path.isfile(world):
        return os.path.abspath(world)
    name = world if world.endswith(".sdf") else world + ".sdf"
    for path in paths:
        candidate = os.path.join(path, name)
        if os.path.isfile(candidate):
            return candidate
    return None


def split_bridge_params(robot_model_name, world, config_file):
    """Reads the config file, replaces placeholders, and splits the configuration."""
    with open(config_file) as f:
        content = f.read()

    # Replace placeholders
    content = content.replace("<world_namespace>", world)
    model_name = robot_model_name if robot_model_name else "default_robot"
    content = content.replace("<robot_namespace>", model_name)

    # Parse the YAML configuration
    config_data = yaml.safe_load(content)

    standard_configs = []
    image_topics = []
    image_remappings = []

    # Common image_transport suffixes that get automatically appended
    image_transport_suffixes = [
        "",  # The base raw topic
        "/compressed",
        "/compressedDepth",
        "/theora",
        "/zstd",
    ]

    if config_data:
        for entry in config_data:
            if entry.get("ros_type_name") == "sensor_msgs/msg/ImageCompressed":
                gz_topic = entry.get("gz_topic_name", "").strip()
                ros_topic = entry.get("ros_topic_name", "").strip()

                # Force absolute path
                if not ros_topic.startswith("/"):
                    ros_topic = "/" + ros_topic

                image_topics.append(gz_topic)

                # Generate remapping rules for the base topic AND all compression plugins
                if gz_topic != ros_topic:
                    for suffix in image_transport_suffixes:
                        gz_subtopic = f"{gz_topic}{suffix}"
                        ros_subtopic = f"{ros_topic}{suffix}"
                        image_remappings.append((gz_subtopic, ros_subtopic))
            else:
                standard_configs.append(entry)

    standard_yaml_path = None
    if standard_configs:
        tmp_file = tempfile.NamedTemporaryFile(delete=False, suffix=".yaml", mode="w")
        yaml.dump(standard_configs, tmp_file)
        tmp_file.close()
        standard_yaml_path = tmp_file.name

    return standard_yaml_path, image_topics, image_remappings
