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
# POSSIBILITY OF SUCH DAMAGE.

"""Makes a grabbable static model dynamic when a gripper link comes near it."""

import math
import os
import re
import threading
import time
import xml.etree.ElementTree as ET

import rclpy
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.scene_pb2 import Scene
from gz.transport13 import Node as GzNode
from rclpy.node import Node

from duatic_gazebo.approach_swap import compose, read_grabbables, to_swap, world_name

SERVICE_TIMEOUT_MS = 5000


def find_world(name: str) -> str | None:
    for directory in os.environ.get("GZ_SIM_RESOURCE_PATH", "").split(os.pathsep):
        path = os.path.join(directory, f"{name}.sdf")
        if directory and os.path.isfile(path):
            return path
    path = f"{name}.sdf"
    return path if os.path.isfile(path) else None


def position(pose):
    return (pose.position.x, pose.position.y, pose.position.z)


def quaternion(pose):
    return (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w)


class SwapOnApproach(Node):
    def __init__(self):
        super().__init__("swap_on_approach")
        world = self.declare_parameter("world", "empty").value
        self.links = re.compile(self.declare_parameter("gripper_links", "(wrist_2|gripper)").value)
        self.reach = self.declare_parameter("reach", 0.35).value
        path = find_world(world)
        try:
            self.grabbables = read_grabbables(path, self.get_logger().warning) if path else {}
        except ET.ParseError as e:
            self.get_logger().warning(f"Could not read {path}: {e}")
            self.grabbables = {}
        self.world = None
        self._poses = None
        self._stamp = 0.0
        self._lock = threading.Lock()
        self._gz = GzNode()
        # Entity ids of the gripper links, each with the id of the model that carries it
        self._grippers: dict = {}
        self._grippers_gone = False
        # Model names by entity id, since a link can be named like a model
        self._models: dict = {}
        if not self.grabbables:
            self.get_logger().info(f"World '{world}' has no grabbable models")
            return
        self.world = world_name(path)
        self.get_logger().info(f"{len(self.grabbables)} grabbable models wait for a gripper")
        self._gz.subscribe(Pose_V, f"/world/{self.world}/dynamic_pose/info", self._on_poses)
        steady = rclpy.clock.Clock(clock_type=rclpy.clock.ClockType.STEADY_TIME)
        self.create_timer(2.0, self._maintain, clock=steady)
        self.create_timer(0.1, self._check, clock=steady)

    def _on_poses(self, message):
        with self._lock:
            self._poses = message

    def _request(self, service, request, request_type, reply_type):
        ok, reply = self._gz.request(
            f"/world/{self.world}/{service}", request, request_type, reply_type, SERVICE_TIMEOUT_MS
        )
        return reply if ok else None

    def _scene(self):
        scene = self._request("scene/info", Empty(), Empty, Scene)
        if scene:
            self._models = {m.id: m.name for m in scene.model}
        return scene

    def _maintain(self):
        """Robots come and go after the start, and a failed creation is tried again."""
        for body in self.grabbables.values():
            if body.lost:
                self._create(body)
        if self._grippers and not self._grippers_gone:
            return
        scene = self._scene()
        if not scene:
            return
        self._grippers = {
            link.id: model.id
            for model in scene.model
            for link in model.link
            if self.links.search(link.name)
        }
        self._grippers_gone = False
        if self._grippers:
            self.get_logger().info(f"Watching {len(self._grippers)} gripper links")

    def _check(self):
        with self._lock:
            message, self._poses = self._poses, None
        if message is None:
            return
        stamp = message.header.stamp.sec + message.header.stamp.nsec / 1e9
        if stamp < self._stamp:
            self.get_logger().info("The simulation was reset")
            for body in self.grabbables.values():
                body.reset()
            self._grippers = {}
        self._stamp = stamp
        by_id = {p.id: p for p in message.pose}
        grippers = [
            compose((position(by_id[model]), quaternion(by_id[model])), position(by_id[link]))
            for link, model in self._grippers.items()
            if link in by_id and model in by_id
        ]
        self._grippers_gone = bool(self._grippers) and not grippers
        # A body that is listed moves: swapped now or before a restart of this node
        for pose in message.pose:
            body = self.grabbables.get(self._models.get(pose.id))
            if body:
                body.live, body.lost = True, False
                body.position = position(pose)
                x, y, z, w = quaternion(pose)
                body.yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        for body in to_swap(self.grabbables, grippers, self.reach):
            self._swap(body)

    def _wait_until(self, name: str, exists: bool) -> bool:
        """Removing and creating are only queued by their services and happen with a later step."""
        for _ in range(50):
            scene = self._scene()
            if scene and any(m.name == name for m in scene.model) is exists:
                return True
            time.sleep(0.05)
        return False

    def _swap(self, body):
        self._request("remove", Entity(name=body.name, type=Entity.MODEL), Entity, Boolean)
        if not self._wait_until(body.name, False):
            self.get_logger().warning(f"Could not remove {body.name}")
            return
        body.lost = True
        self._create(body)

    def _create(self, body):
        request = EntityFactory(sdf=body.sdf, allow_renaming=False)
        self._request("create", request, EntityFactory, Boolean)
        if self._wait_until(body.name, True):
            body.live, body.lost = True, False
            self.get_logger().info(f"{body.name} is now dynamic")
        else:
            self.get_logger().error(f"Could not create {body.name} again, will retry")


def main():
    rclpy.init()
    node = SwapOnApproach()
    try:
        if node.world:
            rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
