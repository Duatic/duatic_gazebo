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
Pause the simulation or let it play, through the simulation_interfaces service of the Gazebo server.

The state is the first argument, `paused` or `playing`. With --wait-hardware it first waits until the named
hardware components of the controller manager are active, or all of them when none is named, so a robot's
joints are held before physics runs.
It exits with 0 once the simulation is in that state, and with 1 when it could not be set in time.
"""

import argparse
import sys
import time

from controller_manager_msgs.srv import ListHardwareComponents
import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from simulation_interfaces.msg import SimulationState
from simulation_interfaces.srv import SetSimulationState

STATES = {"paused": SimulationState.STATE_PAUSED, "playing": SimulationState.STATE_PLAYING}


def parse_arguments(argv):
    parser = argparse.ArgumentParser(prog="simulation_state.py")
    parser.add_argument("state", choices=sorted(STATES))
    parser.add_argument("--server", default="gzserver", help="node of the Gazebo server")
    parser.add_argument("--wait-hardware", nargs="*", metavar="COMPONENT")
    parser.add_argument("--controller-manager", default="controller_manager")
    parser.add_argument("--timeout", type=float, default=60.0, help="seconds for each wait")
    return parser.parse_args(argv)


def call(node, client, request, timeout):
    """Return the response of a service, or None when it does not answer in time."""
    if not client.wait_for_service(timeout_sec=timeout):
        return None
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    return future.result()


def wait_for_hardware(node, arguments):
    client = node.create_client(
        ListHardwareComponents, f"{arguments.controller_manager}/list_hardware_components"
    )
    wanted = set(arguments.wait_hardware)
    deadline = time.monotonic() + arguments.timeout
    while time.monotonic() < deadline:
        response = call(node, client, ListHardwareComponents.Request(), 2.0)
        if response is not None and response.component:
            active = {c.name for c in response.component if c.state.label == "active"}
            if (wanted or {c.name for c in response.component}) <= active:
                return True
        time.sleep(0.2)
    node.get_logger().error(
        f"hardware not active after {arguments.timeout:.0f} s: {sorted(wanted) or 'all'} on {client.srv_name}"
    )
    return False


def set_state(node, arguments):
    client = node.create_client(SetSimulationState, f"{arguments.server}/set_simulation_state")
    request = SetSimulationState.Request()
    request.state.state = STATES[arguments.state]
    response = call(node, client, request, arguments.timeout)
    if response is None:
        node.get_logger().error(f"no answer from {client.srv_name}")
        return False
    if response.result.result not in (
        response.result.RESULT_OK,
        SetSimulationState.Response.ALREADY_IN_TARGET_STATE,
    ):
        node.get_logger().error(
            f"the simulation is not {arguments.state}: {response.result.error_message}"
        )
        return False
    node.get_logger().info(f"the simulation is {arguments.state}")
    return True


def main():
    arguments = parse_arguments(remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = Node("simulation_state")
    try:
        done = (
            arguments.wait_hardware is None or wait_for_hardware(node, arguments)
        ) and set_state(node, arguments)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(0 if done else 1)


if __name__ == "__main__":
    main()
