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

"""Which static models of a world become dynamic because a gripper comes near.

A world marks such a model as static and adds <duatic:grabbable/>, with
xmlns:duatic="http://duatic.com/sdf" on its <sdf> element. It costs no physics until swapped.
"""

import copy
import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass

NAMESPACE = "http://duatic.com/sdf"
# Bodies resting on each other differ by less than this in height
STACK_TOLERANCE = 0.02


@dataclass
class Grabbable:
    name: str
    # Position and yaw in the world
    position: tuple
    yaw: float
    # Box around the collisions, in the model frame
    lower: tuple
    upper: tuple
    # The model as SDF, without the marker and free to move
    sdf: str
    live: bool = False
    # Removed and not yet created again
    lost: bool = False

    def __post_init__(self):
        self._start = self.position, self.yaw

    def reset(self):
        """Back to how the world file has it, as after a reset of the simulation."""
        (self.position, self.yaw), self.live, self.lost = self._start, False, False


def _floats(element, default="0 0 0 0 0 0"):
    text = element.text if element is not None and element.text else default
    return [float(v) for v in text.split()]


def _bounds(model):
    """The box around the model's box collisions, in the model frame."""
    lower, upper = [math.inf] * 3, [-math.inf] * 3
    for collision in model.iter("collision"):
        size = collision.find("geometry/box/size")
        if size is None:
            continue
        center = _floats(collision.find("pose"))[:3]
        for axis, extent in enumerate(_floats(size)):
            lower[axis] = min(lower[axis], center[axis] - extent / 2)
            upper[axis] = max(upper[axis], center[axis] + extent / 2)
    if math.inf in lower:
        raise ValueError("it has no box collision")
    return tuple(lower), tuple(upper)


def _grabbable(model, version: str) -> Grabbable:
    poses = [model.find("pose")] + [link.find("pose") for link in model.findall("link")]
    if any(pose is not None and pose.attrib for pose in poses):
        raise ValueError("its poses must not carry attributes")
    if any(any(_floats(pose)) for pose in poses[1:]):
        raise ValueError("its links must sit at the model's origin")
    lower, upper = _bounds(model)
    pose = _floats(poses[0])
    free = copy.deepcopy(model)
    free.remove(free.find(f"{{{NAMESPACE}}}grabbable"))
    static = free.find("static")
    if static is not None:
        static.text = "false"
    return Grabbable(
        name=model.get("name"),
        position=tuple(pose[:3]),
        yaw=pose[5],
        lower=lower,
        upper=upper,
        sdf=f'<sdf version="{version}">{ET.tostring(free, encoding="unicode")}</sdf>',
    )


def world_name(world_sdf: str) -> str:
    """The name Gazebo serves the world under, which need not be the file's."""
    return ET.parse(world_sdf).getroot().find("world").get("name")


def read_grabbables(world_sdf: str, warn=lambda message: None) -> dict:
    """The models of the world marked grabbable in the SDF file, by name."""
    found = {}
    root = ET.parse(world_sdf).getroot()
    for model in root.find("world").findall("model"):
        if model.find(f"{{{NAMESPACE}}}grabbable") is None:
            continue
        try:
            found[model.get("name")] = _grabbable(model, root.get("version", "1.9"))
        except ValueError as e:
            warn(f"{model.get('name')} stays static: {e}")
    return found


def _local(body: Grabbable, point):
    """A world point in the frame of a body, which only turns about the vertical."""
    dx, dy, dz = (p - o for p, o in zip(point, body.position))
    cos, sin = math.cos(body.yaw), math.sin(body.yaw)
    return cos * dx + sin * dy, -sin * dx + cos * dy, dz


def distance(body: Grabbable, point) -> float:
    """From a world point to the box around the body, zero inside it."""
    local = _local(body, point)
    return math.sqrt(
        sum(max(lo - v, 0.0, v - hi) ** 2 for v, lo, hi in zip(local, body.lower, body.upper))
    )


def _footprint(body: Grabbable):
    cos, sin = math.cos(body.yaw), math.sin(body.yaw)
    return [
        (body.position[0] + cos * x - sin * y, body.position[1] + sin * x + cos * y)
        for x in (body.lower[0], body.upper[0])
        for y in (body.lower[1], body.upper[1])
    ]


def _overlap(first: Grabbable, second: Grabbable) -> bool:
    """Whether two footprints share area, by looking for a gap along each of their edges."""
    corners = _footprint(first), _footprint(second)
    for yaw in (first.yaw, first.yaw + math.pi / 2, second.yaw, second.yaw + math.pi / 2):
        a, b = ([x * math.cos(yaw) + y * math.sin(yaw) for x, y in c] for c in corners)
        # Footprints that only touch side by side do not carry each other
        if min(max(a), max(b)) - max(min(a), min(b)) <= STACK_TOLERANCE:
            return False
    return True


def covered(body: Grabbable, others) -> bool:
    """Whether another body rests on this one, which must then stay where it is."""
    top = body.position[2] + body.upper[2]
    resting = (o for o in others if abs(o.position[2] + o.lower[2] - top) <= STACK_TOLERANCE)
    return any(other is not body and _overlap(body, other) for other in resting)


def to_swap(grabbables: dict, grippers, reach: float) -> list:
    """The still static, uncovered bodies within reach of a gripper position."""
    bodies = list(grabbables.values())
    near = [b for b in bodies if any(distance(b, g) <= reach for g in grippers)]
    return [b for b in near if not (b.live or b.lost or covered(b, bodies))]


def compose(parent, child):
    """The position of a child (x, y, z) in a parent pose (position, quaternion x y z w)."""
    (px, py, pz), (x, y, z, w) = parent
    cx, cy, cz = child
    tx, ty, tz = 2 * (y * cz - z * cy), 2 * (z * cx - x * cz), 2 * (x * cy - y * cx)
    return (
        px + cx + w * tx + y * tz - z * ty,
        py + cy + w * ty + z * tx - x * tz,
        pz + cz + w * tz + x * ty - y * tx,
    )
