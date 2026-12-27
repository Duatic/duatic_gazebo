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

import math

from duatic_gazebo.approach_swap import compose, covered, distance, read_grabbables, to_swap

MODEL = """<model name="{name}"><static>true</static><duatic:grabbable/><pose>0 0 {z} 0 0 {yaw}</pose>
<link name="link"><collision name="c"><pose>0 0 0.15 0 0 0</pose>
<geometry><box><size>0.6 0.4 0.3</size></box></geometry></collision></link></model>"""


def world(tmp_path, *models):
    path = tmp_path / "w.sdf"
    head = '<sdf version="1.9" xmlns:duatic="http://duatic.com/sdf"><world name="w">'
    floor = '<model name="floor"><static>true</static></model></world></sdf>'
    path.write_text("".join([head, *models, floor]))
    return read_grabbables(str(path))


def test_only_marked_models_are_read_and_come_back_free_to_move(tmp_path):
    found = world(tmp_path, MODEL.format(name="a", z=0, yaw=0))
    assert list(found) == ["a"]
    assert "<static>false</static>" in found["a"].sdf
    assert "grabbable" not in found["a"].sdf


def test_distance_follows_the_turn_of_the_body(tmp_path):
    body = world(tmp_path, MODEL.format(name="a", z=0, yaw=math.pi / 2))["a"]
    assert math.isclose(distance(body, (0.0, 0.5, 0.1)), 0.2)
    assert math.isclose(distance(body, (0.5, 0.0, 0.1)), 0.3)


def test_only_the_top_of_a_stack_is_swapped(tmp_path):
    found = world(
        tmp_path, MODEL.format(name="low", z=0, yaw=0), MODEL.format(name="high", z=0.3, yaw=0)
    )
    assert covered(found["low"], found.values())
    assert [b.name for b in to_swap(found, [(0.4, 0.0, 0.3)], 0.35)] == ["high"]


def test_a_neighbour_does_not_cover_and_far_bodies_stay(tmp_path):
    found = world(tmp_path, MODEL.format(name="a", z=0, yaw=0))
    assert not covered(found["a"], found.values())
    assert to_swap(found, [(2.0, 0.0, 0.3)], 0.35) == []
    found["a"].live = True
    assert to_swap(found, [(0.0, 0.0, 0.3)], 0.35) == []


def test_only_what_touches_from_above_covers(tmp_path):
    low, shelf = MODEL.format(name="low", z=0, yaw=0), MODEL.format(name="far_up", z=1.5, yaw=0)
    assert not covered(world(tmp_path, low, shelf)["low"], world(tmp_path, low, shelf).values())
    # One body across two others rests on both
    bridge = MODEL.format(name="top", z=0.3, yaw=0).replace("<pose>0 0 0.3", "<pose>0.35 0 0.3")
    right = MODEL.format(name="right", z=0, yaw=0).replace("<pose>0 0 0 ", "<pose>0.6 0 0 ")
    found = world(tmp_path, low, right, bridge)
    assert covered(found["low"], found.values())
    assert covered(found["right"], found.values())


def test_models_that_cannot_be_recreated_stay_out(tmp_path):
    nested = (
        f'<model name="rack"><pose>5 0 0 0 0 0</pose>{MODEL.format(name="in", z=0, yaw=0)}</model>'
    )
    relative = MODEL.format(name="rel", z=0, yaw=0).replace(
        "<pose>0 0 0 ", '<pose relative_to="x">0 0 0 '
    )
    bare = '<model name="bare"><static>true</static><duatic:grabbable/></model>'
    assert world(tmp_path, nested, relative, bare) == {}


def test_a_reset_brings_a_body_back(tmp_path):
    body = world(tmp_path, MODEL.format(name="a", z=0, yaw=0))["a"]
    body.position, body.live = (3.0, 0.0, 0.0), True
    body.reset()
    assert body.position == (0.0, 0.0, 0.0) and not body.live


def test_compose_turns_the_child_with_its_parent():
    quarter = (0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4))
    x, y, z = compose(((1.0, 2.0, 0.0), quarter), (0.5, 0.0, 0.2))
    assert (round(x, 6), round(y, 6), round(z, 6)) == (1.0, 2.5, 0.2)
