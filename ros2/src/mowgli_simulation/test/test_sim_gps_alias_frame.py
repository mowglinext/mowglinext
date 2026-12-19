# Copyright 2026 Mowgli Project
# SPDX-License-Identifier: GPL-3.0

"""Webots must publish the same gps alias frame as the physical URDF."""

from pathlib import Path
import xml.etree.ElementTree as ET


_SIM_URDF = (
    Path(__file__).resolve().parents[1] / 'urdf_webots' / 'mowgli_webots.urdf'
)


def test_gps_frame_is_an_identity_alias_of_gps_link():
    sim = ET.parse(_SIM_URDF).getroot()
    assert sim.find("./link[@name='gps']") is not None
    joints = [j for j in sim.findall('joint') if j.find('child').attrib['link'] == 'gps']
    assert len(joints) == 1
    joint = joints[0]
    assert joint.attrib['type'] == 'fixed'
    assert joint.find('parent').attrib['link'] == 'gps_link'
    origin = joint.find('origin')
    for attribute in ('xyz', 'rpy'):
        assert [float(v) for v in origin.attrib[attribute].split()] == [0.0, 0.0, 0.0]
