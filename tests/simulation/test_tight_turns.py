"""Check that Nav2 does not ask the simulated robot for curves that stop or reverse its inner track.

Requires xacro (provided by the ROS image, or install with ``pip install xacro``).
"""

import math
from pathlib import Path
from xml.etree import ElementTree

import pytest
import yaml

xacro = pytest.importorskip('xacro', reason='Robot model tests require the ROS xacro package')
SRC = Path(__file__).resolve().parents[2] / 'src'
MODEL = SRC / 'devkit_simulation/urdf/sowbot_01.xacro'
NAV2_PARAMS = SRC / 'devkit_bringup/config/nav2_params_sim.yaml'


def test_inner_track_keeps_moving_forward_on_tightest_curve():
    """Compare the tightest curve at the full lookahead distance with the radius that stops the inner track."""
    follow_path = yaml.safe_load(NAV2_PARAMS.read_text(encoding='utf-8'))[
        'controller_server']['ros__parameters']['FollowPath']
    assert follow_path['use_rotate_to_heading']
    # NOTE: Pure pursuit curvature is 2 * sin(heading error) / lookahead.
    # Above the minimum angle the robot turns on the spot instead.
    tightest_radius = follow_path['lookahead_dist'] / (2 * math.sin(follow_path['rotate_to_heading_min_angle']))

    robot = ElementTree.fromstring(xacro.process_file(str(MODEL)).toxml())
    plugin = robot.find(".//plugin[@name='gz::sim::systems::TrackedVehicle']")
    assert plugin is not None
    # NOTE: TrackedVehicle sets the inner track to v - w * separation / (2 * efficiency).
    stopping_radius = float(plugin.findtext('tracks_separation', '')) / (
        2 * float(plugin.findtext('steering_efficiency', '')))

    assert tightest_radius > stopping_radius
