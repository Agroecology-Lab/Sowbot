"""Unit tests for the service-backed joystick and topology cards."""
# pylint: disable=protected-access
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from devkit_ui.constants import FULLSCREEN_MAP_PATH
from devkit_ui.models import TopoDoc, TopoNode
from devkit_ui.view_models import run_view_model
from devkit_ui.view_models.global_view_model import GlobalViewModel
from devkit_ui.view_models.run_view_model import RunViewModel
from devkit_ui.view_models.topology_view_model import TopologyViewModel
from test_run_ui import fake_ui, nicegui

with patch.dict(sys.modules, {'nicegui': nicegui}):
    # pylint: disable-next=ungrouped-imports  # UI imports require the NiceGUI patch.
    from devkit_ui.pages.run import joystick_control_card, node_map_card


class TestJoystickControlCard(unittest.TestCase):
    def setUp(self):
        """Build the joystick card with fake UI elements and a mock drive service."""
        fake_ui.reset()
        self.enterContext(patch.object(joystick_control_card, 'ui', fake_ui))
        self.enterContext(patch.object(joystick_control_card, 'request_host', return_value='robot.local'))
        self.app = Mock(soft_estop_active=False)
        self.global_vm = GlobalViewModel(self.app)
        self.run_vm = RunViewModel(self.app)
        self.card = joystick_control_card.JoystickControlCard(self.global_vm, self.run_vm)

    def test_move_converts_event_values_and_maps_vertical_axis_to_forward_speed(self):
        """Verify joystick string coordinates become numeric forward and turn commands."""
        joystick = fake_ui.find('joystick')

        joystick.kwargs['on_move'](SimpleNamespace(x='-0.25', y='0.75'))

        self.app.move_joystick.assert_called_once_with(0.75, -0.25)

    def test_row_debug_stream_is_embedded_below_the_joystick_from_the_request_host(self):
        """Verify the debug image points at web_video_server on the host the browser used."""
        frame = fake_ui.find('img')

        self.assertIn(
            'src="http://robot.local:8081/stream?topic=/caatinga_vision/row_nav/debug_image'
            '&width=260&height=195&type=mjpeg"',
            frame.properties,
        )
        self.assertGreater(
            fake_ui.elements.index(frame), fake_ui.elements.index(fake_ui.find('joystick'))
        )

    def test_release_sends_zero_speed(self):
        """Verify releasing the joystick requests zero forward and turn speeds."""
        fake_ui.find('joystick').kwargs['on_end'](None)

        self.app.move_joystick.assert_called_once_with(0.0, 0.0)

    def test_client_heartbeat_keeps_a_fixed_gesture_active_until_release(self):
        """Verify client heartbeat callbacks keep a held command alive through the page timer."""
        joystick = fake_ui.find('joystick')
        with patch.object(run_view_model.time, 'monotonic', return_value=1000.0) as clock:
            joystick.kwargs['on_move'](SimpleNamespace(x='-0.25', y='0.75'))
            for _ in range(6):
                clock.return_value += run_view_model.JOYSTICK_INPUT_LEASE_S / 2
                joystick.handlers['start']()
                fake_ui.timers[0].callback()

            self.assertEqual(self.app.move_joystick.call_count, 7)
            for command in self.app.move_joystick.call_args_list:
                self.assertEqual(command.args, (0.75, -0.25))

            joystick.kwargs['on_end'](None)
            joystick.handlers['start']()
            fake_ui.timers[0].callback()

        self.assertEqual(self.app.move_joystick.call_count, 8)
        self.app.move_joystick.assert_called_with(0.0, 0.0)

    def test_arm_and_disarm_buttons_replace_the_soft_estop_button(self):
        """Verify the card offers Arm and Disarm, each calling its own request, and no e-stop button."""
        self.assertIsNone(getattr(self.card, 'estop_btn', None))
        self.assertEqual((self.card.arm_btn.text, self.card.disarm_btn.text), ('Arm', 'Disarm'))
        self.assertIn('color=negative', self.card.disarm_btn.properties)

        self.card.arm_btn.on_click(None)
        self.app.arm.assert_called_once_with()
        self.app.disarm.assert_not_called()

        self.card.disarm_btn.on_click(None)
        self.app.disarm.assert_called_once_with()

    def test_flight_controller_status_label_follows_the_last_request(self):
        """Verify the status label shows the outcome the drive service last stored."""
        label = next(e for e in fake_ui.elements
                     if e.binding is not None and e.binding.attribute == 'fc_status')
        self.app.fc_status = 'arm: arm sent'

        self.assertEqual(label.refresh_binding(), 'arm: arm sent')

    def test_pose_label_tracks_view_model(self):
        """Verify the pose label binding follows updates in the run view model."""
        label = fake_ui.find('label', 'no odom')
        self.run_vm.joystick.pose_lbl = '(1.00, -2.00)'

        self.assertEqual(label.refresh_binding(), '(1.00, -2.00)')


class TestNodeMapCard(unittest.TestCase):
    def setUp(self):
        """Build a map card with fake timers and spies on both SVG renderers."""
        fake_ui.reset()
        self.enterContext(patch.object(node_map_card, 'ui', fake_ui))
        self.ui_on = self.enterContext(patch.object(fake_ui, 'on', create=True))
        self.inject_click_js = self.enterContext(patch.object(node_map_card, 'inject_click_js'))
        self.build_svg = self.enterContext(patch.object(
            node_map_card, 'build_svg', wraps=node_map_card.build_svg))
        self.build_robot_svg = self.enterContext(patch.object(
            node_map_card, 'build_robot_svg', wraps=node_map_card.build_robot_svg))
        self.vm = TopologyViewModel(Mock())
        self.vm.update_doc(self.make_doc())
        self.pose = RunViewModel.NodeMap(robot_pose=(1.0, 1.0, 0.25))
        self.card = node_map_card.NodeMapCard(self.vm, self.pose)
        self.refresh = fake_ui.timers[0].callback

    @staticmethod
    def make_doc(*, end_x=4.0, connected=True):
        """Return a two-node map with configurable endpoint position and connectivity."""
        return TopoDoc(name='field', nodes=[
            TopoNode(name='A', x=0.0, y=0.0, edges=['B'] if connected else []),
            TopoNode(name='B', x=end_x, y=4.0),
        ])

    def test_card_links_to_the_fullscreen_map_in_a_new_tab(self):
        """Verify the Run tab card offers a real link that opens the full-screen map in a new tab."""
        button = fake_ui.find('button')

        self.assertIn(f'href={FULLSCREEN_MAP_PATH}', button.properties)
        self.assertIn('target=_blank', button.properties)

    def test_fullscreen_card_fills_the_window_without_the_link(self):
        """Verify the full-screen card has no button to itself and stretches both SVG layers."""
        fake_ui.reset()
        with patch.object(node_map_card, 'enable_zoom') as enable_zoom:
            card = node_map_card.NodeMapCard(self.vm, self.pose, fullscreen=True)

        viewport, content = (e for e in fake_ui.elements if e.kind == 'div')
        enable_zoom.assert_called_once_with(f'c{viewport.id}', f'c{content.id}')

        # The fake ui records .style() calls in 'styles'; the real ui.card has no such member.
        self.assertEqual(card.styles, ['height:100vh'])  # pylint: disable=no-member
        self.assertFalse([e for e in fake_ui.elements if e.kind == 'button'])
        self.assertIn('[&_svg]:h-full', card._map_html.class_names)
        self.assertEqual(card._map_html.class_names, card._robot_html.class_names)

    def test_node_click_ignores_invalid_payloads_and_selects_existing_node(self):
        """Verify the map registers a handler that validates the selected node."""
        self.assertEqual(self.ui_on.call_args.args[0], 'topo_node_clicked')
        callback = self.ui_on.call_args.args[1]
        self.vm.set_selected_node('A')
        for args in (None, {}, {'node': ''}, {'node': 'missing'}):
            with self.subTest(args=args):
                callback(SimpleNamespace(args=args))
                self.assertEqual(self.vm.selected_node, 'A')
        callback(SimpleNamespace(args={'node': 'B'}))
        self.assertEqual(self.vm.selected_node, 'B')
        self.vm.update_doc(None)
        callback(SimpleNamespace(args={'node': 'A'}))
        self.assertIsNone(self.vm.selected_node)

    def test_first_tick_draws_both_layers_and_unchanged_ticks_do_no_work(self):
        """Verify initial rendering draws both layers and unchanged refreshes skip redraws."""
        self.inject_click_js.assert_called_once_with()
        self.assertEqual(fake_ui.timers[0].interval, 0.2)

        self.refresh()
        self.refresh()

        self.build_svg.assert_called_once_with(self.vm.topo_doc, None, '—')
        self.assert_robot_rendered_once(self.pose.robot_pose)
        self.assertIn('<svg', self.card._map_html.content)
        self.assertIn('<circle', self.card._robot_html.content)

    def test_selection_and_current_node_redraw_map_without_redrawing_robot(self):
        """Verify selection and localization changes redraw only the topology layer."""
        self.refresh()
        self.build_svg.reset_mock()
        self.build_robot_svg.reset_mock()

        self.vm.set_selected_node('B')
        self.refresh()
        self.build_svg.assert_called_once_with(self.vm.topo_doc, 'B', '—')
        self.build_svg.reset_mock()
        self.vm.set_current_node('A')
        self.refresh()

        self.build_svg.assert_called_once_with(self.vm.topo_doc, 'B', 'A')
        self.build_robot_svg.assert_not_called()

    def test_small_pose_noise_is_ignored_but_motion_and_pose_loss_update_overlay(self):
        """Verify pose filtering suppresses small changes and redraws motion or pose loss."""
        self.refresh()
        self.build_svg.reset_mock()
        self.build_robot_svg.reset_mock()
        self.pose.robot_pose = (1.01, 1.01, 0.251)
        self.refresh()
        self.build_robot_svg.assert_not_called()

        self.pose.robot_pose = (1.11, 1.0, 0.27)
        self.refresh()
        self.assert_robot_rendered_once(self.pose.robot_pose)
        self.build_robot_svg.reset_mock()
        self.pose.robot_pose = None
        self.refresh()

        self.assert_robot_rendered_once(None)
        self.assertNotIn('<circle', self.card._robot_html.content)
        self.build_svg.assert_not_called()

    def test_node_addition_updates_both_layers(self):
        """Verify adding a node refreshes the topology and robot coordinate mapping."""
        self.refresh()
        self.build_svg.reset_mock()
        self.build_robot_svg.reset_mock()
        self.vm.topo_doc.add_node(TopoNode(name='C', x=8.0, y=8.0))

        self.refresh()

        self.build_svg.assert_called_once()
        self.build_robot_svg.assert_called_once()
        self.assertIn('C', self.card._map_html.content)

    def test_empty_document_displays_placeholder_and_clears_robot(self):
        """Verify an empty document shows a placeholder and removes the robot marker."""
        self.refresh()
        self.vm.update_doc(TopoDoc(name='empty'))

        self.refresh()

        self.assertIn('No map loaded', self.card._map_html.content)
        self.assertNotIn('<circle', self.card._robot_html.content)

    def test_clearing_document_displays_placeholder_and_clears_robot(self):
        """Verify clearing the document shows a placeholder and removes the robot marker."""
        self.refresh()
        self.vm.update_doc(None)

        self.refresh()

        self.assertIn('No map loaded', self.card._map_html.content)
        self.assertNotIn('<circle', self.card._robot_html.content)

    def test_same_names_with_new_positions_refresh_map_and_robot_bounds(self):
        """Verify moved nodes redraw the map and update robot overlay coordinates."""
        self.refresh()
        previous_robot = self.card._robot_html.content
        self.build_svg.reset_mock()
        self.build_robot_svg.reset_mock()
        self.vm.update_doc(self.make_doc(end_x=8.0))

        self.refresh()

        self.build_svg.assert_called_once_with(self.vm.topo_doc, None, '—')
        self.assert_robot_rendered_once(self.pose.robot_pose)
        self.assertNotEqual(self.card._robot_html.content, previous_robot)

    def test_same_names_with_changed_edges_refresh_map(self):
        """Verify changed connectivity refreshes the topology even when node names match."""
        self.refresh()
        previous_map = self.card._map_html.content
        self.vm.update_doc(self.make_doc(connected=False))

        self.refresh()

        self.build_svg.assert_called_with(self.vm.topo_doc, None, '—')
        self.assertNotEqual(self.card._map_html.content, previous_map)

    def assert_robot_rendered_once(self, pose):
        """Assert one robot overlay render used the current document nodes and expected pose."""
        self.build_robot_svg.assert_called_once()
        nodes, actual_pose = self.build_robot_svg.call_args.args
        self.assertEqual(list(nodes), list(self.vm.topo_doc.nodes))
        self.assertEqual(actual_pose, pose)


if __name__ == '__main__':
    unittest.main()
