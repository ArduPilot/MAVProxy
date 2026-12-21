"""Map menu commands fill in the click position and the altitude dialog result."""
import importlib.util
from multiprocessing.reduction import ForkingPickler
from pathlib import Path
import queue
import sys
from types import SimpleNamespace
import unittest
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from MAVProxy.modules import mavproxy_map
from MAVProxy.modules.lib import mp_menu, wx_util
from MAVProxy.modules.lib.mp_menu import MPMenuCallTextDropdownDialog, MPMenuSubMenu
from pymavlink import mavutil

COMMAND = 'command_int (FRAME) WAYPOINT_USER_1 0 0 0 0 0 0 (LAT) (LON) (ALT)'


class MapMenuCommandTests(unittest.TestCase):
    def setUp(self):
        self.sent = []
        self.map = mavproxy_map.MapModule.__new__(mavproxy_map.MapModule)
        self.map.mpstate = SimpleNamespace(
            click_location=(-35.3632621, 149.1652374),
            settings=SimpleNamespace(guidedalt=100, flytoframe='AGL', height_unit='m'),
            functions=SimpleNamespace(process_stdin=self.sent.append))
        self.map.default_popup = MPMenuSubMenu('Popup', items=[])
        self.map.map = mock.Mock()

    def select(self, item, handler_result=None):
        item.handler_result = handler_result
        with mock.patch('builtins.print') as report:
            self.map.handle_menu_event(SimpleNamespace(menuitem=item, latlon=None))
        return report

    def add(self, command):
        self.map.cmd_menu_add(['"Test:Item"'] + command.split())
        return self.map.default_popup.items[0].items[0]

    def test_altitude_command_uses_the_fly_to_dialog(self):
        item = self.add(COMMAND)
        self.assertIsInstance(item.handler, MPMenuCallTextDropdownDialog)
        self.assertEqual(item.handler.title, 'Altitude')
        self.assertEqual(item.handler.default_dropdown, 'AGL')
        self.assertIsNone(self.add('wp list').handler)

    def test_popup_survives_loading_a_second_map(self):
        self.add(COMMAND)
        importlib.reload(mavproxy_map)
        popup = ForkingPickler.loads(ForkingPickler.dumps(self.map.default_popup))
        self.assertTrue(popup.items[0].items[0].handler.validator('120', 'AGL'))

    def test_click_altitude_and_frame_are_filled_in(self):
        frames = {
            'AboveHome': mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            'AGL': mavutil.mavlink.MAV_FRAME_GLOBAL_TERRAIN_ALT,
            'AMSL': mavutil.mavlink.MAV_FRAME_GLOBAL,
        }
        item = self.add(COMMAND)
        for name, frame in frames.items():
            with self.subTest(frame=name):
                self.sent.clear()
                self.select(item, '120 ' + name)
                # Earlier queued commands must still see the original frame.
                self.assertEqual(self.map.settings.flytoframe, 'AGL')
                self.assertEqual(self.sent, [
                    'set flytoframe %s; command_int %u WAYPOINT_USER_1 0 0 0 0 0 0 -353632621 1491652374 120.0' %
                    (name, frame)])

    def test_menu_frame_is_applied_in_input_order(self):
        from MAVProxy import mavproxy
        from MAVProxy.modules import mavproxy_cmdlong, mavproxy_mode
        from pymavlink import mavparm

        opts = SimpleNamespace(setup=False, nowait=True, baudrate=57600, rtscts=False, moddebug=0)
        with mock.patch.multiple(mavproxy, opts=opts, mavparm=mavparm, create=True):
            state = mavproxy.MPState()
            state.command_map = mavproxy.command_map.copy()
            state.completion_functions = {}
            state.input_queue = queue.Queue()
            state.input_count = 0
            state.click_location = self.map.mpstate.click_location
            state.mav_master = []
            state.master = mock.Mock()
            self.map.mpstate = state
            mavproxy_mode.init(state)
            mavproxy_cmdlong.init(state)

            # Run one pass through the real input queue without any links.
            with mock.patch.multiple(mavproxy, mpstate=state, command_map=state.command_map,
                                     periodic_tasks=state.status.stop_event.set):
                state.functions.process_stdin('guided 100')
                self.select(self.add(COMMAND), '120 AMSL')
                state.functions.process_stdin('guided 140')
                mavproxy.main_loop()

        calls = state.master().mav.command_int_send.call_args_list
        mav = mavutil.mavlink
        self.assertEqual([(c.args[2], c.args[3], c.args[-1]) for c in calls], [
            (mav.MAV_FRAME_GLOBAL_RELATIVE_ALT, mav.MAV_CMD_DO_REPOSITION, 100),
            (mav.MAV_FRAME_GLOBAL, mav.MAV_CMD_WAYPOINT_USER_1, 120),
            (mav.MAV_FRAME_GLOBAL, mav.MAV_CMD_DO_REPOSITION, 140)])

    def test_altitude_is_converted_from_feet(self):
        self.map.settings.height_unit = 'feet'
        self.select(self.add(COMMAND), '328.084 AGL')
        self.assertAlmostEqual(float(self.sent[0].split()[-1]), 100.0, places=3)

    def test_altitude_and_frame_must_be_used_together(self):
        for command in ('command_int GLOBAL 31000 0 0 0 0 0 0 (LAT) (LON) (ALT)',
                        'command_int (FRAME) 31000 0 0 0 0 0 0 (LAT) (LON) 100'):
            with self.subTest(command=command):
                with mock.patch('builtins.print') as report:
                    self.map.cmd_menu(['add', 'Item'] + command.split())
                report.assert_called_once_with('(ALT) and (FRAME) must be used together')
        self.assertEqual(self.map.default_popup.items, [])

    def test_menu_add_alone_describes_the_placeholders(self):
        with mock.patch('builtins.print') as report:
            self.map.cmd_menu(['add'])
        self.assertIn('(LAT)', report.call_args_list[1].args[0])

    @unittest.skipUnless(wx_util.safe and importlib.util.find_spec('wx'), 'requires wxPython')
    def test_queued_selections_keep_their_dialog_result_and_popup_position(self):
        from MAVProxy.modules.mavproxy_map.mp_slipmap_ui import MPSlipMapFrame

        item = self.add(COMMAND)
        obj = SimpleNamespace(popup_menu=MPMenuSubMenu('Object', items=[]))
        state = SimpleNamespace(popup_objects=None, popup_latlon=(-35.2, 149.3),
                                default_popup=self.map.map.add_object.call_args.args[0],
                                event_queue=queue.Queue())
        frame = SimpleNamespace(state=state, menu=mp_menu.MPMenuTop([]))
        event = SimpleNamespace(GetId=lambda: 42)
        with mock.patch.object(item, 'id', return_value=42), \
                mock.patch.object(item.handler, 'call', side_effect=[None, '120 AGL']):
            MPSlipMapFrame.on_menu(frame, event)
            state.popup_objects = [obj]
            state.popup_latlon = (-35.1, 149.2)
            MPSlipMapFrame.on_menu(frame, event)
        self.map.handle_menu_event(state.event_queue.get_nowait())
        self.assertEqual(self.sent, [])
        self.map.handle_menu_event(state.event_queue.get_nowait())
        self.assertEqual(self.sent[0].split()[-3:-1], ['-351000000', '1492000000'])

    def test_invalid_altitude_preserves_fly_to_defaults(self):
        item = self.add(COMMAND)
        wx = mock.MagicMock()
        wx.Dialog.return_value.ShowModal.return_value = wx.ID_OK
        text = wx.TextCtrl.return_value
        choice = wx.Choice.return_value
        with mock.patch.dict(sys.modules, {'MAVProxy.modules.lib.wx_loader': SimpleNamespace(wx=wx)}), \
                mock.patch.dict(mp_menu.last_value_selection, clear=True), \
                mock.patch.dict(mp_menu.last_dropdown_selection, clear=True):
            text.GetValue.return_value = '125'
            choice.GetSelection.return_value = 2
            self.assertEqual(item.handler.call(), '125 AMSL')

            choice.GetSelection.return_value = 0
            for value in ('nan', '1e39', '-1e39'):
                text.GetValue.return_value = value
                with self.subTest(value=value), mock.patch('builtins.print') as report:
                    self.assertIsNone(item.handler.call())
                    report.assert_called_once_with('Bad altitude')

            text.GetValue.side_effect = lambda: wx.TextCtrl.call_args.kwargs['value']
            choice.GetSelection.side_effect = lambda: choice.SetSelection.call_args.args[0]
            self.assertEqual(self.map.altitude_dialog().call(), '125 AMSL')

    def test_cancelled_dialog_sends_nothing(self):
        self.select(self.add(COMMAND), None)
        self.assertEqual(self.sent, [])

    def test_bad_altitude_sends_nothing(self):
        item = self.add(COMMAND)
        for result in ('high AGL', ' AGL', '100 m AGL', 'nan AGL', 'inf AGL', '1e999 AGL',
                       '1e39 AMSL', '-1e39 AMSL'):
            with self.subTest(result=result):
                report = self.select(item, result)
                report.assert_called_once_with('Bad altitude')
        self.assertEqual(self.sent, [])
        self.assertEqual(self.map.mpstate.settings.flytoframe, 'AGL')

    def test_bad_frame_sends_nothing(self):
        report = self.select(self.add(COMMAND), '100 m')
        report.assert_called_once_with('Bad altitude frame')
        self.assertEqual(self.sent, [])
        self.assertEqual(self.map.mpstate.settings.flytoframe, 'AGL')

    def test_commands_of_other_menus_are_not_expanded(self):
        chooser = SimpleNamespace(returnkey='# wp load ', handler=object())
        self.select(chooser, '(LAT).waypoints')
        layer = SimpleNamespace(returnkey='# kml toggle "(ALT) (LAT)"', handler=None)
        self.select(layer)
        self.add('guided ')
        fly_to = SimpleNamespace(returnkey='# guided ', handler=object())
        self.select(fly_to, '100 AGL')
        self.assertEqual(self.sent, ['wp load (LAT).waypoints', 'kml toggle "(ALT) (LAT)"', 'guided 100 AGL'])

    def test_missing_click_sends_nothing(self):
        self.map.mpstate.click_location = None
        report = self.select(self.add(COMMAND), '120 AGL')
        report.assert_called_once_with('No map click position available')
        self.assertEqual(self.sent, [])

    def test_click_position_without_dialog(self):
        self.select(self.add('command_int GLOBAL DO_SET_ROI_LOCATION 0 0 0 0 0 0 (LAT) (LON) 0'))
        self.assertEqual(self.sent, ['command_int GLOBAL DO_SET_ROI_LOCATION 0 0 0 0 0 0 -353632621 1491652374 0'])

    def test_other_commands_are_unchanged(self):
        self.select(self.add('command_int GLOBAL_RELATIVE_ALT WAYPOINT_USER_1 0 0 0 0 0 0 0 0 0'))
        fly_to = SimpleNamespace(returnkey='# guided ', handler=object())
        self.select(fly_to, '100 AGL')
        self.assertEqual(self.sent, ['command_int GLOBAL_RELATIVE_ALT WAYPOINT_USER_1 0 0 0 0 0 0 0 0 0', 'guided 100 AGL'])


if __name__ == '__main__':
    unittest.main()
