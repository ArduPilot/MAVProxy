"""Failed module initialization must not leave partial registrations behind."""

from contextlib import contextmanager
import gc
import sys
import threading
import types
import unittest
import weakref
from types import SimpleNamespace
from unittest import mock

from MAVProxy import mavproxy
from MAVProxy.modules.lib import mp_module


def _make_state():
    state = mavproxy.MPState.__new__(mavproxy.MPState)
    state.modules = []
    state.public_modules = {}
    state.multi_instance = {}
    state.instance_count = {}
    state.command_map = {}
    state.completions = {}
    state.completion_functions = {}
    state.map = None
    state.map_functions = {}
    state.settings = SimpleNamespace(
        moddebug=0,
        guidedalt=100,
        flytoframe='AboveHome',
    )
    state.master = lambda: None
    return state


@contextmanager
def _patch_mpslipmap(replacement):
    try:
        from MAVProxy.modules.mavproxy_map import mp_slipmap
    except ImportError:
        from MAVProxy.modules import mavproxy_map
        fake_slipmap = types.ModuleType('MAVProxy.modules.mavproxy_map.mp_slipmap')
        fake_slipmap.MPSlipMap = replacement
        fake_slipmap.SlipDefaultPopup = mock.Mock()
        had_attr = hasattr(mavproxy_map, 'mp_slipmap')
        old_attr = getattr(mavproxy_map, 'mp_slipmap', None)
        with mock.patch.dict(
            sys.modules, {'MAVProxy.modules.mavproxy_map.mp_slipmap': fake_slipmap}
        ):
            mavproxy_map.mp_slipmap = fake_slipmap
            try:
                yield
            finally:
                if had_attr:
                    mavproxy_map.mp_slipmap = old_attr
                elif hasattr(mavproxy_map, 'mp_slipmap'):
                    delattr(mavproxy_map, 'mp_slipmap')
    else:
        with mock.patch.object(mp_slipmap, 'MPSlipMap', replacement):
            yield


class LoadModuleCleanupTests(unittest.TestCase):
    def setUp(self):
        self._had_mpstate = hasattr(mavproxy, 'mpstate')
        self.prev_mpstate = getattr(mavproxy, 'mpstate', None)
        self.state = _make_state()
        mavproxy.mpstate = self.state

    def tearDown(self):
        if self._had_mpstate:
            mavproxy.mpstate = self.prev_mpstate
        elif hasattr(mavproxy, 'mpstate'):
            delattr(mavproxy, 'mpstate')

    def test_failed_map_init_does_not_leave_zombie_public_module(self):
        with _patch_mpslipmap(mock.Mock(side_effect=Exception('map not ready'))):
            with self.assertRaisesRegex(Exception, 'map not ready'):
                self.state.load_module('map', quiet=True)

        self.assertEqual(self.state.modules, [])
        self.assertIsNone(self.state.module('map'))
        self.assertEqual(self.state.public_modules, {})
        self.assertEqual(self.state.multi_instance, {})
        self.assertEqual(self.state.instance_count, {})
        self.assertEqual(self.state.command_map, {})
        self.assertEqual(self.state.completions, {})
        self.assertIsNone(self.state.map)
        self.assertEqual(self.state.map_functions, {})

        # A subsequent retry gets instance 1 ('map'), not 'map2'.
        with _patch_mpslipmap(mock.Mock(return_value=mock.Mock())):
            self.assertTrue(self.state.load_module('map', quiet=True))

        self.assertIn('map', self.state.public_modules)
        self.assertEqual(self.state.public_modules['map'].name, 'map')
        self.assertEqual(self.state.public_modules['map'].instance, 1)
        self.assertEqual(self.state.instance_count['map'], 1)

    def test_import_error_during_init_rolls_back_registration(self):
        class FailingImportModule(mp_module.MPModule):
            def __init__(self, mpstate):
                super().__init__(
                    mpstate, 'fakemap', 'fake map', public=True, multi_instance=True
                )
                self.add_command('fakemap', lambda args: None, 'fake map cmd', ['opt'])
                raise ImportError('missing optional dependency')

        fake_mod = types.ModuleType('MAVProxy.modules.mavproxy_fakemap')
        fake_mod.init = lambda mpstate: FailingImportModule(mpstate)

        with mock.patch.object(mavproxy, 'import_package', return_value=fake_mod), \
                mock.patch.object(mavproxy, 'reload', return_value=fake_mod), \
                mock.patch('builtins.print'):
            ok = self.state.load_module('fakemap', quiet=True)

        self.assertFalse(ok)
        self.assertEqual(self.state.modules, [])
        self.assertIsNone(self.state.module('fakemap'))
        self.assertEqual(self.state.public_modules, {})
        self.assertEqual(self.state.multi_instance, {})
        self.assertEqual(self.state.instance_count, {})
        self.assertEqual(self.state.command_map, {})
        self.assertEqual(self.state.completions, {})

    def test_second_instance_failure_preserves_first_instance(self):
        first_map = mock.Mock()
        with _patch_mpslipmap(mock.Mock(return_value=first_map)):
            self.assertTrue(self.state.load_module('map', quiet=True))
            first_module = self.state.module('map')
            self.assertIsNotNone(first_module)

        with _patch_mpslipmap(mock.Mock(side_effect=Exception('map not ready'))):
            with self.assertRaisesRegex(Exception, 'map not ready'):
                self.state.load_module('map', quiet=True)

        self.assertEqual(len(self.state.modules), 1)
        self.assertIs(self.state.module('map'), first_module)
        self.assertIsNone(self.state.module('map2'))
        self.assertEqual(self.state.multi_instance['map'], [first_module])
        self.assertEqual(self.state.instance_count['map'], 1)
        self.assertIs(self.state.map, first_map)
        self.assertIn('draw_lines', self.state.map_functions)

    def test_non_mpmodule_return_and_command_map_identity_preserved(self):
        cmd_map_ref = self.state.command_map
        cmd_map_ref['existing'] = (lambda args: None, 'existing')

        class PartialModule(mp_module.MPModule):
            def __init__(self, mpstate):
                super().__init__(mpstate, 'badmod', 'bad', public=True)
                self.add_command('badcmd', lambda args: None, 'bad cmd', ['x'])
                self.add_completion_function('(BAD)', lambda text: [])

        fake_mod = types.ModuleType('MAVProxy.modules.mavproxy_badmod')

        def bad_init(mpstate):
            PartialModule(mpstate)
            return None

        fake_mod.init = bad_init

        with mock.patch.object(mavproxy, 'import_package', return_value=fake_mod), \
                mock.patch.object(mavproxy, 'reload', return_value=fake_mod), \
                mock.patch('builtins.print'):
            ok = self.state.load_module('badmod', quiet=True)

        self.assertFalse(ok)
        self.assertIs(self.state.command_map, cmd_map_ref)
        self.assertEqual(list(cmd_map_ref.keys()), ['existing'])
        self.assertNotIn('badmod', self.state.public_modules)
        self.assertNotIn('badcmd', self.state.completions)
        self.assertNotIn('(BAD)', self.state.completion_functions)

    def test_unhashable_module_rollback(self):
        class UnhashableModule(mp_module.MPModule):
            def __init__(self, mpstate, fail=False):
                super().__init__(
                    mpstate, 'eqmod', 'unhashable', public=True, multi_instance=True
                )
                self.add_command('eqcmd', lambda args: None, 'eq cmd', ['x'])
                if fail:
                    raise RuntimeError('boom')

            def __eq__(self, other):
                return self is other

        ok_mod = types.ModuleType('MAVProxy.modules.mavproxy_eqmod')
        ok_mod.init = lambda mpstate: UnhashableModule(mpstate, fail=False)
        with mock.patch.object(mavproxy, 'import_package', return_value=ok_mod), \
                mock.patch.object(mavproxy, 'reload', return_value=ok_mod):
            self.assertTrue(self.state.load_module('eqmod', quiet=True))

        fail_mod = types.ModuleType('MAVProxy.modules.mavproxy_eqmod')
        fail_mod.init = lambda mpstate: UnhashableModule(mpstate, fail=True)
        with mock.patch.object(mavproxy, 'import_package', return_value=fail_mod), \
                mock.patch.object(mavproxy, 'reload', return_value=fail_mod):
            with self.assertRaisesRegex(RuntimeError, 'boom'):
                self.state.load_module('eqmod', quiet=True)

        self.assertEqual(len(self.state.modules), 1)
        self.assertEqual(self.state.instance_count['eqmod'], 1)
        self.assertEqual(len(self.state.multi_instance['eqmod']), 1)

    def test_failed_outer_load_preserves_max_surviving_instance_count(self):
        class NestedMultiModule(mp_module.MPModule):
            def __init__(self, mpstate, fail=False):
                super().__init__(
                    mpstate, 'mx', 'nested multi', public=True, multi_instance=True
                )
                if fail:
                    mpstate.load_module('mx', quiet=True)
                    raise RuntimeError('outer boom')

        outer_mod = types.ModuleType('MAVProxy.modules.mavproxy_mx')
        outer_mod.init = lambda mpstate: NestedMultiModule(mpstate, fail=True)
        inner_mod = types.ModuleType('MAVProxy.modules.mavproxy_mx')
        inner_mod.init = lambda mpstate: NestedMultiModule(mpstate, fail=False)
        retry_mod = types.ModuleType('MAVProxy.modules.mavproxy_mx')
        retry_mod.init = lambda mpstate: NestedMultiModule(mpstate, fail=False)

        with mock.patch.object(
            mavproxy, 'import_package', side_effect=[outer_mod, inner_mod, retry_mod]
        ), mock.patch.object(
            mavproxy, 'reload', side_effect=[outer_mod, inner_mod, retry_mod]
        ):
            with self.assertRaisesRegex(RuntimeError, 'outer boom'):
                self.state.load_module('mx', quiet=True)

            self.assertEqual(self.state.instance_count['mx'], 2)
            self.assertEqual(len(self.state.multi_instance['mx']), 1)
            self.assertIn('mx2', self.state.public_modules)
            surviving = self.state.public_modules['mx2']

            self.assertTrue(self.state.load_module('mx', quiet=True))

        self.assertIs(self.state.public_modules['mx2'], surviving)
        self.assertIn('mx3', self.state.public_modules)
        self.assertEqual(self.state.public_modules['mx3'].instance, 3)
        self.assertEqual(self.state.instance_count['mx'], 3)

    def test_failed_retry_does_not_resurrect_map_cleared_by_unload(self):
        old_map = mock.Mock(name='old_map')
        old_draw = mock.Mock(name='old_draw')
        self.state.map = old_map
        self.state.map_functions = {'draw_lines': old_draw}

        fake_mod = types.ModuleType('MAVProxy.modules.mavproxy_map')

        def fail_after_unload_clears_map(mpstate):
            # Simulate a timed-out unload thread clearing the map mid-retry.
            mpstate.map = None
            mpstate.map_functions = {}
            raise RuntimeError('map retry failed')

        fake_mod.init = fail_after_unload_clears_map
        with mock.patch.object(mavproxy, 'import_package', return_value=fake_mod), \
                mock.patch.object(mavproxy, 'reload', return_value=fake_mod):
            with self.assertRaisesRegex(RuntimeError, 'map retry failed'):
                self.state.load_module('map', quiet=True)

        self.assertIsNone(self.state.map)
        self.assertEqual(self.state.map_functions, {})

        new_map = mock.Mock(name='new_map')
        new_draw = mock.Mock(name='new_draw')

        def fail_after_installing_new_map(mpstate):
            mpstate.map = new_map
            mpstate.map_functions = {'draw_lines': new_draw}
            raise RuntimeError('late map failure')

        fake_mod.init = fail_after_installing_new_map
        with mock.patch.object(mavproxy, 'import_package', return_value=fake_mod), \
                mock.patch.object(mavproxy, 'reload', return_value=fake_mod):
            with self.assertRaisesRegex(RuntimeError, 'late map failure'):
                self.state.load_module('map', quiet=True)

        self.assertIsNone(self.state.map)
        self.assertEqual(self.state.map_functions, {})

    def test_failed_retry_does_not_restore_unloaded_public_module(self):
        old_mod = mock.Mock(name='old_map_mod')
        self.state.public_modules['map'] = old_mod

        class FailingRetryMap(mp_module.MPModule):
            def __init__(self, mpstate):
                super().__init__(
                    mpstate, 'map', 'map', public=True, multi_instance=True
                )
                raise RuntimeError('retry failed')

        fake_mod = types.ModuleType('MAVProxy.modules.mavproxy_map')
        fake_mod.init = lambda mpstate: FailingRetryMap(mpstate)

        with mock.patch.object(mavproxy, 'import_package', return_value=fake_mod), \
                mock.patch.object(mavproxy, 'reload', return_value=fake_mod):
            with self.assertRaisesRegex(RuntimeError, 'retry failed'):
                self.state.load_module('map', quiet=True)

        self.assertIsNone(self.state.module('map'))
        self.assertNotIn('map', self.state.public_modules)
        self.assertEqual(self.state.multi_instance, {})
        self.assertEqual(self.state.instance_count, {})

    def test_failed_retry_does_not_restore_dead_prev_map(self):
        old_map = mock.Mock(name='old_map')
        old_map.is_alive.return_value = False
        old_draw = mock.Mock(name='old_draw')
        self.state.map = old_map
        self.state.map_functions = {'draw_lines': old_draw}

        fake_mod = types.ModuleType('MAVProxy.modules.mavproxy_map')

        def fail_after_unload_and_new_map(mpstate):
            mpstate.map = None
            mpstate.map_functions = {}
            mpstate.map = mock.Mock(name='new_map')
            mpstate.map_functions = {'draw_lines': mock.Mock(name='new_draw')}
            raise RuntimeError('late map failure')

        fake_mod.init = fail_after_unload_and_new_map
        with mock.patch.object(mavproxy, 'import_package', return_value=fake_mod), \
                mock.patch.object(mavproxy, 'reload', return_value=fake_mod):
            with self.assertRaisesRegex(RuntimeError, 'late map failure'):
                self.state.load_module('map', quiet=True)

        self.assertIsNone(self.state.map)
        self.assertEqual(self.state.map_functions, {})

        alive_map = mock.Mock(name='alive_map')
        alive_map.is_alive.return_value = True
        alive_draw = mock.Mock(name='alive_draw')
        self.state.map = alive_map
        self.state.map_functions = {'draw_lines': alive_draw}

        def fail_overwriting_alive_map(mpstate):
            mpstate.map = mock.Mock(name='retry_map')
            mpstate.map_functions = {'draw_lines': mock.Mock(name='retry_draw')}
            raise RuntimeError('late retry failure')

        fake_mod.init = fail_overwriting_alive_map
        with mock.patch.object(mavproxy, 'import_package', return_value=fake_mod), \
                mock.patch.object(mavproxy, 'reload', return_value=fake_mod):
            with self.assertRaisesRegex(RuntimeError, 'late retry failure'):
                self.state.load_module('map', quiet=True)

        self.assertIs(self.state.map, alive_map)
        self.assertEqual(self.state.map_functions, {'draw_lines': alive_draw})

    def test_failed_retry_does_not_restore_unloaded_command_owner(self):
        live_mod = mp_module.MPModule(self.state, 'live', 'live')
        self.state.modules.append((live_mod, None))
        live_mod.add_command('live', live_mod.idle_task, 'live cmd', ['ok'])
        live_mod.add_completion_function('(LIVE)', live_mod.idle_task)

        self.state.command_map['builtin'] = (lambda args: None, 'builtin')

        old_mod = mp_module.MPModule(
            self.state, 'map', 'map', public=True, multi_instance=True
        )
        old_mod.add_command('map', old_mod.idle_task, 'old map', ['zoom'])
        old_mod.add_completion_function('(OLDMAP)', old_mod.idle_task)
        self.state.multi_instance.clear()
        self.state.instance_count.clear()
        self.state.public_modules.clear()

        old_cam = mp_module.MPModule(self.state, 'camera', 'cam')
        old_cam.add_command('camera', old_cam.idle_task, 'cam', ['view'])

        class FailingRetryMap(mp_module.MPModule):
            def __init__(self, mpstate):
                super().__init__(
                    mpstate, 'map', 'map', public=True, multi_instance=True
                )
                self.add_command('map', self.idle_task, 'new map', ['center'])
                mpstate.command_map.pop('camera', None)
                mpstate.completions.pop('camera', None)
                raise RuntimeError('late map failure')

        fake_mod = types.ModuleType('MAVProxy.modules.mavproxy_map')
        fake_mod.init = lambda mpstate: FailingRetryMap(mpstate)

        with mock.patch.object(mavproxy, 'import_package', return_value=fake_mod), \
                mock.patch.object(mavproxy, 'reload', return_value=fake_mod):
            with self.assertRaisesRegex(RuntimeError, 'late map failure'):
                self.state.load_module('map', quiet=True)

        self.assertNotIn('map', self.state.command_map)
        self.assertNotIn('map', self.state.completions)
        self.assertNotIn('(OLDMAP)', self.state.completion_functions)
        self.assertNotIn('camera', self.state.command_map)
        self.assertNotIn('camera', self.state.completions)
        self.assertIn('live', self.state.command_map)
        self.assertEqual(self.state.command_map['live'][0], live_mod.idle_task)
        self.assertEqual(self.state.completions['live'], ['ok'])
        self.assertIn('(LIVE)', self.state.completion_functions)
        self.assertIn('builtin', self.state.command_map)

    def test_failed_load_preserves_swapped_module_commands(self):
        class SimpleCmdModule(mp_module.MPModule):
            def __init__(self, mpstate, name):
                super().__init__(mpstate, name, name)
                self.add_command(name, self.idle_task, name + ' cmd', [name])

        orig_mod = types.ModuleType('MAVProxy.modules.mavproxy_orig')
        orig_mod.init = lambda mpstate: SimpleCmdModule(mpstate, 'orig')
        repl_mod = types.ModuleType('MAVProxy.modules.mavproxy_repl')
        repl_mod.init = lambda mpstate: SimpleCmdModule(mpstate, 'repl')

        def swap_and_fail(mpstate):
            mpstate.modules[:] = [
                (m, pm) for (m, pm) in mpstate.modules if m.name != 'orig'
            ]
            mpstate.command_map.pop('orig', None)
            mpstate.completions.pop('orig', None)
            mpstate.load_module('repl', quiet=True)
            raise RuntimeError('swapper boom')

        swapper_mod = types.ModuleType('MAVProxy.modules.mavproxy_swapper')
        swapper_mod.init = swap_and_fail

        with mock.patch.object(
            mavproxy, 'import_package', side_effect=[orig_mod, swapper_mod, repl_mod]
        ), mock.patch.object(
            mavproxy, 'reload', side_effect=[orig_mod, swapper_mod, repl_mod]
        ):
            self.assertTrue(self.state.load_module('orig', quiet=True))
            with self.assertRaisesRegex(RuntimeError, 'swapper boom'):
                self.state.load_module('swapper', quiet=True)

        self.assertEqual(len(self.state.modules), 1)
        self.assertEqual(self.state.modules[0][0].name, 'repl')
        self.assertIn('repl', self.state.command_map)
        self.assertNotIn('orig', self.state.command_map)
        self.assertIn('repl', self.state.completions)
        self.assertNotIn('orig', self.state.completions)

    def test_nested_failed_dependency_preserves_parent_commands(self):
        class OptDepModule(mp_module.MPModule):
            def __init__(self, mpstate):
                super().__init__(mpstate, 'optdep', 'optdep')
                self.add_command('optdep', self.idle_task, 'optdep cmd', ['o'])
                mpstate.public_modules['parent'] = self
                raise ImportError('missing optional')

        class ParentModule(mp_module.MPModule):
            def __init__(self, mpstate):
                super().__init__(mpstate, 'parent', 'parent', public=True)
                self.add_command('parent', self.idle_task, 'parent cmd', ['p'])
                self.add_completion_function('(PARENT)', self.idle_task)
                self.dep_ok = mpstate.load_module('optdep', quiet=True)

        parent_mod = types.ModuleType('MAVProxy.modules.mavproxy_parent')
        parent_mod.init = lambda mpstate: ParentModule(mpstate)
        optdep_mod = types.ModuleType('MAVProxy.modules.mavproxy_optdep')
        optdep_mod.init = lambda mpstate: OptDepModule(mpstate)

        with mock.patch.object(
            mavproxy, 'import_package', side_effect=[parent_mod, optdep_mod, optdep_mod]
        ), mock.patch.object(
            mavproxy, 'reload', side_effect=[parent_mod, optdep_mod, optdep_mod]
        ), mock.patch('builtins.print'):
            self.assertTrue(self.state.load_module('parent', quiet=True))

        self.assertEqual(len(self.state.modules), 1)
        parent_inst = self.state.modules[0][0]
        self.assertFalse(parent_inst.dep_ok)
        self.assertIs(self.state.module('parent'), parent_inst)
        self.assertIn('parent', self.state.command_map)
        self.assertEqual(self.state.command_map['parent'][0], parent_inst.idle_task)
        self.assertEqual(self.state.completions['parent'], ['p'])
        self.assertIn('(PARENT)', self.state.completion_functions)
        self.assertNotIn('optdep', self.state.command_map)
        self.assertNotIn('optdep', self.state.completions)
        self.assertIsNone(getattr(self.state, '_load_module_ctx', None))

    def test_swapped_module_retains_prev_ref_until_rollback_completes(self):
        class SimpleCmdModule(mp_module.MPModule):
            def __init__(self, mpstate, name):
                super().__init__(mpstate, name, name)
                self.add_command(name, self.idle_task, name + ' cmd', [name])

        orig_ref = []

        def init_orig(mpstate):
            inst = mp_module.MPModule(mpstate, 'orig', 'orig')
            orig_ref.append(weakref.ref(inst))
            return inst

        orig_mod = types.ModuleType('MAVProxy.modules.mavproxy_orig')
        orig_mod.init = init_orig
        repl_mod = types.ModuleType('MAVProxy.modules.mavproxy_repl')
        repl_mod.init = lambda mpstate: SimpleCmdModule(mpstate, 'repl')

        alive_during_swap = []

        def swap_and_fail(mpstate):
            mpstate.modules[:] = [
                (m, pm) for (m, pm) in mpstate.modules if m.name != 'orig'
            ]
            gc.collect()
            alive_during_swap.append(orig_ref[0]() is not None)
            mpstate.load_module('repl', quiet=True)
            raise RuntimeError('swapper boom')

        swapper_mod = types.ModuleType('MAVProxy.modules.mavproxy_swapper')
        swapper_mod.init = swap_and_fail

        with mock.patch.object(
            mavproxy, 'import_package', side_effect=[orig_mod, swapper_mod, repl_mod]
        ), mock.patch.object(
            mavproxy, 'reload', side_effect=[orig_mod, swapper_mod, repl_mod]
        ):
            self.assertTrue(self.state.load_module('orig', quiet=True))
            with self.assertRaisesRegex(RuntimeError, 'swapper boom'):
                self.state.load_module('swapper', quiet=True)

        self.assertEqual(alive_during_swap, [True])
        self.assertIn('repl', self.state.command_map)
        self.assertNotIn('orig', self.state.command_map)
        gc.collect()
        self.assertIsNone(orig_ref[0]())

    def test_expired_weakref_proxy_command_does_not_abort_rollback(self):
        class _ProxyTarget:
            def __call__(self, args):
                pass

        target = _ProxyTarget()
        self.state.command_map['dead_proxy'] = (weakref.proxy(target), 'dead')
        self.state.completions['dead_proxy'] = ['x']
        self.state.command_map['live'] = (lambda args: None, 'live')
        del target
        gc.collect()

        def fail_init(mpstate):
            mpstate.command_map['badcmd'] = (lambda args: None, 'bad')
            raise RuntimeError('boom')

        bad_mod = types.ModuleType('MAVProxy.modules.mavproxy_badmod')
        bad_mod.init = fail_init

        with mock.patch.object(mavproxy, 'import_package', return_value=bad_mod), \
                mock.patch.object(mavproxy, 'reload', return_value=bad_mod):
            with self.assertRaisesRegex(RuntimeError, 'boom'):
                self.state.load_module('badmod', quiet=True)

        self.assertNotIn('badcmd', self.state.command_map)
        self.assertNotIn('dead_proxy', self.state.command_map)
        self.assertNotIn('dead_proxy', self.state.completions)
        self.assertIn('live', self.state.command_map)


class SlipMapWaitReadyTests(unittest.TestCase):
    def _import_mp_slipmap(self):
        try:
            from MAVProxy.modules.mavproxy_map import mp_slipmap
            return mp_slipmap
        except ImportError:
            from MAVProxy.modules import mavproxy_map
            fake_wx = types.ModuleType('wx')
            fake_win_layout = types.ModuleType('MAVProxy.modules.lib.win_layout')
            fake_mp_tile = types.ModuleType('MAVProxy.modules.mavproxy_map.mp_tile')
            fake_slipmap_util = types.ModuleType('MAVProxy.modules.mavproxy_map.mp_slipmap_util')
            had_attr = hasattr(mavproxy_map, 'mp_slipmap')
            old_attr = getattr(mavproxy_map, 'mp_slipmap', None)
            with mock.patch.dict(
                sys.modules,
                {
                    'wx': fake_wx,
                    'MAVProxy.modules.lib.win_layout': fake_win_layout,
                    'MAVProxy.modules.mavproxy_map.mp_tile': fake_mp_tile,
                    'MAVProxy.modules.mavproxy_map.mp_slipmap_util': fake_slipmap_util,
                },
            ):
                sys.modules.pop('MAVProxy.modules.mavproxy_map.mp_slipmap', None)
                from MAVProxy.modules.mavproxy_map import mp_slipmap
                self.addCleanup(sys.modules.pop, 'MAVProxy.modules.mavproxy_map.mp_slipmap', None)
                if had_attr:
                    self.addCleanup(setattr, mavproxy_map, 'mp_slipmap', old_attr)
                else:
                    self.addCleanup(
                        lambda: hasattr(mavproxy_map, 'mp_slipmap') and delattr(mavproxy_map, 'mp_slipmap')
                    )
                return mp_slipmap

    def test_wait_ready_returns_immediately_when_child_exits(self):
        mp_slipmap = self._import_mp_slipmap()
        slip = mp_slipmap.MPSlipMap.__new__(mp_slipmap.MPSlipMap)
        slip.app_ready = threading.Event()
        slip.child = mock.Mock()
        slip.child.is_alive.return_value = False

        with mock.patch.object(mp_slipmap.time, 'sleep') as sleep_mock:
            self.assertFalse(slip._wait_ready(timeout=5.0))
        sleep_mock.assert_not_called()

    def test_init_closes_child_when_map_not_ready(self):
        mp_slipmap = self._import_mp_slipmap()
        fake_child = mock.Mock()
        fake_child.is_alive.return_value = False
        fake_event = threading.Event()
        fake_sem = threading.Semaphore(1)

        with mock.patch.object(mp_slipmap.multiproc, 'Event', return_value=fake_event), \
                mock.patch.object(mp_slipmap.multiproc, 'Queue', return_value=mock.Mock()), \
                mock.patch.object(mp_slipmap.multiproc, 'Semaphore', return_value=fake_sem), \
                mock.patch.object(mp_slipmap.multiproc, 'Process', return_value=fake_child), \
                mock.patch.object(mp_slipmap.MPSlipMap, 'close') as close_mock:
            with self.assertRaisesRegex(Exception, 'map not ready'):
                mp_slipmap.MPSlipMap()

        fake_child.start.assert_called_once()
        close_mock.assert_called_once()

    def test_close_escalates_to_kill_when_child_ignores_terminate(self):
        mp_slipmap = self._import_mp_slipmap()
        slip = mp_slipmap.MPSlipMap.__new__(mp_slipmap.MPSlipMap)
        slip.close_window = mock.Mock()
        slip.child = mock.Mock()
        slip.child.is_alive.side_effect = [True, True]

        slip.close()

        slip.close_window.release.assert_called_once()
        slip.child.terminate.assert_called_once()
        slip.child.kill.assert_called_once()
        self.assertEqual(
            slip.child.join.mock_calls, [mock.call(3), mock.call(2), mock.call(2)]
        )


if __name__ == '__main__':
    unittest.main()
