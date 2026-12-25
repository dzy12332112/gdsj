"""No ROS, serial ports, processes or signals needed."""
import os
import unittest
from unittest.mock import Mock, patch

import nav_handoff as nav


class NavigationHandoff(unittest.TestCase):
    def setUp(self):
        self.pubs = {'/map': ['/slam_gmapping'], '/scan': ['/lslidar_driver_node'],
                     '/chassis/diag': ['/chassis']}
        self.master = Mock()
        self.master.getSystemState.side_effect = lambda: (list(self.pubs.items()), [], [])
        self.launch = ('mapping', '12345', 1)
        self.key = ('keyboard', '67890', 2)
        self.processes = {'/slam_gmapping': (10, (None, '1', 7)),
                          '/lslidar_driver_node': (11, (None, '2', 7)),
                          '/chassis': (12, (None, '3', 7)),
                          '/omni_keyboard': (13, self.key)}
        self.stub(nav, 'local_process', side_effect=lambda _, n: self.processes[n])
        self.read = self.stub(nav.session, 'read_process', return_value=self.launch)
        self.sid = self.stub(os, 'getsid', create=True, return_value=7)
        self.stdin = self.stub(os, 'readlink', return_value='/dev/null')
        self.events = []
        self.stop = self.stub(nav.session, 'stop', side_effect=lambda g, *a: self.events.extend(g))
        self.confirm = self.stub(nav.session, 'confirm_stop', side_effect=lambda: self.events.append('idle'))
        self.save = self.stub(nav.subprocess, 'check_call',
                              side_effect=lambda *a, **k: self.events.append('save'))
        self.choose = self.stub(nav, 'check_map', return_value='room.yaml')
        environment = patch.dict(os.environ, MAP='', OMNI_MAPPING_SNAPSHOT='old-grid')
        environment.start()
        self.addCleanup(environment.stop)

    def stub(self, obj, name, **kwargs):
        p = patch.object(obj, name, **kwargs)
        self.addCleanup(p.stop)
        return p.start()

    def test_check_is_read_only(self):
        nav.handoff(self.master, '--check')
        self.assertEqual(self.events, [])
        self.choose.assert_not_called()

    def test_background_mapping(self):
        nav.handoff(self.master, '--auto')
        self.assertEqual(self.events, ['idle', 'save', 7])
        args, kwargs = self.save.call_args
        self.assertEqual(args[0], ['bash', 'map.sh', '--save'])
        self.assertNotIn('OMNI_MAPPING_SNAPSHOT', kwargs['env'])
        self.assertEqual(self.stop.call_args[0][0], {7: self.launch})

    def test_active_keyboard_requires_explicit_switch(self):
        self.pubs['/cmd_vel'] = ['/omni_keyboard']
        with self.assertRaises(SystemExit):
            nav.handoff(self.master, '--auto')
        self.assertEqual(self.events, [])
        self.save.side_effect = lambda *a, **k: self.pubs.pop('/cmd_vel')
        nav.handoff(self.master, '--from-map')
        self.assertEqual(self.events, [13, 'idle', 7])

    def test_conflicting_publishers_and_navigation(self):
        for topic, nodes in (('/cmd_vel', ['/other']), ('/map', ['/slam_gmapping', '/other']),
                             ('/rosout', ['/amcl']), ('/scan', [])):
            with patch.dict(self.pubs, {topic: nodes}), self.assertRaises(SystemExit):
                nav.handoff(self.master, '--from-map')
        self.assertEqual(self.events, [])

    def test_foreground_or_unrelated_launchers(self):
        self.stdin.return_value = '/dev/pts/0'
        with self.assertRaises(SystemExit):
            nav.handoff(self.master, '--auto')
        self.read.return_value = None
        with self.assertRaises(SystemExit):
            nav.handoff(self.master, '--from-map')
        self.read.return_value = self.launch
        self.processes['/chassis'] = (18, (None, '4', 19))
        with self.assertRaises(SystemExit):
            nav.handoff(self.master, '--from-map')
        self.assertEqual(self.events, [])

    def test_failures_leave_mapping_running(self):
        os.environ['MAP'] = 'missing.yaml'
        self.choose.side_effect = ValueError
        with self.assertRaises(ValueError):
            nav.handoff(self.master, '--auto')
        self.assertEqual(self.events, [])
        os.environ['MAP'] = ''
        self.confirm.side_effect = SystemExit
        with self.assertRaises(SystemExit):
            nav.handoff(self.master, '--auto')
        self.save.assert_not_called()
        self.confirm.side_effect = None
        self.save.side_effect = nav.subprocess.CalledProcessError(1, 'map.sh')
        with self.assertRaisesRegex(SystemExit, '未结束建图'):
            nav.handoff(self.master, '--auto')
        self.save.side_effect = None
        with self.assertRaises(ValueError):
            nav.handoff(self.master, '--auto')
        self.stop.assert_not_called()

    def test_recheck_after_save(self):
        self.read.side_effect = [self.launch, ('mapping', 'new', 1)]
        with self.assertRaises(SystemExit):
            nav.handoff(self.master, '--auto')
        self.read.side_effect = None
        self.save.side_effect = lambda *a, **k: self.pubs.update({'/cmd_vel': ['/omni_keyboard']})
        with self.assertRaises(SystemExit):
            nav.handoff(self.master, '--auto')
        self.stop.assert_not_called()
