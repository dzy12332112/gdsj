"""Offline tests only. No real signals or ROS connections."""
import os
import signal
import unittest
from unittest.mock import patch

import mapping_replace as m


class MappingReplace(unittest.TestCase):
    def test_only_project_processes(self):
        root = m.ROOT
        launch = ['/usr/bin/python', '/opt/ros/melodic/bin/roslaunch',
                  'omni_chassis', 'robot.launch', 'mode:=mapping']
        self.assertEqual(m.identify(launch, root), 'mapping')
        self.assertIsNone(m.identify(launch, os.path.dirname(root)))
        self.assertIsNone(m.identify(['roslaunch','other','robot.launch'], root))
        self.assertEqual(m.identify(['python',os.path.join(root,'src','omni_keyboard',
                                                          'scripts','keys.py')],root),'keyboard')
        self.assertIsNone(m.identify(['python','/other/keys.py'],root))
        relay = os.path.join(m.WORKSPACE, 'devel', 'lib', 'omni_keyboard', 'keys.py')
        self.assertEqual(m.identify(['python',relay],root),'keyboard')
        term = ['xterm','-T','ROS-Mapping-Keys','-e','bash','./mapping_key.sh']
        self.assertEqual(m.identify(term,root),'terminal')
        term[2] = 'Notes'
        self.assertIsNone(m.identify(term,root))
        self.assertEqual(m.identify(['rviz','-d',os.path.join(root,'src','omni_navigation','rviz','robot.rviz')],root),'rviz')

    def test_pid_reuse(self):
        with patch.object(m,'read_process',return_value=('mapping','new',1)), \
             patch.object(m.os,'kill') as kill:
            m.stop({9:('mapping','old',1)},signal.SIGINT,1)
            kill.assert_not_called()

    def test_close_owned_rviz_only(self):
        for info in (None, ('rviz','later',1), ('mapping','321',1), ('rviz','321',1)):
            with patch.dict(os.environ, OMNI_MAPPING_RVIZ_PID='72', OMNI_MAPPING_RVIZ_START='321'), \
                    patch.object(m,'read_process',side_effect=[info,None]), \
                    patch.object(m.os,'kill') as kill:
                m.close_rviz()
                if info == ('rviz','321',1):
                    kill.assert_called_once_with(72,signal.SIGINT)
                else:
                    kill.assert_not_called()

    def test_manual_session_has_no_window_to_close(self):
        with patch.dict(os.environ, clear=True), patch.object(m,'stop') as stop:
            m.close_session()
            stop.assert_not_called()

    def test_session_stops_its_own_launcher_after_the_view(self):
        env = dict(OMNI_MAPPING_LAUNCH_PID='80', OMNI_MAPPING_LAUNCH_START='450',
                   OMNI_MAPPING_RVIZ_PID='81', OMNI_MAPPING_RVIZ_START='456')
        with patch.dict(os.environ, env, clear=True), patch.object(m,'stop') as stop:
            m.close_session()
            self.assertEqual([c[0][:2] for c in stop.call_args_list], [
                ({81: ('rviz','456')}, signal.SIGINT),
                ({80: ('mapping','450')}, signal.SIGINT)])

    def test_headless_exit_never_signals_a_reused_or_unrelated_launcher(self):
        for info in (None, ('mapping','451',1), ('nav','450',1), ('mapping','450',1)):
            with patch.dict(os.environ, OMNI_MAPPING_LAUNCH_PID='80',
                            OMNI_MAPPING_LAUNCH_START='450', clear=True), \
                    patch.object(m,'read_process',side_effect=[info,None]), \
                    patch.object(m.os,'kill') as kill:
                m.close_session()
                if info == ('mapping','450',1):
                    kill.assert_called_once_with(80,signal.SIGINT)
                else:
                    kill.assert_not_called()

    def test_stalled_window_termination_rechecks_original_identity(self):
        with patch.dict(os.environ, OMNI_MAPPING_RVIZ_PID='72', OMNI_MAPPING_RVIZ_START='321'), \
                patch.object(m,'stop',side_effect=[SystemExit(),None]) as stop:
            m.close_rviz()
            self.assertEqual([c[0][:2] for c in stop.call_args_list], [
                ({72: ('rviz','321')}, signal.SIGINT),
                ({72: ('rviz','321')}, signal.SIGTERM)])

    def test_launcher_reparented_after_keyboard_exit(self):
        with patch.object(m,'read_process',side_effect=[('mapping','same',1),None]), \
             patch.object(m.os,'kill') as kill:
            m.stop({9:('mapping','same',42)},signal.SIGINT,1)
            kill.assert_called_once_with(9,signal.SIGINT)

    def test_handoff_order(self):
        events = []
        procs = {1:('mapping','1',0),2:('keyboard','2',0),3:('rviz','3',0),
                 4:('planner','4',999)}
        with patch.object(m.os,'listdir',return_value=list(map(str,procs))), \
             patch.object(m,'read_process',side_effect=procs.get), \
             patch.object(m,'stop',side_effect=lambda g,*a: events.extend(g)), \
             patch.object(m,'confirm_stop',side_effect=lambda: events.append('idle')), \
             patch.object(m.subprocess,'check_call',side_effect=lambda *a,**kw: events.append('save')):
            m.replace()
        self.assertEqual(events,[2,'idle','save',3,1])
