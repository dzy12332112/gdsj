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
        self.assertEqual(m.identify(['python',os.path.join(root,'ros','omni_keyboard',
                                                          'scripts','keys.py')],root),'keyboard')
        self.assertIsNone(m.identify(['python','/other/keys.py'],root))
        term = ['xterm','-T','ROS-Mapping-Keys','-e','bash','./mapping_key.sh']
        self.assertEqual(m.identify(term,root),'terminal')
        term[2] = 'Notes'
        self.assertIsNone(m.identify(term,root))
        self.assertEqual(m.identify(['rviz','-d',os.path.join(root,'robot.rviz')],root),'rviz')

    def test_pid_reuse(self):
        with patch.object(m,'read_process',return_value=('mapping','new',1)), \
             patch.object(m.os,'kill') as kill:
            m.stop({9:('mapping','old',1)},signal.SIGINT,1)
            kill.assert_not_called()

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
