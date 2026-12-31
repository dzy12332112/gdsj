"""Failure injection for the ROS bridge and the keyboard. No devices are opened."""
import runpy
import sys
import unittest
from unittest.mock import patch
from xml.etree import ElementTree as ET

from tests.test_full_range import CH, ROOT, NS, mock_ros, read_module, twist


def diag(up, ok=10):
    return (b'D,up=%d,ok=%d,track=5,imu=2,wd=200/0,hold=0,fault=0,ccr=0/0/0,'
            b'V=0.000/0.000/0.000,M1=0/0/0/0,M2=0/0/0/0,M3=0/0/0/0\n' % (up,ok))


class Port:
    def __init__(self):
        self.closed = False
        self.writes = []
        self.in_waiting = 0

    def write(self, data):
        self.writes.append(data)
        return len(data)

    def close(self):
        self.closed = True


class Reconnect(unittest.TestCase):
    def setUp(self):
        self.now = 1.
        self.done = False
        self.messages, self.logs = [], []
        modules = mock_ros()
        modules['tf'].TransformBroadcaster = lambda: NS(sendTransform=lambda *a: None)
        modules['rospy'] = NS(get_param=lambda name, default: 'test-port',
            logwarn_throttle=lambda t,msg: self.logs.append((t,msg)), loginfo=lambda *a: None,
            Publisher=lambda *a,**kw: NS(publish=self.messages.append),
            Subscriber=lambda *a,**kw: NS(get_num_connections=lambda: 0),
            Service=lambda *a: None, is_shutdown=lambda: self.done)
        with patch.dict(sys.modules, modules):
            self.mod = read_module('chassis_node')
        self.mod.clock = lambda: self.now
        self.b = self.mod.Bridge()
        self.port = self.b.port = Port()
        self.move = twist()
        self.move.linear.x = .5

    def sample(self, data):
        self.now += .05
        self.b.odom_time = self.now
        self.b.control_ready = True
        self.b.feedback(data)

    def test_duplicate_diagnostics_do_not_renew_timestamp(self):
        self.sample(diag(10))
        received = self.b.diag_rx
        self.assertEqual(received, self.now)
        self.sample(diag(10))
        self.assertEqual(self.b.diag_rx, received)
        self.assertEqual(len(self.messages), 1)
        self.sample(diag(60))
        self.assertEqual(self.b.diag_rx, self.now)
        self.assertEqual(len(self.messages), 2)


    def test_pins_only_configured_path(self):
        with patch.object(self.mod.glob,'glob',return_value=['laser','base']), \
                patch.object(self.mod.os.path,'realpath',side_effect=lambda n:
                             '/dev/ttyUSB0' if n=='base' else '/dev/ttyACM0'):
            self.assertEqual(self.mod.stable_port('/dev/ttyUSB0'),'base')
            for path in ('/dev/ttyUSB1','/dev/ttyTHS1','/dev/serial/by-id/robot'):
                self.assertEqual(self.mod.stable_port(path),path)
        node = ET.parse(str(CH/'launch/robot.launch')).find(".//node[@name='chassis']")
        self.assertEqual(node.get('respawn'),'true')
        self.assertNotEqual(node.get('required'),'true')
        self.assertGreaterEqual(float(node.get('respawn_delay')),1.)

    def test_mapping_repeat_has_one_bounded_extension(self):
        self.check_repeat('1')

    def test_normal_tty_repeat_has_one_bounded_extension(self):
        self.check_repeat('0')

    def check_repeat(self, mapping):
        modules = mock_ros()
        subs, commands, waits = {}, [], []
        modules['signal'] = NS(SIGHUP=1,SIGINT=2,SIG_IGN=1,signal=lambda *a: None)
        # Tap, held W with one late repeat, space, release and late polling.
        seq = iter([('w',30),('',100),('w',30),('w',40),('w',40),('',100),
                    ('w',50),('',100),(' ',10),('w',30),('w',30),('w',30),('',100),
                    ('',80),('w',30),('w',30),('w',30),('',135),('x',10)])
        def getch():
            key,ms = next(seq)
            self.now += ms/1000.
            subs['/chassis/diag'](NS(data='D,track=5,fault=0,imu=2,wd=200/0'))
            return ord(key) if key else -1
        def wrapper(run):
            run.__globals__['clock'] = lambda: self.now
            run.__globals__['feedback'].connection = (self.now,False,0)
            run(NS(getch=getch,addstr=lambda *a: None,getmaxyx=lambda: (16,80),
                   timeout=waits.append))
        modules['curses'] = NS(wrapper=wrapper,flushinp=lambda: None)
        modules['rospy'] = NS(init_node=lambda *a,**kw: None,is_shutdown=lambda: False,
            signal_shutdown=lambda s: None, Subscriber=lambda t,k,fn,**kw: subs.update({t:fn}),
            Publisher=lambda *a,**kw: NS(publish=lambda m: commands.append(m.linear.x)))
        with patch.dict(sys.modules,modules),patch('time.sleep'),patch('os.isatty',return_value=True), \
                patch.dict('os.environ',OMNI_MAPPING_KEYS=mapping,OMNI_MAPPING_X11='0',OMNI_MAPPING_RVIZ_PID='0'):
            runpy.run_path(str(ROOT/'src/omni_keyboard/scripts/keys.py'))
        self.assertEqual(commands,[.5,0]+[.5]*6+[0]+[.5]*4+[0]+[.5]*3+[0,0])
        self.assertEqual(len([w for w in waits if 79<=w<=80]),3)
