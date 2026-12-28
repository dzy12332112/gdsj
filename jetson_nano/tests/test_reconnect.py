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

    def ready(self):
        self.sample(diag(50, 9))
        for up in [100, 150, 200]:
            self.sample(diag(up))
        self.assertFalse(self.b.syncing)
        self.b.command(twist())

    def test_probe_and_stop_confirmation(self):
        b = self.b
        self.sample(diag(50).replace(b'200/0',b'200/1'))
        self.assertEqual(self.port.writes, [self.mod.ZERO])
        for up in [100, 150, 200]:
            self.sample(diag(up))
        self.assertTrue(b.syncing, 'no zero received by MCU')
        for bad in [b'M2=0/15',b'M2=0/nan',b'M2=0']:
            self.sample(diag(b.last_up+50,11).replace(b'M2=0/0/0/0',bad))
            self.assertEqual(b.idle_frames,0)
        for old, new in [(b'fault=0',b'fault=5'), (b'V=0.',b'V=1.'), (b'ccr=0',b'ccr=1')]:
            self.sample(diag(b.last_up+50,11).replace(old,new))
            self.assertEqual(b.idle_frames,0)
        for up in [550,550,550,600]:
            self.sample(diag(up,11))
        self.assertEqual(b.idle_frames,2)
        self.assertIn('bridge=sync',self.messages[-1])
        b.command(twist())
        self.sample(diag(650,11))
        self.assertNotIn('bridge=sync',self.messages[-1])
        b.command(self.move)
        self.assertEqual(self.port.writes,[self.mod.ZERO]*2)
        b.command(twist())
        b.command(self.move)
        self.assertIn(b'-0.50000',self.port.writes[-1])
        self.sample(diag(20,0))
        self.assertTrue(b.syncing)
        self.assertIsNone(b.last_motion)
        self.assertEqual(self.port.writes[-1],self.mod.ZERO)

    def test_sync_reports_blocker_without_clearing_fault(self):
        self.b.feedback(diag(50))
        self.assertIn('sync_reason=waiting for odom', self.messages[-1])
        self.sample(diag(100))
        self.assertIn('sync_reason=waiting for zero ack', self.messages[-1])
        for up in range(150, 850, 50):
            self.sample(diag(up,11).replace(b'fault=0',b'fault=6'))
        self.assertIn('sync_reason=fault=6', self.messages[-1])
        self.assertIn('fault=6', self.logs[-1][1])
        self.sample(diag(850,11).replace(b'M2=0/0',b'M2=0/15'))
        self.assertIn('sync_reason=waiting for standstill', self.messages[-1])
        self.assertEqual(self.port.writes, [self.mod.ZERO])
        self.assertTrue(self.b.syncing)

    def test_no_zero_echo_retries(self):
        self.ready()
        self.b.command(self.move)
        self.sample(diag(250).replace(b'200/0',b'200/1'))
        self.assertTrue(self.b.syncing)
        self.assertEqual(self.port.writes[-1], self.mod.ZERO)
        with self.assertRaisesRegex(IOError,'no response'):
            for up in range(300,1550,50):
                self.sample(diag(up))

    def test_silent_or_frozen_feedback(self):
        for block in (b'', b'broken\n', diag(10), b'X'*1000):
            self.b.reset_link()
            def read(n):
                self.now += .05
                return block
            self.port.read = read
            with self.assertRaisesRegex(IOError,'feedback'):
                self.b.read_port(self.port)

    def test_writer_failure_latches_until_reader_closes(self):
        self.ready()
        def failed(data):
            raise OSError(5,'USB disconnected')
        self.port.write = failed
        self.b.command(self.move)
        self.assertIsNotNone(self.b.write_error)
        self.assertIsNone(self.b.last_motion)
        self.assertFalse(self.port.closed)
        with self.assertRaisesRegex(OSError, 'USB disconnected'):
            self.b.read_port(self.port)
        self.assertFalse(self.b.recover(None).success)

    def test_timeout_short_write(self):
        self.ready()
        self.b.command(self.move)
        self.now += .2
        self.port.write = lambda data: 1
        self.b.expire_motion()
        self.assertTrue(self.b.syncing)
        self.assertIsNotNone(self.b.write_error)
        self.assertIsNone(self.b.last_motion)

    def test_run_reopens_and_shutdown_has_no_secondary_exception(self):
        b, first, second = self.b, self.port, Port()
        b.reset_link()
        b.x, b.y, b.yaw = 1., 2., 3.
        attempts = []
        def connect(path, *args, **kwargs):
            self.assertEqual(path,'test-port')
            self.assertIsNone(b.port)
            b.command(self.move)
            attempts.append(path)
            if len(attempts) == 1:
                return first
            if len(attempts) < 5:
                raise IOError('port not found')
            return second
        def fail(n):
            self.ready()
            b.last = 23
            b.command(self.move)
            raise OSError(5,'lost port')
        def finish(n):
            self.assertTrue(first.closed)
            self.assertIsNone(b.last)
            self.assertIsNone(b.last_status)
            self.assertIsNone(b.last_motion)
            self.assertEqual((b.x,b.y,b.yaw),(1.,2.,3.))
            b.command(self.move)
            self.assertEqual(second.writes, [])
            self.ready()
            self.done = True
            second.write = lambda data: fail_io()
            return b''
        def fail_io():
            raise OSError(5,'device gone during shutdown')
        first.read, second.read, second.close = fail, finish, fail_io
        self.mod.serial.Serial = connect
        with patch('time.sleep') as sleep:
            b.run()
        self.assertEqual([c.args[0] for c in sleep.call_args_list], [.5,1.,2.,2.])
        self.assertEqual(len(attempts), 5)
        self.assertIsNone(b.port)
        self.assertTrue(all(t >= 10 for t,msg in self.logs))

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

    def test_keyboard_needs_space_after_connection_is_back(self):
        modules = mock_ros()
        events, commands, subs = [], [], {}
        keys = iter([('w','ok'), ('w',None), (' ','sync'), ('w','ok'),
                     ('w','ok'), (' ','ok'), ('w','ok'), ('x','ok')])
        def getch():
            key,state = next(keys)
            self.now += .35 if state is None else .06
            if state:
                subs['/chassis/diag'](NS(data='D,track=5,fault=0,imu=2,bridge='+state))
            return ord(key)
        def wrapper(run):
            run.__globals__['clock'] = lambda: self.now
            run.__globals__['feedback'].connection = (self.now,False,0)
            run(NS(getch=getch, addstr=lambda *a: events.append(a[-1]),
                   getmaxyx=lambda: (16,80), timeout=lambda n: None))
        modules['curses'] = NS(wrapper=wrapper, flushinp=lambda: None)
        modules['rospy'] = NS(init_node=lambda *a,**kw: None,is_shutdown=lambda: False,
            signal_shutdown=lambda s: None, Subscriber=lambda t,k,fn,**kw: subs.update({t:fn}),
            Publisher=lambda *a,**kw: NS(publish=lambda m: commands.append(m.linear.x)))
        with patch.dict(sys.modules,modules),patch('time.sleep'):
            runpy.run_path(str(ROOT/'src/omni_keyboard/scripts/keys.py'))
        self.assertEqual(commands,[.5,0,0,0,0,0,.5,0])
        self.assertTrue(any('offline' in s for s in events))
        self.assertTrue(any('Reconnected' in s for s in events))
