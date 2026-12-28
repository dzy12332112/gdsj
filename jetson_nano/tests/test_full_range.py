"""Offline ROS, CLI and calibration checks. Fakes never open devices."""
import importlib.util
from pathlib import Path
import runpy
import sys
import threading
import types
import tempfile
import unittest
from unittest.mock import patch
from xml.etree import ElementTree as ET
import os
import io
import json
import contextlib
import math
import cal3
from tests.test_cal3 import Port

ROOT = Path(__file__).resolve().parents[1]
CH = ROOT / 'src/omni_chassis'
NAV = ROOT / 'src/omni_navigation'
NS = types.SimpleNamespace


def read_module(name):
    spec = importlib.util.spec_from_file_location(name, str((CH if name == 'chassis_node' else NAV) / 'scripts' / (name+'.py')))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def twist():
    return NS(linear=NS(x=0., y=0.), angular=NS(z=0.))


def mock_ros():
    return {'rospy': NS(logwarn_throttle=lambda *a: None),
            'std_srvs.srv': NS(Trigger=object, TriggerResponse=lambda ok, msg: NS(success=ok, message=msg)),
            'tf': NS(), 'serial': NS(SerialException=IOError),
            'nav_msgs.msg': NS(Odometry=object),
            'geometry_msgs.msg': NS(Twist=twist), 'std_msgs.msg': NS(String=object)}


def connected_bridge(bridge):
    raw = bridge.Bridge.__new__(bridge.Bridge)
    raw.reset_link()
    raw.syncing = raw.needs_zero = False
    raw.lock = threading.Lock()
    raw.recovering = False
    raw.diag = NS(publish=lambda line: None)
    frames = []
    def write(data):
        frames.append(data)
        return len(data)
    raw.port = NS(is_open=True, write=write)
    return raw, frames


class FullRange(unittest.TestCase):
    def test_ros_velocity(self):
        with patch.dict(sys.modules, mock_ros()):
            bridge = read_module('chassis_node')
            raw, frames = connected_bridge(bridge)
            m = twist()
            m.linear.x, m.linear.y, m.angular.z = 1.2, -.8, 5.
            raw.command(m)
            self.assertEqual(frames, [])
            raw.control_ready = True
            raw.odom_time = bridge.clock()
            raw.feedback(b'D,up=50,imu=3,fault=0,wd=450/0\n')
            raw.command(m)
            self.assertEqual(frames[-1], b'V,0,0,0\n')
            raw.feedback(b'D,up=100,imu=3,fault=0,wd=200/0,hold=0,track=5\n')
            raw.command(m)
            self.assertEqual(frames[-1], b'V,-1.20000,0.80000,-5.00000\n')
            for attr in ('odom_time','diag_time'):
                setattr(raw,attr,bridge.clock()-.3)
                raw.command(m)
                self.assertEqual(frames[-1], b'V,0,0,0\n')
                setattr(raw,attr,bridge.clock())
            for diag in (b'imu=2,fault=5,wd=450/0', b'imu=1,fault=0,wd=450/0',
                         b'imu=2,fault=0,wd=450/1', b'incomplete'):
                raw.feedback(b'D,up=%d,' % (raw.last_up+50)+diag+b'\n')
                raw.command(m)
                self.assertEqual(frames[-1], b'V,0,0,0\n')
            raw.feedback(b'D,up=350,imu=0,fault=0,wd=200/0,hold=0,track=5\n')
            raw.command(m)
            self.assertEqual(frames[-1], b'V,0,0,0\n')
            raw.command(twist())
            m.angular.z = -125.
            raw.command(m)
            self.assertTrue(frames[-1].endswith(b',125.00000\n'))
            raw.last_motion -= .17
            raw.expire_motion()
            self.assertEqual(frames[-1], b'V,0,0,0\n')
            raw.command(m)
            self.assertEqual(frames[-1], b'V,0,0,0\n')
            raw.command(twist())
            raw.command(m)
            self.assertTrue(frames[-1].endswith(b',125.00000\n'))
            for invalid in (float('nan'), float('inf'), 1e12):
                m.linear.y = invalid
                raw.command(m)
                self.assertEqual(frames[-1], b'V,0,0,0\n')
            self.assertTrue(bridge.velocity_frame((12345.,0.,0.)).startswith(b'V,12345.0000,'))

    def test_navigation_rejects_spike_before_integration(self):
        modules = mock_ros()
        modules['rospy'].Time = NS(now=lambda: 1.)
        with patch.dict(sys.modules, modules):
            bridge = read_module('chassis_node')
            raw, frames = connected_bridge(bridge)
            raw.nav_odom_guard = True
            raw.x, raw.y, raw.yaw = 1., 2., .5
            raw.odom_time = .75
            raw.last = type('Stamp', (), {'__rsub__': lambda self, now: NS(to_sec=lambda:.05)})()
            diags = []
            raw.diag = NS(publish=diags.append)
            raw.feedback(b'O,0.30,6.62,0.01\n')
            self.assertEqual((raw.x, raw.y, raw.yaw), (1., 2., .5))
            self.assertEqual(raw.odom_time, .75)
            self.assertEqual(raw.last, 1.)
            self.assertTrue(raw.needs_zero)
            self.assertEqual(frames, [bridge.ZERO])
            raw.feedback(b'D,up=1,imu=2,fault=0,track=5,wd=200/0,hold=0\n')
            self.assertIn('odom_rejected=1', diags[-1])

    def test_ros_axes_odometry_and_tf(self):
        modules = mock_ros()
        modules['nav_msgs.msg'].Odometry = lambda: NS(
            header=NS(), pose=NS(pose=NS(position=NS(),orientation=NS())),
            twist=NS(twist=twist()))
        modules['rospy'].Time = NS(now=lambda: 1.0)
        with patch.dict(sys.modules, modules):
            bridge = read_module('chassis_node')
            raw, _ = connected_bridge(bridge)
            messages, transforms = [], []
            raw.pub = NS(publish=messages.append)
            raw.tf = NS(sendTransform=lambda *args: transforms.append(args))
            class Stamp:
                def __rsub__(self, now):
                    return NS(to_sec=lambda: .1)
            for imu in (2, 3):
                raw.feedback(('D,up=%s,imu=%s,fault=0,wd=450/0,hold=1\n' % (imu,imu)).encode())
                for x,y,w in [(.25,0,0),(-.25,0,0),(0,.25,0),(0,-.25,0),
                              (0,0,.8),(0,0,-.8),(.15,-.12,-.65)]:
                    raw.x = raw.y = raw.yaw = 0.
                    raw.last = Stamp()
                    raw.feedback(('O,%f,%f,%f\n' % (x,y,w)).encode())
                    msg, tf = messages[-1], transforms[-1]
                    v, p = msg.twist.twist, msg.pose.pose
                    self.assertEqual((v.linear.x,v.linear.y,v.angular.z),(-x,-y,-w))
                    mid = -.05*w
                    self.assertAlmostEqual(p.position.x,.1*(-x*math.cos(mid)+y*math.sin(mid)))
                    self.assertAlmostEqual(p.position.y,.1*(-x*math.sin(mid)-y*math.cos(mid)))
                    self.assertAlmostEqual(p.orientation.z,math.sin(mid))
                    self.assertEqual(tf[0],(p.position.x,p.position.y,0))
                    self.assertEqual(tf[1],(0,0,p.orientation.z,p.orientation.w))
                    self.assertEqual(tf[3:],('base_link','odom'))
            self.assertEqual(len(messages),14)

            # For W, the observed forward wheel motion is negative in O.
            # Its displacement must be positive along the current TF arrow,
            # independent of the robot's heading in the room.
            for heading in (0, math.pi/2, math.pi, -1.3):
                for sign in (1, -1):
                    raw.x, raw.y, raw.yaw = 0., 0., heading
                    raw.last = Stamp()
                    raw.feedback(('O,%.4f,0,0\n' % (-.5*sign)).encode())
                    x,y,_ = transforms[-1][0]
                    self.assertAlmostEqual(x*math.cos(heading)+y*math.sin(heading),.05*sign)
                    self.assertAlmostEqual(-x*math.sin(heading)+y*math.cos(heading),0.)

    def test_manual_recovery(self):
        with patch.dict(sys.modules, mock_ros()):
            bridge = read_module('chassis_node')
            raw, frames = connected_bridge(bridge)
            raw.control_ready = True
            raw.sub = NS(get_num_connections=lambda: 0)
            raw.recovery_done = threading.Event()
            raw.odom_time = bridge.clock()
            status = b'D,imu=2,fault=5,wd=200/0,hold=0,track=5,ccr=0/0/0,V=0.000/0.000/0.000,ack=1\n'
            def report(line):
                raw.feedback(line.replace(b'D,', b'D,up=%d,' % ((raw.last_up or 0)+50)))
            for bad in (b'D,fault=5\n', status.replace(b'ack=1',b'ack=0'),
                        status.replace(b'ccr=0',b'ccr=1'), status.replace(b'fault=5',b'fault=0')):
                report(bad)
                self.assertFalse(raw.recover(None).success)
            report(status)
            raw.sub.get_num_connections = lambda: 1
            self.assertFalse(raw.recover(None).success)
            raw.sub.get_num_connections = lambda: 0
            raw.odom_time -= 1
            self.assertFalse(raw.recover(None).success)
            self.assertEqual(frames, [])
            raw.odom_time = bridge.clock()
            wait = raw.recovery_done.wait
            def reply(timeout):
                report(status.replace(b'fault=5',b'fault=0'))
                m = twist()
                m.linear.x = .2
                raw.command(m)
                return wait(0)
            raw.recovery_done.wait = reply
            self.assertTrue(raw.recover(None).success)
            self.assertEqual(frames, [b'V,0,0,0\nACK,05\n', b'V,0,0,0\n'])
            self.assertFalse(raw.recovering)
            report(status)
            raw.recovery_done.wait = lambda timeout: False
            self.assertFalse(raw.recover(None).success)
            self.assertFalse(raw.recovering)

    def test_keyboard(self):
        hits = iter('wq ' + '+'*14 + 'wsadZc' + ']'*16 + 'qe[ qx')
        frames = []
        window = NS(getch=lambda: ord(next(hits)), addstr=lambda *a: None,
                    getmaxyx=lambda: (16,66), timeout=lambda t: None)
        modules = mock_ros()
        modules['curses'] = NS(wrapper=lambda fn: fn(window))
        modules['rospy'] = NS(init_node=lambda *a,**kw: None, is_shutdown=lambda: False,
            signal_shutdown=lambda s: None,
            Subscriber=lambda *a,**kw: None,
            Publisher=lambda *a,**kw: NS(publish=lambda m: frames.append((m.linear.x,m.linear.y,m.angular.z))))
        with patch.dict(sys.modules,modules),patch('time.sleep'):
            ns = runpy.run_path(str(ROOT/'src/omni_keyboard/scripts/keys.py'))
        self.assertEqual(frames[:3],[(.50,0,0),(0,0,-1.6),(0,0,0)])
        self.assertEqual(frames[17:21],[(1.2,0,0),(-1.2,0,0),(0,1.2,0),(0,-1.2,0)])
        d = .707*1.2
        self.assertEqual(frames[21:23],[(d,d,0),(d,-d,0)])
        self.assertEqual(frames[-6:],[(0,0,-3.2),(0,0,3.2),(0,0,0),(0,0,0),(0,0,-3.1),(0,0,0)])
        with patch.dict(sys.modules, mock_ros()):
            bridge = read_module('chassis_node')
            self.assertEqual(bridge.velocity_frame(bridge.chassis_axes(*frames[0])),
                             b'V,-0.50000,0.00000,0.00000\n')
            self.assertEqual([bridge.chassis_axes(*v) for v in frames[17:23]+frames[-6:-4]],
                             [(-1.2,0,0),(1.2,0,0),(0,-1.2,0),(0,1.2,0),
                              (-d,-d,0),(-d,d,0),(0,0,3.2),(0,0,-3.2)])
        feedback = ns['feedback']
        with tempfile.TemporaryDirectory() as folder, patch.dict(os.environ, OMNI_LOG_DIR=folder):
            feedback.key = 'w'
            for i in range(105):
                feedback.update(NS(data='D,up=%d,fault=0,M2=-16/1/17%%/2' % i))
            self.assertIn('-16/1/17%', feedback.status)
            for _ in range(3):
                feedback.update(NS(data='D,fault=5,M2=0/0/0%/0'))
            self.assertIn('fault=5 M2 low RPM',feedback.status)
            log, = Path(folder).glob('teleop_*.log')
            lines = log.read_text().splitlines()
            self.assertEqual(len(lines),100)
            self.assertIn('key=w D,up=104',lines[-2])
            self.assertIn('fault=5',lines[-1])
            drive, = Path(folder).glob('drive_*.jsonl')
            self.assertIn('fault=0',json.loads(drive.read_text().splitlines()[0])['diag'])

    def test_mapping_keys_enter_immediately_and_stop_on_exit(self):
        for ending in ('interrupt', 'ctrl_c', 'window', 'hangup', 'legacy'):
            events = []
            def read():
                if len(events) == 1:
                    return ord('w')
                if ending == 'interrupt':
                    raise KeyboardInterrupt
                return {'ctrl_c': 3, 'window': ord('w'), 'hangup': -1, 'legacy': ord('x')}[ending]
            def probe(pid, sig):
                self.assertEqual((pid, sig), (123, 0))
                if ending == 'window' and len(events) > 1:
                    raise OSError('view closed')
            win = NS(getch=read, addstr=lambda *a: None, getmaxyx=lambda: (16,66),
                     timeout=lambda t: None)
            modules = mock_ros()
            modules['signal'] = NS(SIGHUP=1, SIGINT=2, SIG_IGN=1, signal=lambda *a: None)
            modules['curses'] = NS(wrapper=lambda fn: fn(win), flushinp=lambda: events.append('flush'))
            modules['rospy'] = NS(init_node=lambda *a,**kw: None, is_shutdown=lambda: False,
                signal_shutdown=lambda s: events.append('exit'), Subscriber=lambda *a,**kw: None,
                Publisher=lambda *a,**kw: NS(publish=lambda msg: events.append(msg.linear.x)))
            with patch.dict(sys.modules, modules), patch('time.sleep'), patch('os.kill', probe), \
                    patch('os.isatty', lambda fd: ending != 'hangup' or len(events) <= 1), \
                    patch.dict(os.environ, OMNI_MAPPING_KEYS='1', OMNI_MAPPING_RVIZ_PID='123'):
                runpy.run_path(str(ROOT/'src/omni_keyboard/scripts/keys.py'))
            self.assertEqual(events, ['flush', .5, 0., 'exit'], ending)

    def test_board_tracking(self):
        modules = mock_ros()
        frames = []
        def subscribe(topic, msg_type, callback, **kw):
            if topic == '/chassis/diag':
                callback(NS(data='D,track=5,imu=2,fault=0'))
            elif topic == '/odom':
                pose = NS(orientation=NS(z=0.,w=1.), position=NS(x=1.,y=0.))
                callback(NS(header=NS(stamp=NS(to_sec=lambda: 12.)),
                            pose=NS(pose=pose),twist=NS(twist=NS(angular=NS(z=.4)))))
        hits = iter('wasd qex')
        window = NS(getch=lambda: ord(next(hits)), addstr=lambda *a: None,
                    getmaxyx=lambda: (16,66), timeout=lambda t: None)
        modules['curses'] = NS(wrapper=lambda fn: fn(window))
        modules['rospy'] = NS(init_node=lambda *a,**kw: None,is_shutdown=lambda: False,
            signal_shutdown=lambda s: None, Subscriber=subscribe,
            Publisher=lambda *a,**kw: NS(publish=lambda m: frames.append((m.linear.x,m.linear.y,m.angular.z))))
        with patch.dict(sys.modules,modules),patch('time.sleep'),patch('time.time',return_value=12.):
            ns = runpy.run_path(str(ROOT/'src/omni_keyboard/scripts/keys.py'))
        self.assertEqual(frames,[(.5,0,0),(0,.5,0),(-.5,0,0),(0,-.5,0),
                                 (0,0,0),(0,0,-1.6),(0,0,1.6),(0,0,0)])
        feedback = ns['feedback']
        self.assertEqual(feedback.board_tracking,'5')
        # Long presses remain possible. A stop cannot be buried under repeats.
        def batch(chars, fresh=True):
            seq = iter(map(ord,chars))
            win = NS(getch=lambda: next(seq,-1),nodelay=lambda b: None,timeout=lambda t: None)
            modules['curses'].flushinp = lambda: None
            return ns['latest_key'](win,'w','wsad',NS(fresh=lambda: fresh))
        self.assertEqual(batch('wwww www'),' ')
        self.assertEqual(batch('wwwx'),'x')
        self.assertEqual(batch('wwww'),'w')
        self.assertEqual(batch('wwww',False),'')
        self.assertEqual(batch('ww x',False),' ')
        self.assertEqual(batch('wwx',False),'x')
        # A delayed X11 reply cannot extend the lease from its arrival.
        link_type = ns['X11Link']
        link = object.__new__(link_type)
        link.confirmed = None
        link.stop = threading.Event()
        link.display = 1
        link.lib = NS(xcb_connection_has_error=lambda _: True, xcb_disconnect=lambda _: None)
        self.assertFalse(link.fresh())
        link.confirmed = 10.
        with patch.dict(link_type.fresh.__globals__, clock=lambda: 10.12):
            self.assertTrue(link.fresh())
        with patch.dict(link_type.fresh.__globals__, clock=lambda: 10.15):
            self.assertFalse(link.fresh())
        link._probe()
        self.assertFalse(link.fresh())
        self.assertEqual(batch('w'*80),'')
        feedback.update(NS(data='D,track=4,imu=2,fault=0'))
        self.assertEqual(feedback.board_tracking,'4')
        feedback.update(NS(data='D,imu=2,fault=0'))
        self.assertFalse(feedback.board_tracking)

    def test_line_assist(self):
        modules = mock_ros()
        modules['curses'] = NS(wrapper=lambda fn: None)
        modules['rospy'] = NS(init_node=lambda *a,**kw: None, signal_shutdown=lambda *a: None,
                             Subscriber=lambda *a,**kw: None,
                             Publisher=lambda *a,**kw: NS(publish=lambda m: None))
        with patch.dict(sys.modules, modules),patch('time.sleep'):
            ns = runpy.run_path(str(ROOT/'src/omni_keyboard/scripts/keys.py'))
        assist = ns['LineAssist']()
        for key, x, y in [('w',1,0),('s',-1,0),('a',0,1),('d',0,-1)]:
            raw = (x*.5,y*.5,0)
            for side in (1,-1):
                assist.reset()
                first = assist.command(key,raw,(0,0,0,0,0),0,True)
                later = assist.command(key,raw,(.2,0,0,0,0),.2,True)
                if y:
                    self.assertAlmostEqual(math.hypot(*first[:2]),.2)
                    self.assertLess(y*first[2],0)
                    self.assertLess(y*later[2],0)
                    self.assertAlmostEqual(later[0]/later[1],.11)
                else:
                    self.assertEqual(first,(.2*x,.2*y,0))
                    self.assertEqual(later,raw)
                bx,by,bw = assist.command(key,raw,(.36,0,0,0,0),.36,True)
                self.assertEqual(bw,0.)
                # Cross-track error in the initial frame, either side.
                vx,vy,w = assist.command(key,raw,(.38,-y*.02*side,x*.02*side,0,0),.38,True)
                self.assertLess((x*(vy-by)-y*(vx-bx))*side,0.)
                self.assertAlmostEqual(math.hypot(vx,vy),.5)
                self.assertEqual(w,0.)
                vx,vy,w = assist.command(key,raw,(.4,0,0,side*.11,side*.3),.4,True)
                self.assertLess(w*side,0.)
                self.assertLess((x*(vy-by)-y*(vx-bx))*side,0.)
                self.assertLessEqual(abs(w),.6)
                self.assertEqual(assist.command('',(0,0,0),None,.5,True),(0,0,0))
                self.assertEqual(assist.command(' ',(0,0,0),None,.6,True),(0,0,0))
                self.assertIsNone(assist.origin)
        for key, direction in [('a',1),('d',-1)]:
            raw = (0,.5*direction,0)
            # At 90 degrees the calibrated lateral travel is along world -X.
            pose = (0,0,0,math.pi/2,0)
            self.assertEqual(assist.command(key,raw,pose,0,False)[2],0.)
            assist.command(key,raw,(.2,)+pose[1:],.2,True)
            pose = (.4,-direction,.11*direction,math.pi/2,0)
            vx,vy,w = assist.command(key,raw,pose,.4,True)
            self.assertAlmostEqual(assist.errors[1],0.)
            self.assertAlmostEqual(vx/vy,.11)
            self.assertEqual(w,0.)
            self.assertEqual(assist.command(' ',(0,0,0),pose,.5,True),(0,0,0))
        assist.command('w',(.5,0,0),(0,0,0,3.13,0),0,True)
        self.assertAlmostEqual(assist.command('w',(.5,0,0),(.1,0,0,-3.13,0),.1,True)[2],
                               -3.3*(2*math.pi-6.26))
        self.assertEqual(assist.command('w',(.5,0,0),(.1,0,0,-3.13,0),1,True),(.5,0,0))
        self.assertIsNone(assist.origin)
        for k,v in [('e',(0,0,1.6)),('q',(0,0,-1.6)),('z',(.3,.3,0)),('c',(.3,-.3,0))]:
            self.assertEqual(assist.command(k,v,(0,0,0,1,1),0,True),v)

    def test_sensor_poses(self):
        tree = ET.parse(str(CH/'launch/robot.launch'))
        for name, env, xyz in [('laser','LASER_POSE',(.09,0,.15)),('imu','IMU_POSE',(-.07,.03,0))]:
            args = tree.find(".//node[@name='%s_tf']" % name).get('args')
            pose, frames = args.split(') ')
            self.assertTrue(pose.startswith('$(optenv '+env+' '))
            self.assertEqual(tuple(map(float,pose.split()[2:])),xyz+(0,0,0))
            self.assertEqual(frames,'base_link '+name+'_link')

    def test_navigation(self):
        module = read_module('dwa_bound')
        tree = ET.parse(str(NAV/'launch/navigation.launch'))
        params = tree.findall(".//node[@name='move_base']/param")
        cfg = NS(min={'min_vel_x':-9.,'min_vel_y':-8.},
                 max={'max_vel_trans':12.,'max_vel_x':9.,'max_vel_y':8.,'max_vel_theta':25.})
        expected = dict(cfg.min,**cfg.max)
        names = {'DWAPlannerROS/'+key for key in expected}
        radii = {'global_costmap/robot_radius', 'local_costmap/robot_radius'}
        self.assertCountEqual((p.get('name') for p in params), names | radii)
        params = [p for p in params if p.get('name') in names]
        for p in params:
            key=p.get('command').split()[-1]
            self.assertEqual(p.get('name'), 'DWAPlannerROS/'+key)
            self.assertEqual(module.bound(cfg,key),expected[key])
        cfg.max['max_vel_theta']=float('inf')
        self.assertTrue(math.isfinite(module.bound(cfg,'max_vel_theta')))
        cfg.max['max_vel_theta']=float('nan')
        with self.assertRaises(ValueError):
            module.bound(cfg,'max_vel_theta')

    def test_telemetry(self):
        line=Port().readline().decode().replace('fw=cal3','fw=full1').replace(
            'ccr=0/0/0','ccr=1000/-1000/0').replace('M1=0/0/0.0%','M1=1500/1150/100.0%')
        self.assertEqual(cal3.fields(line)['rpm'][0],1150)
        with self.assertRaises(RuntimeError):
            cal3.fields(line.replace('ccr=1000','ccr=2000'))

    def test_cal_percent(self):
        class Rig:
            def __init__(self):
                self.commands=[]
                self.left=0
            def write(self,msg):
                self.commands.append(msg)
                self.left=8 if msg.startswith(b'CAL,') else 0
            def readline(self):
                c=1000 if self.left else 0
                self.left=max(0,self.left-1)
                t='D,fw=full1,imu=2,dirtest=0,gcal=2,fault=0,bad=0,err=0,age=0,ccr=%d/%d/%d'%(c,c,c)
                return (t+''.join(',M%d=0/%d/0/0'%(i,1150 if c else 0) for i in (1,2,3))+'\n').encode()
            def close(self): pass
        rig=Rig()
        with tempfile.TemporaryDirectory() as tmp, patch.dict(sys.modules,{'serial':NS(Serial=lambda *a,**kw: rig)}), \
              patch('time.sleep'), patch('signal.signal'), contextlib.redirect_stdout(io.StringIO()), \
              patch.object(sys,'argv',['ground_cal.py','--lifted-ready','100','A']):
            old=os.getcwd()
            try:
                os.chdir(tmp)
                runpy.run_path(str(ROOT/'tools/ground_cal.py'))
            finally:
                os.chdir(old)
        self.assertEqual([m for m in rig.commands if m.startswith(b'CAL,')],[b'CAL,A,100\n'])
        self.assertEqual(rig.commands[-1],cal3.ZERO)


if __name__ == '__main__':
    unittest.main()
