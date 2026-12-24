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
import contextlib
import math
import cal3
from test_cal3 import Port

ROOT = Path(__file__).resolve().parent
CH = ROOT / 'ros/omni_chassis'
NS = types.SimpleNamespace


def read_module(name):
    spec = importlib.util.spec_from_file_location(name, str(CH / 'scripts' / (name+'.py')))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def twist():
    return NS(linear=NS(x=0., y=0.), angular=NS(z=0.))


def mock_ros():
    return {'rospy': NS(logwarn_throttle=lambda *a: None),
            'tf': NS(), 'serial': NS(),
            'nav_msgs.msg': NS(Odometry=object),
            'geometry_msgs.msg': NS(Twist=twist), 'std_msgs.msg': NS(String=object)}


class FullRange(unittest.TestCase):
    def test_ros_velocity(self):
        with patch.dict(sys.modules, mock_ros()):
            bridge = read_module('chassis_node')
            frames = []
            raw = bridge.Bridge.__new__(bridge.Bridge)
            raw.control_ready = False
            raw.lock = threading.Lock()
            raw.port = NS(is_open=True, write=frames.append)
            m = twist()
            m.linear.x, m.linear.y, m.angular.z = 1.2, -.8, 5.
            raw.command(m)
            self.assertEqual(frames, [])
            raw.control_ready = True
            raw.command(m)
            self.assertEqual(frames[-1], b'V,1.20000,-0.80000,5.00000\n')
            m.angular.z = -125.
            raw.command(m)
            self.assertTrue(frames[-1].endswith(b',-125.00000\n'))
            for invalid in (float('nan'), float('inf'), 1e12):
                m.linear.y = invalid
                raw.command(m)
                self.assertEqual(frames[-1], b'V,0,0,0\n')
            self.assertTrue(bridge.velocity_frame((12345.,0.,0.)).startswith(b'V,12345.0000,'))

    def test_keyboard(self):
        hits = iter('+'*20 + 'wsad' + ']'*25 + 'qe[ qx')
        frames = []
        window = NS(getch=lambda: ord(next(hits)), addstr=lambda *a: None, timeout=lambda t: None)
        modules = mock_ros()
        modules['curses'] = NS(wrapper=lambda fn: fn(window))
        modules['rospy'] = NS(init_node=lambda *a,**kw: None, is_shutdown=lambda: False,
            signal_shutdown=lambda s: None,
            Publisher=lambda *a,**kw: NS(publish=lambda m: frames.append((m.linear.x,m.linear.y,m.angular.z))))
        with patch.dict(sys.modules,modules),patch('time.sleep'):
            runpy.run_path(str(ROOT/'ros/omni_keyboard/scripts/keys.py'))
        self.assertEqual(frames[20:24],[(1.2,0,0),(-1.2,0,0),(0,1.2,0),(0,-1.2,0)])
        self.assertEqual(frames[-6:],[(0,0,3.2),(0,0,-3.2),(0,0,0),(0,0,0),(0,0,3.1),(0,0,0)])

    def test_navigation(self):
        module = read_module('dwa_bound')
        tree = ET.parse(str(CH/'launch/robot.launch'))
        params = tree.findall(".//node[@name='move_base']/param")
        cfg = NS(min={'min_vel_x':-9.,'min_vel_y':-8.},
                 max={'max_vel_trans':12.,'max_vel_x':9.,'max_vel_y':8.,'max_vel_theta':25.})
        expected = dict(cfg.min,**cfg.max)
        self.assertEqual(set(expected),{p.get('name').split('/')[1] for p in params})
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
                runpy.run_path(str(ROOT/'ground_cal.py'))
            finally:
                os.chdir(old)
        self.assertEqual([m for m in rig.commands if m.startswith(b'CAL,')],[b'CAL,A,100\n'])
        self.assertEqual(rig.commands[-1],cal3.ZERO)


if __name__ == '__main__':
    unittest.main()
