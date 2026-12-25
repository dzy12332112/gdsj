#!/usr/bin/env python
"""Run the real bridge on a private ROS master with a replaceable Linux PTY."""
from __future__ import print_function
import os
import pty
import select
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time
import tty
import xml.etree.ElementTree as ET

ROOT = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))


def prepare(folder):
    # Only this copy of the chassis node is launchable by the test package.
    package = os.path.join(folder, 'omni_serial_test')
    os.mkdir(package)
    with open(package+'/package.xml','w') as f:
        f.write('<package><name>omni_serial_test</name><version>0.0.1</version>'
                '<description>Private serial test</description>'
                '<maintainer email="test@example.org">Test</maintainer>'
                '<license>BSD</license></package>')
    shutil.copyfile(ROOT+'/scripts/chassis_node.py', package+'/chassis_node.py')
    os.chmod(package+'/chassis_node.py', 0o755)
    node = ET.parse(ROOT+'/launch/robot.launch').find("node[@name='chassis']")
    assert node.get('type') == 'chassis_node.py'
    node.set('pkg', 'omni_serial_test')
    for item in list(node):
        node.remove(item)
    ET.SubElement(node, 'param', name='port', value=folder+'/virtual')
    ET.SubElement(node, 'remap', {'from':'/cmd_vel','to':'/sim/serial_cmd'})
    launch = ET.Element('launch')
    launch.append(node)
    ET.ElementTree(launch).write(folder+'/test.launch')


class Controller(object):
    def __init__(self, folder):
        self.link = folder+'/virtual'
        self.up = self.ok = self.motion = self.stops = 0
        self.plug()

    def plug(self):
        self.master, self.slave = pty.openpty()
        tty.setraw(self.slave)
        self.pending = b''
        self.motion = self.stops = 0
        os.symlink(os.ttyname(self.slave), self.link)

    def unplug(self):
        os.unlink(self.link)
        os.close(self.master)
        os.close(self.slave)

    def step(self, vx=0.):
        self.up += 50
        data = ('O,%.4f,0,0\nD,up=%d,ok=%d,track=5,wd=200/0,imu=2,hold=0,'
                'fault=0,V=0.000/0.000/0.000,ccr=0/0/0,'
                'M1=0/0/0/0,M2=0/0/0/0,M3=0/0/0/0\n' % (vx,self.up,self.ok))
        os.write(self.master,data.encode('ascii'))
        time.sleep(.05)
        while select.select([self.master],[],[],0)[0]:
            lines = (self.pending+os.read(self.master,4096)).split(b'\n')
            self.pending = lines.pop()
            for line in lines:
                parts = line.split(b',')
                assert len(parts)==4 and parts[0]==b'V', line
                self.ok += 1
                if any(map(float,parts[1:])):
                    self.motion += 1
                else:
                    self.stops += 1


def simulate(folder, outage):
    import rosgraph
    import rosnode
    import rospy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    rospy.init_node('serial_test')
    assert rosgraph.get_master_uri() == os.environ['ROS_MASTER_URI']
    master = rosgraph.Master('/serial_test')
    dev = Controller(folder)
    pub = rospy.Publisher('/sim/serial_cmd',Twist,queue_size=1)
    diag, poses = [], []
    rospy.Subscriber('/chassis/diag',String,lambda m: diag.append(m.data),queue_size=5)
    rospy.Subscriber('/odom',Odometry,lambda m: poses.append(m.pose.pose.position.x),queue_size=5)
    stop, move = Twist(), Twist()
    move.linear.x = .25

    def wait_ready():
        del diag[:]
        end = time.time()+15
        while time.time() < end:
            pub.publish(move)
            dev.step()
            assert not dev.motion, 'old motion accepted before fresh stop'
            if (diag and 'bridge=sync' not in diag[-1] and dev.stops
                    and pub.get_num_connections() and poses):
                return master.lookupNode('/chassis')
        raise RuntimeError('no handshake: %r' % diag[-2:])

    def drive():
        for _ in range(4):
            pub.publish(stop)
            dev.step()
        for _ in range(8):
            pub.publish(move)
            dev.step(-.25)
        assert dev.motion, 'no fresh motion reached simulated MCU'

    address = wait_ready()
    drive()
    dev.unplug()
    time.sleep(.25)
    before = poses[-1]
    assert before > 0
    start = time.time()
    while time.time()-start < outage:
        pub.publish(move)
        time.sleep(.05)
    assert poses[-1] == before
    dev.up += int((time.time()-start)*1000)
    dev.plug()
    start = time.time()
    assert wait_ready() == address, 'node restarted on port failure'
    for _ in range(6):
        pub.publish(move)
        dev.step()
    assert abs(poses[-1]-before)<1e-6 and not dev.motion, (poses[-1],before,dev.motion)
    print('PASS: %.1fs unplug, same node, pose %.3f retained, no replay, %.2fs to verify'
          % (outage,before,time.time()-start))
    drive()
    assert rosnode.kill_nodes(['/chassis'])[0] == ['/chassis']
    time.sleep(.5)
    dev.unplug()
    dev.plug()
    assert wait_ready() != address, 'roslaunch failed to respawn'
    drive()
    pub.publish(stop)
    dev.step()
    print('PASS: process respawn, zero gate and new commands on isolated PTY')


def main():
    folder = tempfile.mkdtemp(prefix='omni-serial-')
    proc = None
    success = False
    try:
        prepare(folder)
        sock = socket.socket()
        sock.bind(('127.0.0.1',0))
        port = str(sock.getsockname()[1])
        sock.close()
        os.environ.update(ROS_MASTER_URI='http://127.0.0.1:'+port, ROS_IP='127.0.0.1',
                          ROS_HOME=folder, ROS_LOG_DIR=folder+'/logs', BASE_PORT=folder+'/virtual',
                          ROS_PACKAGE_PATH=folder+':'+os.environ['ROS_PACKAGE_PATH'])
        os.environ.pop('ROS_HOSTNAME',None)
        with open(folder+'/test.log','w') as log:
            proc = subprocess.Popen(['roslaunch','-p',port,folder+'/test.launch'],
                                    stdout=log,stderr=subprocess.STDOUT)
            import rosgraph
            end = time.time()+20
            while not rosgraph.is_master_online():
                if proc.poll() is not None or time.time()>=end:
                    raise RuntimeError('private master failed')
                time.sleep(.2)
            simulate(folder,float(sys.argv[1]) if len(sys.argv)>1 else 3.)
    finally:
        if proc and proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            proc.wait()
        if sys.exc_info()[0] is None:
            with open(folder+'/test.log','r') as log:
                output = log.read()
            success = 'Traceback' not in output and output.count('disconnected (') <= 3
        if success:
            shutil.rmtree(folder)
        else:
            print('Inspect '+folder+'/test.log')
    if not success:
        raise RuntimeError('unexpected errors in ROS log')


if __name__ == '__main__':
    main()
