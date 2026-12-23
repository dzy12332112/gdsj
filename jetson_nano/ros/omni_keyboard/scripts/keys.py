#!/usr/bin/env python
import curses, rospy, time
from geometry_msgs.msg import Twist

def run(win):
    win.timeout(100)
    win.addstr("W/S forward/back  A/D left/right  Q/E yaw  Z/C diagonals\n+/- speed  SPACE stop  X exit\n")
    speed = .2
    keys = dict(w=(1,0,0),s=(-1,0,0),a=(0,1,0),d=(0,-1,0),
                q=(0,0,1),e=(0,0,-1),z=(.707,.707,0),c=(.707,-.707,0))
    while not rospy.is_shutdown():
        k=win.getch()
        ch=chr(k).lower() if 0<=k<128 else ''
        if ch=='x': break
        if ch in ('+','-'):
            speed=max(.05,min(.45,speed+(.05 if ch=='+' else -.05)))
        x,y,w=keys.get(ch,(0,0,0))
        m=Twist()
        m.linear.x,m.linear.y,m.angular.z=x*speed,y*speed,w*.7
        pub.publish(m)
        win.addstr(2,0,"%.2f m/s   key: %s   "%(speed,ch or '-'))
        time.sleep(.03)

rospy.init_node('omni_keyboard',disable_signals=True)
pub=rospy.Publisher('/cmd_vel',Twist,queue_size=1)
try:
    curses.wrapper(run)
finally:
    pub.publish(Twist())
    time.sleep(.15)
    rospy.signal_shutdown('exit')
