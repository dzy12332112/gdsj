#!/usr/bin/env python
import curses, rospy, time
from geometry_msgs.msg import Twist

def run(win):
    win.timeout(100)
    win.addstr("W/S forward/back  A/D left/right  Q/E yaw  Z/C diagonals\n+/- speed  [/] yaw rate  SPACE stop  X exit\n")
    # Integer steps avoid drift when adjusting the setpoint repeatedly.
    linear_steps, yaw_steps = 4, 7
    keys = dict(w=(1,0,0),s=(-1,0,0),a=(0,1,0),d=(0,-1,0),
                q=(0,0,1),e=(0,0,-1),z=(.707,.707,0),c=(.707,-.707,0))
    while not rospy.is_shutdown():
        k=win.getch()
        ch=chr(k).lower() if 0<=k<128 else ''
        if ch=='x': break
        if ch in ('+','=','-'):
            linear_steps=max(0, linear_steps + (1 if ch!='-' else -1))
        if ch in ('[',']'):
            yaw_steps=max(0, yaw_steps + (1 if ch==']' else -1))
        speed, yaw = linear_steps/20.0, yaw_steps/10.0
        x,y,w=keys.get(ch,(0,0,0))
        m=Twist()
        m.linear.x,m.linear.y,m.angular.z=x*speed,y*speed,w*yaw
        pub.publish(m)
        win.addstr(2,0,"%.2f m/s  %.1f rad/s   key: %s   "%(speed,yaw,ch or '-'))
        time.sleep(.03)

rospy.init_node('omni_keyboard',disable_signals=True)
pub=rospy.Publisher('/cmd_vel',Twist,queue_size=1)
try:
    curses.wrapper(run)
finally:
    pub.publish(Twist())
    time.sleep(.15)
    rospy.signal_shutdown('exit')
