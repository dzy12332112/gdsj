"""Local, low-speed 0.5 m trials. The MCU reports signed cumulative wheel
counts as uint32, so a missing O/D pair does not lose a displacement sample.
No automatic restart after a stop fault or a lost connection.
"""
import json
import math
import signal
import sys
import time
from collections import deque, namedtuple

D = math.sqrt(.5)
directions = dict(F=(1,0), B=(-1,0), L=(0,1), R=(0,-1),
                  Q=(D,D), Z=(-D,-D), E=(D,-D), C=(-D,D),
                  A=(0,0), W=(0,0))
zero = b'V,0,0,0\n'
COUNTS = (7545.6, 7480.8, 7476.5)
Frame = namedtuple('Frame', 'up counts vx vy w rpm off imu cmd status m2rev fault')
Pose = namedtuple('Pose', 'x y yaw')
origin = Pose(0.,0.,0.)
# Distance after the zero command plus half a telemetry sample at 0.18 m/s.
# The keys refer to this chassis and this test speed only.
LEAD = dict(F=.028,B=.022,L=.020,R=.020,Q=.025,Z=.030,E=.026,C=.028)


def parse(o,d,stopping=False):
    if not o.startswith('O,') or not d.startswith('D,'):
        raise RuntimeError('missing O/D')
    x,y,w = map(float,o.split(',')[1:])
    fields = dict(pair.split('=',1) for pair in d.split(',')[1:])
    if not stopping and fields.get('m2rev') in ('9','10','11','12') and (
            fields.get('gcal')!='3' or fields.get('lift')!='0' or fields.get('ground')!='2'):
        raise RuntimeError('invalid closed-loop firmware flags')
    if not stopping and (fields['fault']!='0' or fields['wd'].split('/')[1]!='0'
                         or fields['imu'] not in ('0','2','3')):
        raise RuntimeError('controller not ready: '+d)
    rpm = [float(fields['M%d'%i].split('/')[1]) for i in (1,2,3)]
    counts = tuple(map(int,fields['sum'].split('/')))
    cmd = tuple(map(float,fields['V'].split('/')))
    if (len(counts)!=3 or not all(0<=n<2**32 for n in counts) or len(cmd)!=3
            or not all(map(math.isfinite,[x,y,w]+rpm+list(cmd)))
            or (not stopping and max(map(abs,rpm))>130)):
        raise RuntimeError('invalid or excessive wheel feedback')
    return Frame(int(fields['up']), counts,x,y,w,max(map(abs,rpm)),
                 fields['ccr']=='0/0/0',int(fields['imu']),cmd,
                 tuple(fields[k] for k in ('err','bad','ov')),fields.get('m2rev') in ('2','3','4','5','6','7','8','9','10','11','12'),
                 int(fields['fault']))


def advance(prev, cur):
    ms = (cur.up-prev.up) % 2**32
    if not 30<=ms<=110 or cur.status!=prev.status:
        raise RuntimeError('serial or clock discontinuity: %d ms'%ms)
    delta = [((n-o+2**31)%2**32-2**31)/k for o,n,k in zip(prev.counts,cur.counts,COUNTS)]
    if max(map(abs,delta))*60000/ms > 130:
        raise RuntimeError('encoder jump')
    a,b,c = [v*2*math.pi*.028 for v in delta]
    # Same wheel order and geometry as chassis.c. Never integrate the last
    # instantaneous velocity across a missing frame.
    dx,dy = (b-c)/math.sqrt(3), (2*a-b-c)/3
    use_gyro = cur.imu==prev.imu==2 and ms<=80
    da = (cur.w+prev.w)*ms/2000 if use_gyro else (a+b+c)/.390
    return dx,dy,da,ms,not use_gyro


def integrate(pose,dx,dy,da):
    mid = pose.yaw+da/2
    co,si = math.cos(mid), math.sin(mid)
    return Pose(pose.x+dx*co-dy*si,pose.y+dx*si+dy*co,pose.yaw+da)


class DiagonalTracking:
    """Watch net M2 travel for the two diagonals with small M2 targets."""
    def __init__(self,key):
        self.sign={'Q':1,'Z':-1}.get(key,0)
        self.window=deque()
        self.weight=0.

    def update(self,prev,cur,ms):
        if not self.sign or not prev.m2rev or not cur.m2rev:
            self.weight=0.
            self.window.clear()
            return
        pulses=(cur.counts[1]-prev.counts[1]+2**31)%2**32-2**31
        self.window.append((ms,self.sign*pulses))
        elapsed=sum(dt for dt,_ in self.window)
        while elapsed-self.window[0][0]>=300:
            elapsed-=self.window.popleft()[0]
        net=sum(n for _,n in self.window)*60000/(COUNTS[1]*elapsed)
        if elapsed>=300 and net<4.:
            raise RuntimeError('M2 net travel too low: %.2f rpm over %d ms'%(net,elapsed))
        # Ramp correction in over 200 ms. Withdraw on lost/reversed feedback.
        if ms>80 or self.sign*pulses*60000/(COUNTS[1]*ms)<4:
            self.weight=0.
        else:
            self.weight=min(1.,self.weight+ms/200.)


def translation(a,b,pose,rate,speed=0.,following=0.,diagonal_speed=.18):
    if a and b:
        # Keep abs(vx)>=abs(vy) to stay in one feed-forward profile. Crossing
        # abs(vx)==abs(vy) would repeatedly reset all three integrators.
        # Right-forward consistently coasts counterclockwise. Pre-bias only
        # near the endpoint; keep both translation components equal.
        bias=0.
        if a>0 and b<0:
            bias=-math.radians(3.)*min(1.,max(0.,(a*pose.x+b*pose.y-.28)/.08))
        w=max(-.14,min(.14,1.65*(bias-pose.yaw)-.18*rate))
        ref=diagonal_speed
        angle=0.
        if a*b>0 and following:
            # Correct positive cross-track drift in the starting
            # frame. Bound the steering change to 4 degrees, at fixed speed.
            side=a*pose.y-b*pose.x
            if side>.004:
                angle=following*max(0.,min(math.radians(4),pose.yaw+math.atan2(1.2*(side-.004),ref)))
        c,s=math.cos(angle),math.sin(angle)
        x,y=round(ref*(a*c+b*s),3),round(ref*(b*c-a*s),3)
        if a<0 and b<0 and w>0:
            # For Z, a positive yaw correction cancels M2 translation.
            # Use only the available yaw rate above 15 RPM of reverse travel.
            # Do not increase the requested translation or change yaw sign.
            budget=(-math.sqrt(.75)*x+.5*y-15*2*math.pi*.028/60)/.13
            w=min(w,max(0.,math.floor(1000*budget)/1000))
        return x,y,round(w,3)
    # Small, bounded corrections in the segment's start frame. Keep pure
    # forward runs out of lateral startup compensation for tiny errors.
    side=a*pose.y-b*pose.x
    cross=max(-.025,min(.025,-1.2*side))
    # Only reduce the reverse setpoint when measured speed exceeds the
    # reference. Never add drive to a wheel that is lagging or stationary.
    ref=.18
    if a==-1:
        ref-=min(.035,.65*max(0.,speed-.18))
    vx,vy=ref*a-cross*b,ref*b+cross*a
    co,si=math.cos(pose.yaw),math.sin(pose.yaw)
    x,y=co*vx+si*vy,-si*vx+co*vy
    # Small terminal heading bias for the observed clockwise coast during
    # reverse and rightward stops. Fade in without changing the stop command.
    along=a*pose.x+b*pose.y
    bias=0.
    if a==-1 or b==-1:
        bias=math.radians(2. if a==-1 else 1.5)*min(1.,max(0.,(along-.32)/.08))
    w=max(-.24,min(.24,2.8*(bias-pose.yaw)-.38*rate))
    return tuple(round(v,3) for v in (x,y,w))


def turn_done(turn,progress,rate):
    # Measured overrun on this floor was +14.7 / -12.6 degrees at ~1.3 rad/s.
    coast_time=.20 if turn>0 else .14
    lead=min(.265,max(0.,turn*rate)*(coast_time+.025))
    return progress+lead>=math.pi/6


def approach_speed(ref, elapsed_ms):
    if ref != .24:
        return ref
    # Let the driven wheels take up the load before raising the target.
    return min(ref,.19+.05*max(0,elapsed_ms-200)/500.)


def wheel_trim(prev, cur, ms, trim):
    # A 50ms M3 mean above 90 RPM preceded two >130 RPM peaks.
    # Reduce translation before the hard stop. Restore it more slowly.
    n=(cur.counts[2]-prev.counts[2]+2**31)%2**32-2**31
    rpm=abs(n)*60000/(COUNTS[2]*ms)
    if rpm>78 or cur.rpm>90:
        return min(.05,trim+.00030*ms)
    if rpm<69 and cur.rpm<82:
        return max(0.,trim-.00006*ms)
    return trim


def sample(port,log,stopping=False):
    t = time.monotonic()
    o = port.readline().decode().strip()
    d = port.readline().decode().strip()
    log.write(json.dumps([t,o,d])+'\n')
    if time.monotonic()-t>.13:
        raise RuntimeError('receiver timeout')
    return parse(o,d,stopping)


def idle(f):
    return not any(f.cmd) and f.off and f.rpm<4 and abs(f.w)<.1


def stop(port,log):
    for _ in range(4):
        port.write(zero)
        time.sleep(.015)
    quiet=0
    for _ in range(20):
        # A latched drive fault blocks any new run, but must not mask the
        # zero command, zero hardware compare values and wheel speeds.
        f=sample(port,log,stopping=True)
        quiet=quiet+1 if idle(f) else 0
        if quiet>=5:
            print('stop verified, fault=%d'%f.fault,flush=True)
            if f.fault and sys.exc_info()[0] is None:
                raise RuntimeError('controller not ready after stop: fault=%d'%f.fault)
            return
    raise RuntimeError('stop unconfirmed')


def run(port,log,key,world,diagonal_speed=.18):
    if diagonal_speed!=.18 and (key not in ('Z','Q') or diagonal_speed!=.24):
        raise ValueError('unsupported ground trial')
    a,b = directions[key]
    turn = {'A':1,'W':-1}.get(key,0)
    target = (round(a*diagonal_speed,3),round(b*diagonal_speed,3),turn*.65)
    for _ in range(10):
        prev = sample(port,log)
        if diagonal_speed==.24 and not prev.m2rev:
            raise RuntimeError('missing M2 tracking')
        if not idle(prev):
            raise RuntimeError('not stationary')
    start = time.monotonic()
    pose = origin
    peak = 0.
    stopped = None
    settled_since = None
    quiet = gaps = fallback = 0
    gap_age = 10000
    rate=0.
    speed=0.
    tracking=DiagonalTracking(key)
    previous_target = target
    start_up=prev.up
    trim=0.
    print('start',key,flush=True)
    try:
        while True:
            t=time.monotonic()-start
            if stopped is None:
                if t>(1.65 if turn else 3.8):
                    raise RuntimeError('no progress before deadline')
                previous_target=target
                if not turn:
                    ref=min(approach_speed(diagonal_speed,(prev.up-start_up)%2**32),diagonal_speed-trim)
                    if diagonal_speed==.24:
                        # Avoid commanding more acceleration when already over speed.
                        ref=max(.19,ref-min(.04,max(0.,speed-.225)*.85))
                    target=translation(a,b,pose,rate,speed,tracking.weight,ref)
                port.write(('V,%.3f,%.3f,%.3f\n'%target).encode())
            f=sample(port,log)
            dx,dy,da,ms,enc = advance(prev,f)
            if stopped is None and any(prev.cmd) and any(f.cmd):
                tracking.update(prev,f,ms)
                if diagonal_speed==.24:
                    trim=wheel_trim(prev,f,ms,trim)
            prev=f
            rate+=ms/(ms+75.)*(1000*da/ms-rate)
            speed+=ms/(ms+65.)*(1000*(dx*a+dy*b)/ms-speed)
            gap_age+=ms
            if ms>80:
                if gap_age<500:
                    raise RuntimeError('repeated missing frames')
                gap_age=0
                gaps+=1
            fallback+=int(enc)
            if stopped is None and f.cmd not in (target,previous_target) and (any(f.cmd) or t>.14):
                raise RuntimeError('unexpected speed command')
            pose=integrate(pose,dx,dy,da)
            world=integrate(world,dx,dy,da)
            dist=a*pose.x+b*pose.y
            side=a*pose.y-b*pose.x
            peak=max(peak,math.hypot(f.vx,f.vy),1000*math.hypot(dx,dy)/ms)
            if math.hypot(world.x,world.y)>.95 or peak>.32 or abs(f.w)>1.8:
                raise RuntimeError(('motion envelope',world,peak,f.w))
            if turn:
                progress=turn*pose.yaw
                if math.hypot(pose.x,pose.y)>.075 or not -.04<=progress<=.79:
                    raise RuntimeError(('turn drift',pose))
                reached=turn_done(turn,progress,rate)
            else:
                progress=dist
                if ((stopped is None and abs(pose.yaw)>.15) or abs(pose.yaw)>.22
                        or abs(side)>.07 or not -.01<=dist<=.60):
                    raise RuntimeError(('tracking',dist,side,pose.yaw,peak))
                # Allow for the higher approach speed until measured coast is available.
                lead=LEAD[key] if diagonal_speed==.18 else (.046 if key=='Z' else .040)
                reached=dist>=.5-lead
            if t>.45 and progress<.02:
                raise RuntimeError('no progress')
            if stopped is None and reached:
                port.write(zero)
                stopped=(progress,f.up,pose.yaw)
            if stopped is not None:
                port.write(zero)
                if idle(f):
                    if quiet==0:
                        settled_since=(f.up-stopped[1])%2**32
                    quiet+=1
                else:
                    quiet=0
                elapsed=(f.up-stopped[1])%2**32
                if quiet>=6:
                    result=dict(key=key,metres=dist,side=side,yaw_deg=math.degrees(pose.yaw),
                                drive_deg=math.degrees(stopped[2]),peak_mps=peak,
                                coast=progress-stopped[0],settle_ms=settled_since,
                                gaps=gaps,encoder_intervals=fallback,world=world,
                                review=(abs(progress-math.pi/6)>.08 if turn else
                                        abs(dist-.5)>.045 or abs(side)>.04 or abs(pose.yaw)>.08))
                    print(json.dumps(result),flush=True)
                    return world
                if elapsed>900:
                    raise RuntimeError('stop timeout')
    finally:
        stop(port,log)


def interrupt(*_):
    raise KeyboardInterrupt


if __name__=='__main__':
    import serial
    stepped = len(sys.argv)==3 and sys.argv[1]=='--ready-024' and sys.argv[2] in ('Z','Q')
    if not stepped and (len(sys.argv)!=3 or sys.argv[1]!='--ready' or sys.argv[2] not in (
            'CAW','CEAW','Z','Q','ZQ',
            'F','BLRQZEC','FBLRQZECAW','FBLRQZEC','LRQZECAW','LQZECAW','QZECAW','ZQECAW','BLRQZECAW','FB','LR','RL','QZ','EC','AW')):
        sys.exit('ground clearance required')
    for sig in (signal.SIGHUP,signal.SIGTERM):
        signal.signal(sig,interrupt)
    name='short_%d.jsonl'%int(time.time()*1000)
    print(name,flush=True)
    with serial.Serial('/dev/ttyUSB0',115200,timeout=.12,write_timeout=.05,exclusive=True) as p, open(name,'x',1) as log:
        world=origin
        for key in sys.argv[2]:
            p.reset_input_buffer()
            for _ in range(6):
                if p.readline().startswith(b'D,'):
                    break
            world=run(p,log,key,world,.24 if stepped else .18)
