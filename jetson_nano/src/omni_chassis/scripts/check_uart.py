#!/usr/bin/env python3
import serial,sys,time,re
with serial.Serial(sys.argv[1],115200,timeout=.15,write_timeout=.2) as p:
    p.readline()
    frames=0
    stats=[]
    until=time.monotonic()+2
    while time.monotonic()<until:
        line=p.readline().decode('ascii','replace').strip()
        if line.startswith('O,'):
            frames+=1
            if frames==1: print(line)
        m=re.match(r'D,rx=(\d+),ok=(\d+),',line)
        if m: stats.append(tuple(map(int,m.groups())))
        if (m and len(stats)==1) or (not stats and frames==10 and line.startswith('O,')):
            p.write(b'V,0,0,0\n'*3)
        if m and len(stats) in (1,5,20):print(line)
    print('O frames:',frames,'D frames:',len(stats))
    if len(stats)<2: sys.exit('No diagnostic feedback. Check firmware and serial port.')
    rx,ok=[a-b for a,b in zip(stats[-1],stats[0])]
    print('RX delta:',rx,'accepted delta:',ok)
    if ok<3: sys.exit('Check USART RX path' if not rx else 'Check frame parsing and UART errors')
    print('Zero command reception OK')
