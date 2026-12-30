"""Deploy the signed-off local archive over one host-key-checked SSH session."""
import argparse
from getpass import getpass
import hashlib
from pathlib import Path
import shlex
import sys
import time
import zipfile
import io

import paramiko

ROOT = Path(__file__).resolve().parents[1] / 'chess'
LOG = ROOT / 'tmp' / 'jetson-deploy.log'


def report(s):
    with LOG.open('a', encoding='utf8') as out:
        out.write(s+'\n')
    print(s, flush=True)


def remote(client, script, required=True):
    cmd = 'bash -c '+shlex.quote('set -eo pipefail\nulimit -c 0\nexport OPENBLAS_CORETYPE=ARMV8 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1\n'+script)
    channel = client.get_transport().open_session(timeout=20)
    channel.set_combine_stderr(True)
    channel.settimeout(1200)
    channel.exec_command(cmd)
    channel.shutdown_write()
    with channel.makefile('rb') as stream:
        for line in stream:
            report(line.decode('utf-8', 'replace').rstrip())
    status = channel.recv_exit_status()
    channel.close()
    if required and status:
        raise RuntimeError('Remote step failed, exit %d' % status)
    return status


def deploy(client):
    report('Checking Nano, ROS, GPU and available space')
    remote(client, r'''hostname; id; uname -m
test "$(uname -m)" = aarch64
test "$(id -un)" = jetson
tr -d '\0' < /proc/device-tree/model; echo
grep -aqi 'jetson' /proc/device-tree/model || test -f /etc/nv_tegra_release
head -1 /etc/nv_tegra_release
df -h "$HOME"; free -h
ls -d /opt/ros/* "$HOME"/omni* /dev/video* /dev/ttyUSB* /dev/ttyACM* 2>/dev/null || :
python3 --version
python3 -c "import cv2,numpy,tensorrt;print('OpenCV',cv2.__version__,'NumPy',numpy.__version__,'TensorRT',tensorrt.__version__)" || :
test "$(df -Pk "$HOME" | awk 'END{print $4}')" -ge 1048576 || { echo 'Need 1 GiB available for staging and build'; exit 2; }''')
    archive = ROOT / 'chess_jetson.zip'
    sha = hashlib.sha256(archive.read_bytes()).hexdigest()
    with zipfile.ZipFile(archive) as z:
        if z.testzip() is not None:
            raise RuntimeError('Local archive corrupted')
    with client.open_sftp() as s:
        s.get_channel().settimeout(90)
        home = s.normalize('.')
        if home != '/home/jetson':
            raise RuntimeError('Unexpected remote home')
        name = 'omni_chess'
        if name in s.listdir(home):
            name += time.strftime('_%Y%m%d_%H%M%S')
        ws = home+'/'+name
        s.mkdir(ws, mode=0o700)
        report('New workspace '+ws)
        progress = [-1]
        def uploaded(n, total):
            batch = n*10//total
            if progress[0] != batch:
                progress[0] = batch
                report('Uploaded %d%%' % (batch*10))
        s.put(str(archive), ws+'/chess_jetson.zip', callback=uploaded)
    cd = 'cd '+shlex.quote(ws)+'\nexport OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1\n'
    remote(client, cd+"echo '"+sha+"  chess_jetson.zip' | sha256sum -c -\n"+r'''
python3 -m zipfile -e chess_jetson.zip .
chmod +x run.sh chess/*.sh src/omni_*/scripts/*.py
sha256sum -c SHA256SUMS --quiet
echo "Verified package contents in $PWD"
ls -l /dev/video* /dev/ttyUSB* /dev/ttyACM* 2>/dev/null || :
for v in /sys/class/video4linux/video*/name; do test ! -r "$v" || cat "$v"; done
if test -d "$HOME/omni/src/n10/lslidar_driver"; then
  cp -aL "$HOME/omni/src/n10" src/n10
  echo "Using a copy of installed N10 sources"
fi
mkdir -p src/omni_navigation/maps
ln -s src/omni_navigation/maps maps''')
    report('Building ROS workspace in new directory')
    rc = remote(client, cd+r'''
source /opt/ros/melodic/setup.bash
test -d src/n10/lslidar_driver
catkin_make -j2''', False)
    if rc:
        report('Local ROS dependencies incomplete, invoking installer')
    report('Installing and validating TensorRT engine')
    result = remote(client, cd+'bash chess/jetson.sh install 2>&1 | tee install.log', False)
    report('Running offline package tests without starting the chassis')
    tests = remote(client, cd+'bash chess/jetson.sh test 2>&1 | tee tests.log', False)
    if result:
        raise RuntimeError('Installer exit %s. See preceding diagnostics.' % result)
    remote(client, cd+'bash chess/jetson.sh doctor && python3 -B chess/build_engine.py --current')
    if tests:
        raise RuntimeError('Test failure. See tests.log')
    remote(client, cd+r'''
if test -c /dev/video0 && ! fuser /dev/video0 >/dev/null 2>&1; then
  timeout 60 python3 -B chess/vision.py --camera 0 --detect-only
else
  echo "Camera 0 absent or busy. Camera check pending."
fi''', False)
    report('Software deployment completed '+ws)


def resume(client):
    """Keep this one interactive session only for testing and syncing a validated build."""
    base = '/home/jetson/omni_chess'
    prefix = "cd "+base+"\n"
    remote(client, prefix+r'''test "$(hostname)" = yahboom
test "$(uname -m)" = aarch64
test ! -L /home/jetson/omni_chess
test -f SHA256SUMS
test -f devel/setup.bash
head -1 /etc/nv_tegra_release
ls -l /dev/video* /dev/ttyUSB* /dev/ttyACM* 2>/dev/null || :
lsusb || :
df -h .; free -h
dpkg-query -W python3-numpy python3-opencv python3-libnvinfer libnvinfer8 || :
for name in numpy cv2 tensorrt; do
  env -u PYTHONPATH python3 -B -c "import $name as m;print(m.__name__,m.__version__,m.__file__)" || :
done
env -u PYTHONPATH python3 -sB -c 'import cv2, numpy, tensorrt; print("System", cv2.__version__, numpy.__version__,tensorrt.__version__)' || :
ls -lh chess/chess.onnx; ls -l chess/*.engine || :''')
    if remote(client, prefix+"env -u PYTHONPATH python3 -B -c 'import numpy, cv2, tensorrt'", False):
        prefix += 'export PYTHONNOUSERSITE=1\n'
    def sync(release):
        archive = ROOT / 'chess_jetson.zip'
        files = {}
        with zipfile.ZipFile(archive) as z:
            names = z.namelist() if release else ['chess/jetson.sh', 'chess/build_engine.py',
                'chess/play.py','chess/camera_video.py', 'chess/benchmark.py', 'chess/vision.py', 'chess/doctor.py', 'chess/geometry.py', 'chess/calibrate.py', 'chess/calibrate.sh', 'chess/camera_calibration.py', 'chess/calibration_diagram.py', 'chess/calibration_preview.py']
            for name in names:
                if '..' in Path(name).parts or name.startswith('/') or '\\' in name:
                    raise ValueError('Unexpected archive name')
                if not release:
                    files[name]=(ROOT.parent/name).read_bytes().replace(b'\r\n',b'\n')
                elif name.startswith(('chess/','tests/')) or name == 'SHA256SUMS':
                    if name in ('chess/camera.json','chess/intrinsics.json','chess/engine.json','chess/chess.engine'):
                        raise ValueError('Calibration/engine files excluded')
                    files[name]=z.read(name)
        with client.open_sftp() as s:
            s.get_channel().settimeout(120)
            with s.open(base+'/SHA256SUMS','rb') as f:
                old = {b:a for a,b in (row.split('  ',1) for row in f.read().decode().splitlines())}
            for name,data in files.items():
                if name == 'SHA256SUMS':
                    continue
                sha=hashlib.sha256(data).hexdigest()
                if old.get(name)==sha and name not in ('chess/jetson.sh','chess/build_engine.py',
                         'chess/play.py','chess/camera_video.py','chess/benchmark.py','chess/vision.py','chess/doctor.py','chess/geometry.py','chess/calibrate.py', 'chess/calibrate.sh', 'chess/camera_calibration.py', 'chess/calibration_diagram.py', 'chess/calibration_preview.py'):
                    continue
                dest=base+'/'+name
                if name=='chess/settings.json':
                    with s.open(dest,'rb') as f:
                        if hashlib.sha256(f.read()).hexdigest()!=old[name]:
                            raise ValueError('Preserve edited settings on board')
                s.putfo(io.BytesIO(data),dest+'.upload')
                s.chmod(dest+'.upload',0o755 if name.endswith('.sh') else 0o644)
                s.posix_rename(dest+'.upload',dest)
                report('Updated '+name)
            if release:
                s.putfo(io.BytesIO(files['SHA256SUMS']),base+'/SHA256SUMS.upload')
                s.posix_rename(base+'/SHA256SUMS.upload',base+'/SHA256SUMS')
                s.put(str(archive),base+'/chess_jetson.zip.upload')
                s.posix_rename(base+'/chess_jetson.zip.upload',base+'/chess_jetson.zip')
        if release:
            sha=hashlib.sha256(archive.read_bytes()).hexdigest()
            remote(client,prefix+"echo '"+sha+"  chess_jetson.zip' | sha256sum -c -\nsha256sum -c SHA256SUMS --quiet")
    def command(label, body):
        report('Starting '+label)
        result=remote(client,prefix+body,False)
        report('Result '+label+' exit='+str(result))
        return result
    menu = {
        'build': 'bash chess/jetson.sh install 2>&1 | tee install.log',
        'small': 'bash chess/jetson.sh build --workspace 256 2>&1 | tee build-small.log',
        'test': 'bash chess/jetson.sh test 2>&1 | tee tests.log',
        'doctor': 'bash chess/jetson.sh doctor && python3 -B chess/build_engine.py --current',
        'camera': 'ls -l /dev/video* || :; lsusb || :; if test -c /dev/video0 && ! fuser /dev/video0 >/dev/null 2>&1; then timeout 60 python3 -B chess/vision.py --camera 0 --detect-only; else echo "Camera absent or busy"; exit 3; fi',
        'info': 'free -h; df -h .; ls -lh chess/*.engine; head -1 /etc/nv_tegra_release; ls /dev/video* || :',
        'teams': 'bash chess/red.sh --trips 1 && bash chess/white.sh --trips 1',
    }
    signal = ROOT / 'tmp' / 'deploy-step.txt'
    seen=signal.stat().st_mtime_ns if signal.exists() else 0
    sync(False)
    command('build', menu['build'])
    report('Ready for validation. Keep this window open. Ctrl+C disconnects.')
    until=time.monotonic()+3600
    while time.monotonic()<until:
        time.sleep(1)
        if not client.get_transport().is_active():
            raise ConnectionError('SSH disconnected')
        if not signal.exists() or signal.stat().st_mtime_ns<=seen:
            continue
        seen=signal.stat().st_mtime_ns
        step=signal.read_text(encoding='utf8').strip()
        if step=='finish':
            report('Closing deployment session')
            return
        if step=='release':
            sync(True)
            report('Result release exit=0')
        elif step=='runtime':
            sync(False)
            report('Result runtime exit=0')
        elif step in menu:
            command(step, menu[step])
    report('Deployment window expired')


def main():
    global LOG
    parser = argparse.ArgumentParser()
    parser.add_argument('host')
    parser.add_argument('--resume', action='store_true')
    args = parser.parse_args()
    LOG.parent.mkdir(exist_ok=True)
    LOG.write_text('', encoding='utf8')
    with paramiko.SSHClient() as client:
        client.load_host_keys(str(Path.home()/'.ssh'/'known_hosts'))
        if args.host not in client.get_host_keys():
            raise ValueError('No trusted SSH host key for this board')
        if not sys.stdin.isatty():
            raise RuntimeError('Run in an interactive terminal')
        report('SSH login required for jetson@'+args.host)
        for attempt in range(2):
            try:
                client.connect(args.host, username='jetson', password=getpass('SSH password (hidden): '),
                               allow_agent=False, look_for_keys=False, timeout=10, auth_timeout=15)
                break
            except paramiko.AuthenticationException:
                client.close()
                if attempt:
                    raise
                report('Login failed. Check the account password.')
        client.get_transport().set_keepalive(15)
        if args.resume:
            resume(client)
        else:
            deploy(client)


if __name__ == '__main__':
    try:
        main()
    except (Exception, KeyboardInterrupt) as exc:
        report('STOPPED '+type(exc).__name__+': '+str(exc))
        sys.exit(1)
