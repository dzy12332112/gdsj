"""Check or update a Jetson workspace over one host-key-checked SSH session."""
import argparse
import hashlib
import io
import json
from pathlib import Path
import shlex
import stat
import sys
import time
import uuid
import zipfile

import paramiko

if __package__:
    from .jetson_ssh import connect_jetson
else:
    from jetson_ssh import connect_jetson

ROOT = Path(__file__).resolve().parents[1] / 'chess'
LOG = ROOT / 'tmp' / 'jetson-deploy.log'

BASE = '/home/jetson/omni_chess'
SETTINGS = 'chess/settings.json'
sys.path.insert(0, str(ROOT))
import package_jetson as package

# These settings may be updated independently of the confirmed chassis.
STRATEGY = {
    'own_weight', 'confidence', 'seconds', 'rival_policy', 'collision_mode',
    'ignore_rival_lidar', 'aggressive_attack', 'attack_enabled', 'attack_after_s',
    'attack_remaining', 'attack_cooldown_s', 'clear_last_s', 'clear_opponent_threshold',
    'clear_friendly_cost', 'yield_s', 'patrol_interval_s', 'patrol_enabled',
    'new_car', 'centerline', 'simulation_image_size',
}


def runtime_names():
    # Use the same allowlist as packaging. Leave the ONNX and metadata paired.
    return sorted(n for n in package.manifest()
                  if not n.startswith('chess/output/')
                  and n not in ('chess/chess.onnx', 'chess/model.json'))


def workspace_files(release=False):
    if release:
        package.package()
        with zipfile.ZipFile(package.ARTIFACT) as z:
            files = {n: z.read(n) for n in package.manifest()}
    else:
        files = {n: package.content(n) for n in runtime_names()}
    # A new installation gets the sanitized ZIP. An existing board must
    # independently agree with the local vehicle before any upload.
    files[SETTINGS] = (ROOT/'settings.json').read_bytes().replace(b'\r\n', b'\n')
    return files


def check_vehicle(current, wanted):
    if current is None:
        raise ValueError('Missing board settings.json. Check the workspace and vehicle.')
    board, local = (json.loads(data.decode('utf8')) for data in (current, wanted))
    differences = []
    for prefix, a, b in [('', board, local), ('race.', board['race'], local['race'])]:
        if type(a.get('measured')) is not bool or type(b.get('measured')) is not bool:
            raise ValueError('Invalid ' + prefix + 'measured in settings.json')
        for key in sorted((set(a) | set(b)) - STRATEGY - {'race'}):
            if key not in a or key not in b or a[key] != b[key]:
                differences.append('%s%s (board=%r, local=%r)' % (prefix, key, a.get(key), b.get(key)))
    if differences:
        raise ValueError('Vehicle mismatch in settings.json. No files written. ' + ', '.join(differences))


def digest(data):
    return hashlib.sha256(data).hexdigest() if data is not None else None


def read_remote(sftp, path):
    try:
        info = sftp.lstat(path)
    except FileNotFoundError:
        return None, 0
    if not stat.S_ISREG(info.st_mode):
        raise ValueError('Expected regular file: ' + path)
    with sftp.open(path, 'rb') as f:
        if info.st_size > 262144:
            f.prefetch(info.st_size)
        return f.read(), info.st_mode


def sync_files(sftp, files, verify=False):
    """Check all conflicts before staging, then replace each file and the manifest last."""
    path = BASE + '/SHA256SUMS'
    manifest, _ = read_remote(sftp, path)
    if not manifest:
        raise ValueError('Missing or empty board SHA256SUMS. Check the installed workspace.')
    old = {}
    for row in manifest.decode('utf8').splitlines():
        sha, name = row.split('  ', 1)
        # A previous runtime scan accidentally enrolled room maps in the release.
        if not name.startswith('src/omni_navigation/maps/'):
            old[name] = sha
    updated = dict(old)
    changes, chmod, conflicts = {}, [], []
    for name, data in files.items():
        dest = BASE + '/' + name
        current, mode = read_remote(sftp, dest)
        if name == SETTINGS:
            check_vehicle(current, data)
        before, after = digest(current), digest(data)
        if before != after:
            if current is not None and old.get(name) != before:
                conflicts.append(name)
            changes[name] = before
        elif package.executable(name) and not mode & stat.S_IXUSR:
            chmod.append(name)
        updated[name] = after
    if conflicts:
        raise ValueError('Board edits detected. No files written. ' + ', '.join(conflicts))
    new_manifest = ''.join('%s  %s\n' % (updated[n], n) for n in sorted(updated)).encode('utf8')
    if new_manifest != manifest:
        changes['SHA256SUMS'] = digest(manifest)
    if verify and (changes or chmod):
        raise ValueError('Out of sync: ' + ', '.join(list(changes) + chmod))

    suffix = '.upload-' + uuid.uuid4().hex
    staged = {}
    try:
        for name in changes:
            dest = BASE + '/' + name
            parent = dest.rsplit('/', 1)[0]
            if sftp.normalize(parent) != parent:
                raise ValueError('Unexpected workspace path: ' + parent)
            try:
                sftp.stat(parent)
            except FileNotFoundError:
                sftp.mkdir(parent)
            tmp = staged[name] = dest + suffix
            data = new_manifest if name == 'SHA256SUMS' else files[name]
            sftp.putfo(io.BytesIO(data), tmp)
            sftp.chmod(tmp, 0o755 if package.executable(name) else 0o644)
            if read_remote(sftp, tmp)[0] != data:
                raise IOError('Upload verification failed: ' + name)
        for name, before in changes.items():
            if digest(read_remote(sftp, BASE + '/' + name)[0]) != before:
                raise ValueError('Board changed during upload: ' + name)
        for name in chmod:
            sftp.chmod(BASE + '/' + name, 0o755)
        for name in changes:
            sftp.posix_rename(staged[name], BASE + '/' + name)
            del staged[name]
    finally:
        for tmp in staged.values():
            try:
                sftp.remove(tmp)
            except FileNotFoundError:
                pass
    return list(changes), chmod


def sync_workspace(client, release=False, verify=False):
    prefix = 'cd ' + BASE + '\n'
    remote(client, prefix + 'test "$(hostname)" = yahboom && test "$(pwd -P)" = ' + BASE)
    files = workspace_files(release)
    with client.open_sftp() as s:
        s.get_channel().settimeout(120)
        changed, permissions = sync_files(s, files, verify)
        if release:
            archive = BASE + '/chess_jetson.zip'
            s.put(str(package.ARTIFACT), archive + '.upload')
            s.posix_rename(archive + '.upload', archive)
    for name in changed:
        report('Updated ' + name)
    for name in permissions:
        report('Restored executable mode: ' + name)
    if release:
        sha = digest(package.ARTIFACT.read_bytes())
        remote(client, prefix + "echo '" + sha + "  chess_jetson.zip' | sha256sum -c -")
    remote(client, prefix + 'sha256sum -c SHA256SUMS --quiet')
    report('Verified %d files, %d replacements, %d mode fixes' %
           (len(files), len(changed), len(permissions)))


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
    package.package()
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
    base = BASE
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
    sync_workspace(client)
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
            sync_workspace(client, release=True)
            report('Result release exit=0')
        elif step=='runtime':
            sync_workspace(client)
            report('Result runtime exit=0')
        elif step in menu:
            command(step, menu[step])
    report('Deployment window expired')


def main():
    global LOG
    parser = argparse.ArgumentParser()
    parser.add_argument('host')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--resume', action='store_true')
    mode.add_argument('--sync', action='store_true', help='Update the current workspace once, without launching ROS')
    mode.add_argument('--verify', action='store_true', help='Compare runtime files and permissions without writing to the board')
    args = parser.parse_args()
    LOG.parent.mkdir(exist_ok=True)
    report(time.strftime('%Y-%m-%d %H:%M:%S ') + ' '.join(sys.argv[1:]))
    with paramiko.SSHClient() as client:
        connect_jetson(client, args.host, password_attempts=2)
        client.get_transport().set_keepalive(15)
        if args.sync or args.verify:
            sync_workspace(client, verify=args.verify)
        elif args.resume:
            resume(client)
        else:
            deploy(client)


if __name__ == '__main__':
    try:
        main()
    except (Exception, KeyboardInterrupt) as exc:
        report('STOPPED '+type(exc).__name__+': '+str(exc))
        sys.exit(1)
