from pathlib import Path
import paramiko, getpass, hashlib, sys
root = Path(__file__).resolve().parents[1]/'chess'
host = '10.253.222.195'
log = root/'tmp'/'guide-sync.log'
log.parent.mkdir(exist_ok=True)
log.write_text('',encoding='utf8')
def report(msg):
    print(msg,flush=True)
    with log.open('a',encoding='utf8') as f:
        f.write(msg+'\n')
def run(cmd,expected=0):
    stdin,stdout,stderr=client.exec_command(cmd,timeout=35)
    stdin.channel.shutdown_write()
    result=stdout.read().decode('utf8','replace')+stderr.read().decode('utf8','replace')
    report(result)
    if stdout.channel.recv_exit_status()!=expected:
        raise RuntimeError('Remote check failed')
    return result
try:
    for attempt in range(3):
        client=paramiko.SSHClient()
        client.load_host_keys(str(Path.home()/'.ssh'/'known_hosts'))
        report('Jetson calibration upload | jetson@'+host+' | waiting for SSH password')
        try:
            client.connect(host,username='jetson',password=getpass.getpass('SSH password (hidden): '),allow_agent=False,look_for_keys=False,timeout=10,auth_timeout=15)
            break
        except paramiko.AuthenticationException:
            client.close()
            report('Login failed')
    else:
        raise RuntimeError('Check login')
    run('set -e; hostname; test "$(hostname)" = yahboom; cd ~/omni_chess/chess; ls geometry.py calibrate.py settings.json; ls /dev/video* || true')
    with client.open_sftp() as s:
        s.chdir('/home/jetson/omni_chess/chess')
        for name in ['camera_recording.py','calibrate.py','calibration_diagram.py', 'calibration_preview.py','camera_calibration.py','calibrate.sh']:
            data=(root/name).read_bytes().replace(b'\r\n',b'\n')
            tmp=name+'.calibration-upload'
            with s.open(tmp,'wb') as f:
                f.write(data)
            with s.open(tmp,'rb') as f:
                if f.read()!=data:
                    raise RuntimeError('Upload mismatch')
            s.chmod(tmp,0o755 if name.endswith('.sh') else 0o644)
            s.posix_rename(tmp,name)
            report('Verified '+name)
    run('cd ~/omni_chess && bash chess/calibrate.sh --help')
    result=run('cd ~/omni_chess && echo q | bash chess/calibrate.sh --no-preview',1)
    if '已取消' not in result:
        raise RuntimeError('Prompt check failed')
    import urllib.request
    run("""cd ~/omni_chess/chess && env -u PYTHONPATH OPENBLAS_CORETYPE=ARMV8 python3 -B - <<'PY'
import cv2, importlib.util
from camera_calibration import ROOT, saved_lens, settings
try:
    intr = saved_lens(settings()['image_size'], 0)
    print('Intrinsics OK:', intr['size'], intr['views'], 'views, RMS', intr['intrinsic_rms'])
except ValueError as exc:
    print('Intrinsics:', exc)
for folder in sorted((ROOT/'captures').glob('guided-*'), key=lambda d: d.stat().st_mtime, reverse=True)[:3]:
    print(folder.name, 'lens images', len(list(folder.glob('lens-*.png'))), 'mount frames',
          len(list(folder.glob('mount-*.png'))), 'check frames', len(list(folder.glob('check-*.png'))))
print('OpenCV', cv2.__version__, 'Tk available', bool(importlib.util.find_spec('tkinter')))
for line in cv2.getBuildInformation().splitlines():
    if any(tag in line for tag in ('GUI:', 'GTK+', 'QT:')):
        print(line)
PY""")
    if run("if fuser /dev/video0 >/dev/null 2>&1; then echo BUSY; else echo FREE; fi").strip()=='FREE':
        stdin,stdout,stderr=client.exec_command('cd ~/omni_chess && bash chess/calibrate.sh',timeout=20)
        try:
            for line in stdout:
                if line.startswith('http://'+host+':'):
                    url=line.strip()
                    opener=urllib.request.build_opener(urllib.request.ProxyHandler({}))
                    with opener.open(url,timeout=5) as page:
                        assert b'frame.jpg' in page.read()
                    for _ in range(3):
                        with opener.open(url+'frame.jpg',timeout=5) as frame:
                            data=frame.read()
                            assert data.startswith(b'\xff\xd8') and data.endswith(b'\xff\xd9')
                            report('Live JPEG verified, %d bytes' % len(data))
                    break
            else:
                report(stderr.read().decode('utf8','replace'))
                raise RuntimeError('No preview URL')
        finally:
            stdin.write('q\n')
            stdin.flush()
            stdin.channel.shutdown_write()
            if stdout.channel.recv_exit_status()!=1 or '已取消' not in stderr.read().decode('utf8','replace'):
                raise RuntimeError('Camera preview did not exit normally')
        if run('command -v xvfb-run || true').strip():
            run('cd ~/omni_chess && env -u PYTHONPATH OPENBLAS_CORETYPE=ARMV8 '
                'xvfb-run -a python3 -B -c \'import sys; sys.path.insert(0, "chess"); '
                'from calibration_preview import Preview; from calibrate import open_camera, settings; '
                'size=settings()["image_size"]; cam=open_camera(0, size); '
                'preview=Preview(cam, size, auto_window=True); '
                'preview.close(); cam.release(); assert preview.window; print("X11 OK")\'')
    report('READY - in Jetson terminal: cd ~/omni_chess && bash chess/calibrate.sh')
except Exception as exc:
    report(str(exc))
    sys.exit(1)
finally:
    client.close()
