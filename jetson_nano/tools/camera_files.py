"""Windows launcher for a checked SSH connection to the existing chess installation."""
import argparse
from getpass import getpass
from pathlib import Path
import re
import stat
import time
import uuid

import paramiko

ROOT = Path(__file__).resolve().parents[1]
NAME = re.compile(r'[0-9]{8}-[0-9]{6}-[a-f0-9]{12}-[0-9]{5,}\.avi')


def download(sftp, folder):
    folder.mkdir(parents=True, exist_ok=True)
    try:
        sftp.chdir('/home/jetson/camera_recordings')
    except FileNotFoundError:
        print('Jetson 上还没有录像目录，请确认已安装录像功能并启动过摄像头。')
        return
    count = skipped = 0
    for entry in sorted(sftp.listdir_attr(), key=lambda e: e.filename):
        if not NAME.fullmatch(entry.filename) or not stat.S_ISREG(entry.st_mode):
            continue
        dest = folder / entry.filename
        if dest.exists() and dest.stat().st_size == entry.st_size:
            skipped += 1
            continue
        temp = dest.with_suffix('.part')
        print('下载', entry.filename, flush=True)
        with sftp.open(entry.filename, 'rb') as src, temp.open('wb') as out:
            while True:
                start = time.monotonic()
                data = src.read(65536)
                if not data:
                    break
                out.write(data)
                # Limit read traffic to 2 MiB/s even on wired connections.
                time.sleep(max(0, len(data)/2097152 - (time.monotonic()-start)))
        if not entry.st_size or temp.stat().st_size != entry.st_size:
            raise IOError('录像长度不符，请重新下载')
        temp.replace(dest)
        count += 1
    print('新增 %d 段，跳过 %d 段。正在写入的分段下次下载。' % (count, skipped))
    print(folder)


def install(sftp):
    sftp.chdir('/home/jetson/omni_chess/chess')
    changes = {}
    for name in ('camera_recording.py', 'vision.py', 'calibrate.py'):
        new = (ROOT/'chess'/name).read_bytes().replace(b'\r\n', b'\n')
        try:
            with sftp.open(name, 'rb') as src:
                old = src.read()
        except FileNotFoundError:
            if name != 'camera_recording.py':
                raise
            old = b''
        if old == new:
            continue
        if name == 'calibrate.py':
            begin = new.index(b'    try:\n        from camera_recording')
            end = new.index(b'\n\ndef read_frame', begin)
            if new[begin:end] in old:
                continue
            if old.count(b'    return stream\n') != 1:
                raise RuntimeError('相机入口版本不匹配，已停止安装')
            new = old.replace(b'    return stream\n', new[begin:end])
        elif name == 'vision.py':
            marker = b'\n            for box, text in labels:\n'
            if b'raw = raw.copy()' in old:
                continue
            if old.count(marker) != 1:
                raise RuntimeError('检测程序版本不匹配，已停止安装')
            new = old.replace(marker, b'\n            raw = raw.copy()'+marker)
        elif old:
            raise RuntimeError('已有不同版本的录像模块，已停止安装')
        compile(new, name, 'exec')
        changes[name] = new
    for name, data in changes.items():
        temp = name+'.'+uuid.uuid4().hex+'.tmp'
        with sftp.open(temp, 'wb') as f:
            f.write(data)
        with sftp.open(temp, 'rb') as f:
            if f.read() != data:
                raise IOError('上传校验失败')
        sftp.posix_rename(temp, name)
    print('安装完成，下次启动摄像头时自动录像。')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('host', nargs='?', default='10.253.222.195')
    parser.add_argument('--install', action='store_true')
    args = parser.parse_args()
    with paramiko.SSHClient() as client:
        client.load_host_keys(str(Path.home()/'.ssh'/'known_hosts'))
        opts = dict(hostname=args.host, username='jetson', timeout=8, auth_timeout=15)
        try:
            client.connect(**opts)
        except paramiko.SSHException as exc:
            if not isinstance(exc, paramiko.AuthenticationException) and 'No authentication methods' not in str(exc):
                raise
            client.close()
            client.connect(password=getpass('Jetson SSH 密码（输入不显示）: '),
                           allow_agent=False, look_for_keys=False, **opts)
        with client.open_sftp() as sftp:
            sftp.get_channel().settimeout(30)
            if args.install:
                install(sftp)
            else:
                download(sftp, ROOT/'camera_recordings')


if __name__ == '__main__':
    try:
        main()
    except Exception as exc:
        raise SystemExit('操作失败，请检查 Jetson 连接和 SSH 主机密钥。%s' % exc)

