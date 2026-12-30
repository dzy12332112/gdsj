"""Open the calibration guide already installed on Jetson via SSH."""
import argparse
import re
import subprocess


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('host', nargs='?', default='10.253.222.195')
    parser.add_argument('--camera', type=int, default=0)
    args = parser.parse_args()
    if not re.fullmatch(r'[a-zA-Z0-9][a-zA-Z0-9.-]*', args.host):
        parser.error('Invalid host')
    command = 'cd ~/omni_chess && exec bash chess/calibrate.sh --camera %d' % args.camera
    print('连接 jetson@%s，请在本窗口输入 SSH 密码，输入时不显示字符。' % args.host, flush=True)
    return subprocess.call(['ssh', '-X', '-tt', '-o', 'StrictHostKeyChecking=yes',
                            '-o', 'ConnectTimeout=10', 'jetson@'+args.host, command])


if __name__ == '__main__':
    raise SystemExit(main())
