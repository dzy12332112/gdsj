"""Linux PTY regression tests. No ROS, display, serial devices or motors."""
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time
import unittest
import uuid


@unittest.skipUnless(sys.platform.startswith('linux'), 'requires Linux /proc and PTYs')
class SessionExit(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        src = Path(__file__).resolve().parents[1]
        scripts = self.root / 'src/omni_navigation/scripts'
        scripts.mkdir(parents=True)
        (self.root / 'devel').mkdir()
        (self.root / 'devel/setup.bash').write_text('export ROS_DISTRO=noetic\n')
        for name in ('map.sh', 'mapping_key.sh', 'nav.sh', 'src/omni_navigation/scripts/mapping_replace.py'):
            shutil.copy(src / name, self.root / name)
        (scripts / 'mapping_status.py').write_text('')
        for name, body in {
            'xset': 'exit 0',
            'fuser': 'exit 1',
            'rosnode': 'if test -f driver && ! test -f starting; then echo /slam_gmapping; echo /navigation; fi',
            'rviz': 'echo $$ >view; exec sleep 30',
            'rostopic': 'echo $$ >status; exec sleep 30',
            'run.sh': """
case "$1" in
  key) touch keyboard; exec sleep 30 ;;
  cancel) touch cancelled ;;
  save) test ! -f fail || exit 1; echo ok >"$MAP"; echo ok >"${MAP%.yaml}.pgm"; touch saved ;;
  *) setsid bash -c 'trap "" TERM; echo $$ >orphan; exec sleep 30' &
     trap 'touch closing; sleep .6; exit' TERM
     echo $$ >driver
     while :; do sleep .1; done ;;
esac"""
        }.items():
            path = self.root / name
            path.write_text('#!/bin/bash\n' + body + '\n')
            path.chmod(0o755)

    def wait_file(self, name):
        for _ in range(200):
            if (self.root / name).exists():
                return
            time.sleep(.05)
        self.fail('missing ' + name + ': ' + self.output())

    def output(self):
        import select
        data = b''
        while select.select([self.fd], [], [], .05)[0]:
            try:
                chunk = os.read(self.fd, 4096)
            except OSError:
                break
            if not chunk:
                break
            data += chunk
        return data.decode(errors='replace')

    def interrupt(self, *args, ready=None, attached=False):
        import pty
        pid, self.fd = pty.fork()
        if not pid:
            os.chdir(str(self.root))
            os.execve('/bin/bash', ['bash'] + list(args),
                      dict(PATH=str(self.root) + ':/usr/bin:/bin', DISPLAY=':0', HOME=str(self.root)))
        self.addCleanup(os.close, self.fd)
        self.wait_file(ready or ('keyboard' if args[0] == 'map.sh' else 'status'))
        if not attached:
            self.wait_file('orphan')
        os.write(self.fd, b'\x03')
        if not attached:
            self.wait_file('closing')
        for _ in range(4):
            os.write(self.fd, b'\x03')
            time.sleep(.1)
        for _ in range(200):
            if os.waitpid(pid, os.WNOHANG)[0]:
                break
            time.sleep(.05)
        else:
            self.fail('shutdown timed out: ' + self.output())
        output = self.output()
        self.assertNotIn('Traceback', output)
        names = ('view', 'status') if attached else ('driver', 'orphan', 'view', 'status')
        for name in names:
            path = self.root / name
            if path.exists():
                stat = Path('/proc') / path.read_text().strip() / 'stat'
                self.assertTrue(not stat.exists() or stat.read_text().split()[2] == 'Z', output)

    def test_mapping(self):
        self.interrupt('map.sh', '--no-rviz')
        self.assertTrue((self.root / 'saved').exists())

    def test_failed_save(self):
        (self.root / 'fail').touch()
        self.interrupt('map.sh', '--no-rviz')
        self.assertFalse((self.root / 'saved').exists())

    def test_mapping_startup(self):
        (self.root / 'starting').touch()
        self.interrupt('map.sh', '--no-rviz', ready='driver')

    def test_amcl_startup(self):
        (self.root / 'starting').touch()
        self.interrupt('nav.sh', '--amcl', ready='driver')

    def test_reattach(self):
        (self.root / 'logs').mkdir()
        (self.root / 'driver').touch()
        session = self.root / 'logs/navigation.session'
        old = subprocess.Popen(['sleep', '30'], env={
            'OMNI_NAV_SESSION': str(self.root) + '/nav/123',
            'OMNI_RUN_ID': str(uuid.uuid4())})
        try:
            session.write_text('%d 123 nav\n' % old.pid)
            self.interrupt('nav.sh', attached=True)
            self.assertIsNone(old.poll())
            self.assertTrue(session.exists())
        finally:
            old.terminate()
            old.wait()

    def test_navigation(self):
        other = subprocess.Popen(['sleep','30'], env={'OMNI_RUN_ID': str(uuid.uuid4())})
        try:
            self.interrupt('nav.sh')
            self.assertIsNone(other.poll())
            self.assertTrue((self.root / 'cancelled').exists())
            self.assertFalse((self.root / 'logs/navigation.session').exists())
        finally:
            other.terminate()
            other.wait()


if __name__ == '__main__':
    unittest.main()
