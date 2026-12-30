from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest
from tools.camera_files import download, install


class Local:
    def __init__(self, root):
        self.root = root

    def chdir(self, path):
        pass

    def open(self, name, mode):
        return (self.root/name).open(mode)

    def posix_rename(self, src, dest):
        (self.root/src).replace(self.root/dest)

    def listdir_attr(self):
        return [SimpleNamespace(filename=p.name, st_mode=p.stat().st_mode, st_size=p.stat().st_size)
                for p in self.root.iterdir()]


class TransferTests(unittest.TestCase):
    def test_install_twice(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root/'calibrate.py').write_bytes(b'def open_camera():\n    return stream\n')
            (root/'vision.py').write_bytes(b'if True:\n            for box, text in labels:\n                pass\n')
            install(Local(root))
            install(Local(root))
            self.assertEqual((root/'calibrate.py').read_text().count('from camera_recording'), 1)
            self.assertEqual((root/'vision.py').read_text().count('raw.copy()'), 1)

    def test_skip_partial_and_interrupted(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            folder = root/'pc'
            remote = Local(root)
            name = '20261230-123456-123456abcdef-00001.avi'
            (root/name).write_bytes(b'video')
            (root/name.replace('.avi','.partial.avi')).touch()
            entries = remote.listdir_attr()
            for e in entries:
                e.st_size += 1
            remote.listdir_attr = lambda: entries
            with self.assertRaises(IOError):
                download(remote, folder)
            self.assertFalse((folder/name).exists())
            download(Local(root), folder)
            self.assertEqual(list(folder.iterdir()), [folder/name])
            remote = Local(root)
            remote.open = None
            download(remote, folder)
