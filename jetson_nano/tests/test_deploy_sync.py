"""Exercise same-board deployment without opening a network connection."""
import io
import json
import stat
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from tools import deploy_chess as sync


class Board:
    def __init__(self, files):
        self.files = {sync.BASE + '/' + k: v for k, v in files.items()}
        self.files[sync.BASE + '/SHA256SUMS'] = ''.join(
            '%s  %s\n' % (sync.digest(v), k) for k, v in sorted(files.items())).encode()
        self.modes = {}
        self.uploads = []

    def lstat(self, path):
        if path not in self.files:
            raise FileNotFoundError(path)
        return SimpleNamespace(st_mode=stat.S_IFREG | self.modes.get(path, 0o644),
                               st_size=len(self.files[path]))

    def open(self, path, mode):
        return io.BytesIO(self.files[path])

    def putfo(self, f, path):
        self.uploads.append(path)
        self.files[path] = f.read()

    def chmod(self, path, mode):
        self.modes[path] = mode

    def posix_rename(self, src, dest):
        self.files[dest] = self.files.pop(src)
        self.modes[dest] = self.modes.pop(src)

    def remove(self, path):
        if path not in self.files:
            raise FileNotFoundError(path)
        del self.files[path]

    def normalize(self, path):
        return path

    stat = normalize


class SyncTests(unittest.TestCase):
    def setUp(self):
        self.node = 'src/omni_chassis/scripts/chassis_node.py'
        self.profile = {'body_radius': .212, 'measured': True,
                        'race': {'measured': True, 'side_rod_length': 0., 'travel_speed': .7}}
        self.files = {self.node: b'old', sync.SETTINGS: json.dumps(self.profile).encode()}
        self.board = Board(self.files)

    def test_partial_update_cannot_revert_measurements(self):
        for fields in ({'measured': False}, {'body_radius': .170},
                       {'race': dict(self.profile['race'], measured=False)},
                       {'race': dict(self.profile['race'], travel_speed=.6)}):
            data = json.dumps(dict(self.profile, **fields)).encode()
            with self.assertRaisesRegex(ValueError, 'Vehicle mismatch'):
                sync.sync_files(self.board, {self.node: b'new', sync.SETTINGS: data})
            self.assertFalse(self.board.uploads)
        with self.assertRaisesRegex(ValueError, 'measured'):
            sync.check_vehicle(json.dumps(dict(self.profile, measured=False)).encode(),
                               self.files[sync.SETTINGS])

    def test_verify_and_second_sync_do_not_write(self):
        update = {self.node: b'new', sync.SETTINGS: json.dumps(dict(self.profile, own_weight=.6)).encode()}
        with self.assertRaisesRegex(ValueError, 'Out of sync'):
            sync.sync_files(self.board, update, verify=True)
        self.assertFalse(self.board.uploads)
        sync.sync_files(self.board, update)
        self.assertEqual(self.board.modes[sync.BASE+'/'+self.node], 0o755)
        self.board.uploads.clear()
        for verify in (False, True):
            self.assertEqual(sync.sync_files(self.board, update, verify), ([], []))
        self.assertFalse(self.board.uploads)

    def test_stale_manifest_cannot_hide_manual_edit(self):
        self.board.files[sync.BASE+'/'+self.node] = b'board-only change'
        with self.assertRaisesRegex(ValueError, 'Board edits'):
            sync.sync_files(self.board, self.files)
        self.assertFalse(self.board.uploads)

    def test_missing_manifest_does_not_start_an_update(self):
        self.board.remove(sync.BASE+'/SHA256SUMS')
        with self.assertRaisesRegex(ValueError, 'SHA256SUMS'):
            sync.sync_files(self.board, self.files)
        self.assertFalse(self.board.uploads)

    def test_staging_failure_leaves_old_files_and_manifest(self):
        before = self.board.files.copy()
        put = self.board.putfo
        def interrupted(f, name):
            if '/SHA256SUMS.' in name:
                raise IOError('interrupted')
            put(f, name)
        self.board.putfo = interrupted
        with self.assertRaisesRegex(IOError, 'interrupted'):
            sync.sync_files(self.board, {self.node: b'changed'})
        self.assertEqual(self.board.files, before)

    def test_repair_permissions_even_without_content_changes(self):
        self.assertEqual(sync.sync_files(self.board, self.files), ([], [self.node]))
        self.assertEqual(sync.sync_files(self.board, self.files, verify=True), ([], []))

    def test_runtime_allowlist_and_new_vehicle(self):
        names = sync.runtime_names()
        for name in (self.node, 'chess/match.py', 'chess/ros_bridge.py', 'chess/servo.py',
                     'chess/strategy.py', 'tools/jetson_monitor.py', 'run.sh', sync.SETTINGS):
            self.assertIn(name, names)
        self.assertFalse(any('/maps/' in n or '/tmp/' in n or '/output/' in n
                             or 'mujoco_rl' in n for n in names))
        for name in ('camera.json', 'intrinsics.json', 'engine.json', 'chess.engine',
                     'chess.onnx', 'model.json'):
            self.assertNotIn('chess/'+name, names)
        cfg = json.loads(sync.workspace_files()[sync.SETTINGS])
        self.assertIs(cfg['measured'], True)
        self.assertIs(cfg['race']['measured'], True)
        fresh = json.loads(sync.package.content(sync.SETTINGS))
        self.assertIs(fresh['measured'], False)
        self.assertIs(fresh['race']['measured'], False)

    def test_release_does_not_apply_new_vehicle_defaults(self):
        with patch.object(sync.package, 'package') as rebuild, \
                patch.object(sync.zipfile, 'ZipFile') as archive:
            archive.return_value.__enter__.return_value.read.side_effect = lambda name: b'{}'
            files = sync.workspace_files(release=True)
        rebuild.assert_called_once_with()
        self.assertEqual(files[sync.SETTINGS], sync.workspace_files()[sync.SETTINGS])
