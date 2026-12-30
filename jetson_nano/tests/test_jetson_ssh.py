import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

import paramiko

from tools.jetson_ssh import connect_jetson


class JetsonSSHTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        home = Path(tmp.name)
        for p in (patch.object(Path, 'home', return_value=home),
                  patch.dict(os.environ, HOME=str(home), USERPROFILE=str(home))):
            p.start()
            self.addCleanup(p.stop)
        ssh = home / '.ssh'
        ssh.mkdir()
        (ssh / 'known_hosts').touch()
        self.key = ssh / 'board_key'
        self.key.touch()
        (ssh / 'config').write_text(
            'Host jetson board.test\n'
            '  HostName board.test\n'
            '  IdentityFile ~/.ssh/board_key\n'
            '  BatchMode yes\n'
            '  IdentitiesOnly yes\n'
        )
        self.client = Mock()
        self.client.get_host_keys.return_value = {'board.test': {'ssh-ed25519': Mock()}}

    def test_uses_configured_key_without_password(self):
        connect_jetson(self.client, 'jetson')
        self.client.connect.assert_called_once()
        options = self.client.connect.call_args.kwargs
        self.assertEqual(options['hostname'], 'board.test')
        self.assertEqual(options['username'], 'jetson')
        self.assertIsNone(options.get('password'))
        self.assertFalse(options['look_for_keys'])
        self.assertFalse(options['allow_agent'])
        keys = options['key_filename']
        if isinstance(keys, (str, Path)):
            keys = [keys]
        self.assertEqual(Path(keys[0]), self.key)

    def test_rejects_unknown_host_before_connecting(self):
        with self.assertRaises(ValueError):
            connect_jetson(self.client, 'unknown.test')
        self.client.connect.assert_not_called()

    def test_batch_mode_never_prompts_when_key_is_rejected(self):
        self.client.connect.side_effect = paramiko.AuthenticationException('rejected')
        with patch('tools.jetson_ssh.sys.stdin.isatty', return_value=True), \
                patch('tools.jetson_ssh.getpass') as prompt:
            with self.assertRaises(paramiko.AuthenticationException):
                connect_jetson(self.client, 'board.test')
            prompt.assert_not_called()
        self.client.connect.assert_called_once()
