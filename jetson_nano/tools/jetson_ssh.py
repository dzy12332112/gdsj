"""Use the local Jetson SSH identity for the Windows transfer tools."""
from getpass import getpass
from pathlib import Path
import sys

import paramiko


def connect_jetson(client, host, *, password_attempts=1):
    ssh = Path.home() / '.ssh'
    config = ssh / 'config'
    options = paramiko.SSHConfig.from_path(str(config)).lookup(host) if config.is_file() else {}
    hostname = options.get('hostname', host)
    client.load_host_keys(str(ssh / 'known_hosts'))
    if hostname not in client.get_host_keys():
        raise ValueError('No trusted SSH host key for ' + hostname)

    target = dict(hostname=hostname, username='jetson', timeout=10, auth_timeout=15)
    keys = options.get('identityfile')
    use_defaults = options.get('identitiesonly', 'no').lower() != 'yes'
    try:
        client.connect(**target, key_filename=keys, allow_agent=use_defaults,
                       look_for_keys=use_defaults)
        return
    except paramiko.SSHException as exc:
        client.close()
        if not isinstance(exc, paramiko.AuthenticationException) and 'No authentication methods' not in str(exc):
            raise
        if options.get('batchmode', 'no').lower() == 'yes' or not sys.stdin.isatty():
            raise

    # Interactive fallback for installations without a working SSH identity.
    for attempt in range(password_attempts):
        try:
            client.connect(**target, password=getpass('Jetson SSH 密码（输入不显示）: '),
                           allow_agent=False, look_for_keys=False)
            return
        except paramiko.AuthenticationException:
            client.close()
            if attempt + 1 == password_attempts:
                raise
