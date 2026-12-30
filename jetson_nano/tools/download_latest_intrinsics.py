from pathlib import Path
import paramiko
if __package__:
    from .jetson_ssh import connect_jetson
else:
    from jetson_ssh import connect_jetson
host='10.253.222.195'; out=Path.home()/'AppData/Local/Temp/jetson_latest_intrinsics'; out.mkdir(parents=True,exist_ok=True)
client=paramiko.SSHClient()
try:
 connect_jetson(client, host)
 with client.open_sftp() as s:
  remote='/home/jetson/omni_chess/chess/captures/guided-eu0m21lm'
  names=sorted(x for x in s.listdir(remote) if x.startswith('lens-') and x.endswith('.png'))
  for name in names: s.get(remote+'/'+name,str(out/name))
  print(str(out)); print('downloaded',len(names))
finally: client.close()
