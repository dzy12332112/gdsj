import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from contextlib import redirect_stdout
import batch_lift80 as batch
from tests.test_lift80 import Fake


class PortAB(Fake):
    def readline(self):
        ab=self.cmd and self.cmd[0] in ('M1A','M1B')
        if ab:
            saved=self.cmd
            self.cmd=['L600','1','100' if int(saved[1])>0 else '-100']
        buf=super().readline().replace(b'fw=full1',b'fw=full1,m1raw=0')
        if ab:
            self.cmd=saved
            if self.n<=12:
                a,b=buf.split(b'M1=')
                buf=a+b'M1='+str(int(saved[1])).encode()+b'/'+b.split(b'/',1)[1]
        return buf


class TestBatch(unittest.TestCase):
    def test_no_mixed_batch_on_v9(self):
        class Closed(PortAB):
            def readline(self):
                return super().readline().replace(b'gcal=2',b'gcal=3,m2rev=9').replace(b'lift=1',b'lift=0')
        port=Closed()
        with tempfile.TemporaryDirectory() as tmp, self.assertRaisesRegex(RuntimeError,'legacy PWM'):
            batch.run(Path(tmp),port)
        self.assertEqual(port.writes,[])

    @patch('cal3.time.sleep')
    def test_loss_during_pulse(self,*args):
        class Drop(PortAB):
            def readline(self):
                buf=super().readline()
                if self.t>=2000:
                    return buf.replace(b'imu=2',b'imu=3,why=3')
                return buf
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()), patch.object(
                batch,'plan',return_value=[('p400',1,80),('p600',2,-80),('M1A0',1,250)]):
            batch.run(Path(tmp),Drop())
            self.assertEqual((Path(tmp)/'results.jsonl').read_text().count('"status": "ok"'),3)

    @patch('batch_lift80.os.fsync')
    @patch('cal3.time.sleep')
    def test_resume(self,*args):
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
            root=Path(tmp)
            port=PortAB()
            batch.run(root,port)
            rows=[json.loads(x) for x in (root/'results.jsonl').read_text().splitlines()]
            self.assertEqual(len(rows),400)
            self.assertTrue(all(r['status']=='ok' for r in rows))
            n=len(port.writes)
            batch.run(root,port)
            self.assertEqual(len(port.writes),n)

    @patch('cal3.time.sleep')
    def test_stall(self,*args):
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
            port=PortAB(True)
            batch.run(Path(tmp),port)
            self.assertEqual([b for b in port.writes if b!=batch.ZERO],
                             [b'LIFT,%d,+080\n'%m for m in (1,2,3)])
            port.writes.clear()
            batch.run(Path(tmp),port)
            self.assertEqual(port.writes,[])
            batch.run(Path(tmp),port,retry_start=True)
            self.assertEqual([b for b in port.writes if b!=batch.ZERO],
                             [b'LIFT,%d,+080\n'%m for m in (1,2,3)])
