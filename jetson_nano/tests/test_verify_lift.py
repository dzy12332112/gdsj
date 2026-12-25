from pathlib import Path
import shutil,tempfile,csv
from unittest.mock import patch
from tests.test_lift_batch import Port
from verify_lift import run

class PeakPort(Port):
    def readline(self):
        line=super().readline()
        pk=[0]*3
        if hasattr(self,'i'):
            pk[self.i]=self.peak+5
        return line.replace(b'lift=1,', b'lift=1,pk=%d/%d/%d,'%tuple(pk))

with tempfile.TemporaryDirectory() as tmp, patch('time.sleep'), patch('builtins.print'):
    root=Path(tmp)
    for name in ('lift_batch_v1','lift_extend_300'):
        (root/name).mkdir()
        shutil.copy(Path(__file__).parents[1]/'calibration'/name/'lift_summary.csv',root/name)
    old=Port()
    try: run(root,old)
    except RuntimeError as e: assert 'pk' in str(e)
    else: raise AssertionError('old firmware accepted')
    assert not old.commands
    port=PeakPort()
    port.peak=280
    result=run(root,port)
    assert len(result)==12 and len(port.commands)==12
    assert result==run(root,port) and len(port.commands)==12
    for (m,s,n),(d,v,p) in result.items():
        assert p==285 and v==280
        if n==2: assert abs(d-result[m,s,1][0])<=1
print('OK: 6 directions, two passes, peaks, old firmware rejection, resume')
