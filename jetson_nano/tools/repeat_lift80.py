"""Repeat the M1 reverse interval without overwriting the original sweep."""
import argparse
from pathlib import Path
import lift80

POINTS = [(1,-d) for d in range(150,301,25)]

def repeat(port, root):
    original = lift80.PLAN
    try:
        lift80.PLAN = POINTS
        for n in (1, 2):
            lift80.run(root/('repeat%d'%n),port)
    finally:
        lift80.PLAN = original

if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('--lifted-ready', required=True)
    args = p.parse_args()
    import serial
    with serial.Serial(args.lifted_ready,115200,timeout=.15,write_timeout=.1,exclusive=True) as port:
        repeat(port,Path(__file__).resolve().parents[1]/'calibration/lift80')
