"""Module search path for workspace-wide offline unittest discovery."""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
NAV = ROOT/'src/omni_navigation'
sys.path[:0] = [str(p) for p in (ROOT/'tools', NAV/'scripts', NAV/'test')]
