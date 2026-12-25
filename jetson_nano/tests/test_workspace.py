"""Check launch resources in the Catkin source tree without a ROS installation."""
import re
import unittest
from pathlib import Path
from xml.etree import ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT/'src'


class WorkspaceTests(unittest.TestCase):
    def test_launch_package_paths_and_nodes(self):
        for pkg in ('omni_chassis', 'omni_keyboard', 'omni_navigation'):
            folder = SRC/pkg
            package = ET.parse(str(folder/'package.xml'))
            self.assertEqual(package.findtext('name'), pkg)
            cmake = (folder/'CMakeLists.txt').read_text(encoding='utf8')
            self.assertIn('project(%s)' % pkg, cmake)
            for path in (folder/'launch').glob('*.launch'):
                content = path.read_text(encoding='utf8')
                for name, resource in re.findall(r'\$\(find (omni_\w+)\)/([\w./-]+)', content):
                    self.assertTrue((SRC/name/resource).is_file(), resource)
                    if name != pkg:
                        self.assertIn(name, [d.text for d in package.findall('exec_depend')])
                for node in ET.fromstring(content).iter('node'):
                    name = node.get('pkg')
                    if name.startswith('omni_'):
                        self.assertTrue((SRC/name/'scripts'/node.get('type')).is_file())

    def test_map_selector_uses_navigation_package(self):
        import sys
        import os
        import subprocess
        import importlib.util
        if not importlib.util.find_spec('yaml'):
            self.skipTest('PyYAML not installed')
        nav = SRC/'omni_navigation'
        result = subprocess.check_output([sys.executable, '-B', str(nav/'scripts/nav_map.py'), '--list'],
                                         cwd=ROOT.parent, env=dict(os.environ, MAP='')).decode('utf8')
        paths = [Path(line) for line in result.splitlines()]
        self.assertEqual(set(paths), set((nav/'maps').glob('room_*.yaml')) |
                         set((nav/'maps').glob('site.yaml')))
        self.assertEqual(paths, sorted(paths, key=lambda p: (p.stat().st_mtime,p), reverse=True))
