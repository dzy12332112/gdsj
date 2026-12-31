"""Build a portable, independently installable Catkin workspace using the standard library."""
import hashlib
import json
from pathlib import Path
import tempfile
import zipfile

ROOT = Path(__file__).resolve().parents[1]
ARTIFACT = ROOT/'chess/chess_jetson.zip'
CHESS = """
.gitignore README.md board.py build_engine.py calibrate.py calibrate.sh camera_calibration.py calibration_preview.py calibration_diagram.py compare.py contact.py doctor.py duel.py
export_model.py geometry.py jetson.sh match.py package_jetson.py pitch.pgm pitch.yaml compare_wings.py
new_car_optimization.md make_new_car_video.py output/new_car_mid.png output/new_car_simulation_4x.mp4
output/wing_comparison.csv output/wing_versus.csv output/wing_tolerance.csv output/wing_validation.csv
play.py red.sh reference.jpg replay.py replay.template ros_bridge.py servo.py benchmark.py camera_video.py camera_recording.py
settings.json sim_camera.py simulate.py strategy.py tactics.py vision.py wings.py white.sh chess.onnx model.json
output/replay.html output/pdf/board_A4.pdf output/placement_examples.png output/map_only.log output/matches.log
output/opening.log output/slip.log output/duel.log output/count_trigger.log output/comparison.log
output/previous_race.log output/vehicle_limits.log output/before_tactics.log
output/previous_match.log output/additional.log
""".split()


def manifest():
    yield 'run.sh'
    yield 'JETSON.md'
    monitor = ROOT/'tools/jetson_monitor.py'
    if monitor.is_file():
        yield monitor.relative_to(ROOT).as_posix()
    yield 'tests/__init__.py'
    for path in (ROOT/'tests').glob('test_chess*.py'):
        yield path.relative_to(ROOT).as_posix()
    for path in CHESS:
        yield 'chess/'+path
    for pkg in ('omni_chassis', 'omni_navigation', 'omni_keyboard'):
        root = ROOT/'src'/pkg
        for pattern in ('CMakeLists.txt', 'package.xml', 'scripts/*.py', 'config/*.yaml',
                        'launch/*.launch', 'rviz/*.rviz'):
            for path in root.glob(pattern):
                yield path.relative_to(ROOT).as_posix()


def content(name):
    path = ROOT/name
    data = path.read_bytes()
    if name == 'chess/settings.json':
        # A developer's local confirmation must never carry over to a new vehicle.
        cfg = json.loads(data.decode('utf8'))
        if cfg['measured'] is not False or cfg['race']['measured'] is not False:
            cfg['measured'] = False
            cfg['race']['measured'] = False
            data = (json.dumps(cfg, indent=2, allow_nan=False)+'\n').encode('utf8')
    if Path(name).suffix not in ('.onnx', '.pgm', '.jpg', '.png', '.pdf', '.mp4'):
        data = data.replace(b'\r\n', b'\n')
    return data


def executable(name):
    return name.endswith('.sh') or ('/scripts/' in name and name.endswith('.py'))


def write(archive, name, data):
    info = zipfile.ZipInfo(name)
    info.create_system = 3
    info.external_attr = (0o100755 if executable(name) else 0o100644) << 16
    archive.writestr(info, data, compress_type=zipfile.ZIP_DEFLATED)


def package(target=ARTIFACT):
    with tempfile.TemporaryDirectory(dir=str(target.parent)) as folder:
        temp = Path(folder)/target.name
        digests = []
        with zipfile.ZipFile(str(temp), 'w') as archive:
            for name in sorted(manifest()):
                data = content(name)
                write(archive, name, data)
                digests.append('%s  %s\n' % (hashlib.sha256(data).hexdigest(), name))
            write(archive, 'SHA256SUMS', ''.join(digests).encode('ascii'))
        with zipfile.ZipFile(str(temp)) as archive:
            bad = archive.testzip()
            if bad:
                raise IOError('Invalid archive entry: '+bad)
        temp.replace(target)
    print('%s (%d files + SHA256SUMS, %d bytes)' % (target, len(digests), target.stat().st_size))


if __name__ == '__main__':
    package()
