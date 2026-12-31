"""One printed board, fixed lens settings and native resolution. No ROS or drive access."""
import argparse
import math
import sys
import time
from pathlib import Path

sys.path[:] = [p for p in sys.path if '/python2.7/' not in p]
import cv2
import numpy as np

from geometry import (CALIBRATION_MIN_VIEWS, ROOT, Camera, board_points, corners, fit_mount, intrinsics,
                      load, load_camera, save, settings)

MOUNT_FRONT_CM = 40


def axle_gap(cfg, front_m):
    """Keep the existing wheel-relative camera file format and projection math."""
    return round(front_m + cfg['bar_x'] - cfg['wheel_x'], 9)


def fit_front_mount(intr, samples, cfg, front_m, left=0.):
    data = fit_mount(intr, samples, cfg['wheel_x'], axle_gap(cfg, front_m), left)
    data.update(bar_x=cfg['bar_x'], front_gap=front_m)
    return data


def open_camera(index, size):
    stream = cv2.VideoCapture(index, cv2.CAP_V4L2)
    stream.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    stream.set(cv2.CAP_PROP_FRAME_WIDTH, size[0])
    stream.set(cv2.CAP_PROP_FRAME_HEIGHT, size[1])
    stream.set(cv2.CAP_PROP_FPS, 30)
    # Keep a few V4L2 buffers so grab() can advance without waiting for the
    # JPEG decoder. read_frame() drains these before decoding the newest one.
    stream.set(getattr(cv2, 'CAP_PROP_BUFFERSIZE', 38), 3)
    if not stream.isOpened():
        raise RuntimeError('Cannot open camera %s' % index)
    try:
        from camera_recording import RecordingCamera
        return RecordingCamera(stream, size)
    except Exception as exc:
        print('Recording unavailable:', exc, file=sys.stderr)
        return stream


def read_frame(stream, size):
    reader = (getattr(stream, 'read_latest', None)
              if type(stream).__name__ == 'RecordingCamera'
              else None)
    ok, frame = reader() if callable(reader) else stream.read()
    if not ok or frame is None:
        raise ValueError('Camera read failed')
    if tuple(frame.shape[1::-1]) != tuple(size):
        raise ValueError('Camera returned %dx%d, settings.json requires %dx%d. '
                         'Check the USB camera mode before calibrating.' %
                         (frame.shape[1], frame.shape[0], size[0], size[1]))
    return frame


def collect(args, size):
    samples = []
    if args.images:
        for path in args.images:
            frame = cv2.imread(path)
            if frame is None or list(frame.shape[1::-1]) != list(size):
                raise ValueError('Check image and resolution: '+path)
            p = corners(frame)
            if p is not None:
                samples.append(p)
            else:
                print('Skipped (need 9 x 6 internal corners):', path)
    else:
        stream = open_camera(args.camera, size)
        manual = args.mode == 'intrinsic'
        folder = ROOT/'captures'/time.strftime('%Y%m%d-%H%M%S')
        folder.mkdir(parents=True, exist_ok=True)
        try:
            for _ in range(6):
                read_frame(stream, size)
            if not args.headless:
                from camera_video import open_window
                open_window('Chess calibration', size)
            print('SPACE: save view, ENTER: fit, ESC: abort. Keep still for mount/check.')
            start = time.monotonic()
            while True:
                if args.headless and manual:
                    if input('Move board, ENTER to capture, q to fit: ').strip().lower() == 'q':
                        break
                raw = read_frame(stream, size)
                p = corners(raw)
                accept = not manual or args.headless
                if manual and args.headless and p is None:
                    print('Missing corners. Reposition the board and retry.')
                if not args.headless:
                    view = raw.copy()
                    if p is not None:
                        cv2.drawChessboardCorners(view, (9, 6), p.reshape(-1, 1, 2), True)
                    cv2.putText(view, '%d saved   %s' % (len(samples),
                                'SPACE / ENTER' if manual else 'hold still'), (20, 42),
                                cv2.FONT_HERSHEY_SIMPLEX, 1., (0, 160, 255), 2)
                    cv2.imshow('Chess calibration', view)
                    key = cv2.waitKey(10) & 255
                    if key == 27:
                        raise SystemExit('Cancelled')
                    if manual:
                        if key in (10, 13):
                            break
                        accept = key == 32
                if accept and p is not None:
                    samples.append(p)
                    cv2.imwrite(str(folder/('%03d.png' % len(samples))), raw)
                    print('Captured', len(samples), flush=True)
                if not manual:
                    if len(samples) >= CALIBRATION_MIN_VIEWS:
                        break
                    if time.monotonic()-start > 35:
                        cv2.imwrite(str(folder/'last.png'), raw)
                        raise ValueError('Timeout, inspect '+str(folder))
        finally:
            stream.release()
            if not args.headless:
                cv2.destroyAllWindows()
    if not samples:
        raise ValueError('No usable board frames')
    return np.asarray(samples)


def check(data, samples, gap, left):
    cam = Camera(data)
    world = board_points(data['wheel_x']+gap, left)
    errors = np.concatenate([cam.plane(p)-world[:, :2] for p in samples])
    mm = 1000*np.linalg.norm(errors, axis=1)
    return dict(gap=gap, left=left, mean_mm=float(mm.mean()),
                max_mm=float(mm.max()), bias_mm=(1000*errors.mean(axis=0)).tolist(),
                passed=bool(mm.max() <= 40 and mm.mean() <= 20))


def verified_range(data, cfg):
    if 'bar_x' in data and data['bar_x'] != cfg['bar_x']:
        raise ValueError('Changed front reference. Run mount and check again.')
    if data['size'] != cfg['image_size'] or data['wheel_x'] != cfg['wheel_x']:
        raise ValueError('Changed wheel reference or resolution. Calibrate again.')
    checks = data['checks']
    if (not checks or not all(t['passed'] for t in checks)
            or max(t['gap'] for t in checks)-data['gap'] < .05-1e-6):
        raise ValueError('Need one passing check at least 5 cm beyond calibration')
    return (cfg['wheel_x']+min([data['gap']]+[t['gap'] for t in checks]),
            cfg['wheel_x']+max(t['gap'] for t in checks)+.138)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['intrinsic', 'mount', 'check'])
    parser.add_argument('--camera', type=int, default=0)
    parser.add_argument('--images', nargs='+', help='original images, same resolution as live')
    distance = parser.add_mutually_exclusive_group()
    distance.add_argument('--gap', type=float, help='wheel axle to near grid edge, metres')
    distance.add_argument('--front-gap', type=float, help='pusher face to near grid edge, metres (mount default 0.40)')
    parser.add_argument('--left', type=float, default=0., help='board centre left of vehicle, metres')
    parser.add_argument('--headless', action='store_true')
    args = parser.parse_args()
    source = 'local'
    cfg = settings()
    if args.mode == 'check' and args.gap is None and args.front_gap is None:
        parser.error('Measure and supply --front-gap or --gap for check')
    front = MOUNT_FRONT_CM/100. if args.front_gap is None else args.front_gap
    gap = axle_gap(cfg, front) if args.gap is None else args.gap
    if not .02 <= gap <= 3 or (args.gap is None and front <= 0) or not math.isfinite(args.left):
        parser.error('Use metres for distances and --left')
    size = cfg['image_size']
    target = ROOT/('intrinsics.json' if args.mode == 'intrinsic' else 'camera.json')
    if args.mode != 'intrinsic':
        data = load(ROOT/'intrinsics.json') if args.mode == 'mount' else load_camera(cfg)
        if data.get('source', 'local') != source:
            parser.error('Use the same camera for every calibration step')
        if data['size'] != size or data.get('wheel_x', cfg['wheel_x']) != cfg['wheel_x']:
            parser.error('Resolution or wheel reference changed')
    if args.mode != 'intrinsic' and args.gap is None:
        print('Pusher face to near grid edge %.0f mm (wheel reference %.0f mm).' % (front*1000, gap*1000))
    samples = collect(args, size)
    if args.mode == 'intrinsic':
        data = intrinsics(samples, size)
        print('Used %d views, RMS %.3f px. Run mount next.' % (data['views'], data['intrinsic_rms']))
    elif args.mode == 'mount':
        if args.gap is None:
            data = fit_front_mount(data, samples, cfg, front, args.left)
        else:
            data = fit_mount(data, samples, cfg['wheel_x'], gap, args.left)
        print('camera base_link xyz (m)', data['center'])
        print('down %.2f deg, RMS %.3f px. Move board and run check.' %
              (data['down_deg'], data['mount_rms']))
    else:
        result = check(data, samples, gap, args.left)
        data['checks'] = [t for t in data['checks'] if (t['gap'], t['left']) != (gap, args.left)]
        data['checks'].append(result)
        print('Forward range from wheel %.0f..%.0f mm. Relaxed target mean <=20, max <=40 mm.' %
              (1000*gap+23, 1000*gap+138))
        print(result)
        print('Checked gaps (m):', [(t['gap'], t['left'], t['passed']) for t in data['checks']])
        print('Relaxed target margins (mm), mean %+.1f, max %+.1f. %s' %
              (20-result['mean_mm'], 40-result['max_mm'],
               'Check the next distance or run vision.py --verify-piece.' if result['passed']
               else 'Recheck board placement at the same gap.'))
    data['source'] = source
    save(target, data)
    print('Saved', target)
    if args.mode == 'check' and not result['passed']:
        raise SystemExit('Check failed. Check placement, repeat at same gap/left or recalibrate.')


if __name__ == '__main__':
    main()
