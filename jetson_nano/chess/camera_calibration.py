"""Interactive USB camera calibration on the Jetson. No ROS or drive access."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import select
import shutil
import sys
import tempfile
import time
from pathlib import Path

from calibrate import (ROOT, axle_gap, check, cv2, fit_front_mount, intrinsics, np, open_camera,
                       read_frame, save, settings, verified_range, corners)
from geometry import (CALIBRATION_COVERAGE, CALIBRATION_MIN_VIEWS, CALIBRATION_RMS_MAX,
                      load, load_camera, views_similar)
from calibration_preview import Preview

POSES = ('放在中间', '移到左上', '移到右上', '移到右下', '移到左下',
         '移回中间，靠近一点', '像开门一样把左边转向镜头', '换右边转向镜头',
         '把上边往镜头倾斜', '换下边往镜头倾斜', '拉远一点', '斜着靠近一点')
# Count the mount as one station. Keep 80 cm available for an independent
# measurement beyond even the farthest selectable mount.
CHECKS = tuple((cm, 0) for cm in range(10, 81, 10))
# 40 cm provides a stable PnP scale. The operator still visits 10, 20 and
# 30 cm first, then those samples are checked after the 40 cm fit.
MOUNT_CM = 40
MOUNT_CHOICES = (MOUNT_CM,)

# These are normalized image-space targets. Calibration has not solved the
# camera pose yet, so the hand-held guide must use the live image itself.
# The rectangle is a target area for the board centre, not a pixel-perfect
# outline of the checkerboard.
POSE_TARGETS = (
    (.50, .50, .42, .32),  # centre
    (.25, .25, .38, .29),  # upper left
    (.75, .25, .38, .29),  # upper right
    (.75, .75, .38, .29),  # lower right
    (.25, .75, .38, .29),  # lower left
    (.50, .50, .50, .38),  # closer
    (.50, .50, .42, .32),  # left edge towards camera
    (.50, .50, .42, .32),  # right edge towards camera
    (.50, .50, .42, .32),  # top edge towards camera
    (.50, .50, .42, .32),  # bottom edge towards camera
    (.50, .50, .30, .23),  # farther
    (.50, .50, .50, .38),  # diagonal closer
)


def board_metrics(points, size):
    """Return normalized board centre, extent and edge-length ratios."""
    p = np.asarray(points, dtype=float).reshape(6, 9, 2)
    width, height = float(size[0]), float(size[1])
    lo, hi = p.reshape(-1, 2).min(axis=0), p.reshape(-1, 2).max(axis=0)
    centre = ((lo+hi)/2) / (width, height)
    extent = (hi-lo) / (width, height)
    top = np.linalg.norm(p[0, 0]-p[0, -1])
    bottom = np.linalg.norm(p[-1, 0]-p[-1, -1])
    left = np.linalg.norm(p[0, 0]-p[-1, 0])
    right = np.linalg.norm(p[0, -1]-p[-1, -1])
    return dict(centre=centre, width=float(extent[0]), height=float(extent[1]),
                left_ratio=float(left/max(right, 1e-6)),
                top_ratio=float(top/max(bottom, 1e-6)))


def pose_box(index, size, reference_width=None):
    """Return the bounding box of the checkerboard guide outline."""
    outline = np.asarray(pose_outline(index, size, reference_width), dtype=float)
    lo, hi = outline.min(axis=0), outline.max(axis=0)
    return (float(lo[0]), float(lo[1]), float(hi[0]), float(hi[1]))


def pose_outline(index, size, reference_width=None):
    """Return a normalized quadrilateral showing where the board should be."""
    cx, cy, w, h = POSE_TARGETS[index]
    if reference_width:
        if index in (1, 2, 3, 4, 6, 7, 8, 9):
            w = max(.28, min(.58, reference_width*1.15))
        elif index in (5, 11):
            w = max(.32, min(.62, reference_width*1.20))
        elif index == 10:
            w = max(.18, min(.34, reference_width*.82))
    # The 9 x 6 inner-corner pattern spans 8 x 5 squares.  Convert that
    # physical 8:5 ratio into normalized image coordinates so the overlay
    # keeps the checkerboard shape on a 16:9 camera frame.
    h = w * float(size[0]) / float(size[1]) / (8.0 / 5.0)
    # Leave one square beyond the outer inner corners, plus a white margin.
    if index in (1, 2, 3, 4):
        factor = min(1., .34/w, .31/h)
        w, h = w*factor, h*factor
    tl, tr = [cx-w/2, cy-h/2], [cx+w/2, cy-h/2]
    br, bl = [cx+w/2, cy+h/2], [cx-w/2, cy+h/2]
    # Match the perspective cue in the placement sketch. The near edge is
    # longer, so the target is a trapezoid for the four tilt poses.
    if index == 6:  # left edge towards the camera
        tl[1] -= h*.10; bl[1] += h*.10
    elif index == 7:  # right edge towards the camera
        tr[1] -= h*.10; br[1] += h*.10
    elif index == 8:  # top edge towards the camera
        tl[0] -= w*.10; tr[0] += w*.10
    elif index == 9:  # bottom edge towards the camera
        bl[0] -= w*.10; br[0] += w*.10
    elif index == 11:  # diagonal approach
        tl[0] -= w*.08; tl[1] -= h*.06
        br[0] += w*.08; br[1] += h*.06
    return (tl, tr, br, bl)


def pose_check(index, points, size, reference_width=None):
    """Check the requested hand-held position before stability is considered."""
    if index is None or not 0 <= index < len(POSES):
        return True, ''
    metric = board_metrics(points, size)
    target = POSE_TARGETS[index]
    # Every pose has a centre target. This prevents a stable but unintended
    # view from being accepted merely because its corners are detectable.
    tolerance = .18
    dx, dy = metric['centre'][0]-target[0], metric['centre'][1]-target[1]
    if abs(dx) > tolerance or abs(dy) > tolerance:
        return False, '棋盘中心未进入画面目标框，请按提示移动。'
    if index == 5 and reference_width and metric['width'] < reference_width*1.02:
        return False, '棋盘还不够近，请再靠近一点。'
    if index == 10 and reference_width and metric['width'] > reference_width*.96:
        return False, '棋盘还不够远，请再拉远一点。'
    if index == 11:
        if reference_width and metric['width'] < reference_width*1.02:
            return False, '棋盘还不够近，请斜着靠近一点。'
        if max(metric['left_ratio'], 1/metric['left_ratio'],
               metric['top_ratio'], 1/metric['top_ratio']) < 1.02:
            return False, '请让棋盘斜着靠近镜头。'
    if index == 6 and metric['left_ratio'] < 1.02:
        return False, '请让棋盘左边更靠近镜头。'
    if index == 7 and metric['left_ratio'] > 1/1.02:
        return False, '请让棋盘右边更靠近镜头。'
    if index == 8 and metric['top_ratio'] < 1.02:
        return False, '请让棋盘上边更靠近镜头。'
    if index == 9 and metric['top_ratio'] > 1/1.02:
        return False, '请让棋盘下边更靠近镜头。'
    return True, ''


def placement(stream, *diagram):
    if isinstance(stream, Preview):
        stream.diagram = diagram
        if diagram[0] != 'hand':
            stream.set_guide(None)


def status(stream, stage, detail):
    print(detail, flush=True)
    if isinstance(stream, Preview):
        stream.stage, stream.detail = stage, detail


def busy(stream, message):
    if isinstance(stream, Preview):
        stream.show(message)


def prompt(message, options=None, stream=None):
    options = options or {'': '继续'}
    if isinstance(stream, Preview):
        if stream.window:
            print(message, flush=True)
            return stream.show(message, options)
        stream.show(message)
    labels = '，'.join((key or '回车')+' '+name for key, name in options.items())
    while True:
        answer = input(message + '（'+labels+'，q 退出）> ').strip().lower()
        if answer == 'q':
            raise KeyboardInterrupt
        if answer in options:
            return answer
        print('输入无效，请按提示操作。')


def drain(stream, size):
    # The popup continuously reads the single-buffer V4L2 stream. Discard
    # one pending exposure, retaining the cold-start flush for terminal use.
    live = isinstance(stream, Preview) and stream.window
    for _ in range(1 if live else 5):
        read_frame(stream, size)


def save_photo(path, frame):
    if not cv2.imwrite(str(path), frame):
        raise OSError('无法保存原图，请检查磁盘空间')


def capture(stream, size, folder, label, count):
    busy(stream, '正在采集 %d 帧，请大致保持棋盘和相机静止。' % count)
    drain(stream, size)
    samples = []
    # Overlap lossless PNG compression with subsequent exposures, and check
    # every write before reporting success or letting the operator retry.
    writes = []
    with ThreadPoolExecutor(max_workers=2) as pool:
        for i in range(count):
            busy(stream, "正在采集第 %d/%d 帧，请保持静止。" % (i+1, count))
            frame = read_frame(stream, size)
            p = corners(frame)
            if p is None:
                writes.append(pool.submit(save_photo, folder/'last.png', frame))
                break
            writes.append(pool.submit(save_photo, folder/('%s-%d.png' % (label, i)), frame))
            samples.append(p)
        for pending in writes:
            pending.result()
    if len(samples) != count:
        status(stream, '重拍', '没有看清全部 54 个角点。请让四边留白、避开反光，停稳再试。')
        return None
    return np.asarray(samples)


def manual_view(stream, size, views, pose, index, reference_width):
    """Read one requested view and reject it before it is written to disk."""
    _set_live_guide(stream, index, size, reference_width, None, False, 'MOVE')
    busy(stream, '按下拍摄后检查目标框、角点和视角重复性。')
    drain(stream, size)
    frame = read_frame(stream, size)
    p = corners(frame, stretch=False)
    if p is None:
        _set_live_guide(stream, index, size, reference_width, None, False, 'SHOW WHOLE BOARD')
        status(stream, '重拍', '没有看清全部 54 个角点。请让四边留白后再按拍摄。')
        return None
    position_ok, message = pose_check(index, p, size, reference_width)
    if not position_ok:
        _set_live_guide(stream, index, size, reference_width, p, False, 'MOVE INTO BOX')
        status(stream, '重拍', message)
        return None
    if duplicate(p, views, size):
        _set_live_guide(stream, index, size, reference_width, p, False, 'MOVE')
        status(stream, '重拍', '与已有视角太像，请移动到目标框内的另一处或改变倾角。')
        return None
    _set_live_guide(stream, index, size, reference_width, p, True, 'READY')
    return frame, p


def duplicate(p, views, size):
    return any(views_similar(p, q, size) for q in views)


def _set_live_guide(stream, index, size, reference_width, points, valid, label):
    setter = getattr(stream, 'set_guide', None)
    if callable(setter):
        setter(pose_outline(index, size, reference_width) if index is not None else None,
               points, valid, label)


def auto_view(stream, size, views, pose, index=None):
    anchor = None
    last_message = None
    window = stream.window if isinstance(stream, Preview) else None
    reference_width = board_metrics(views[0], size)['width'] if views else None
    _set_live_guide(stream, index, size, reference_width, None, False, 'MOVE')
    if isinstance(stream, Preview):
        stream.stage = '内参  ·  手持采集  ·  已收 %d 张' % len(views)
        stream.show(pose+'，停稳后自动拍照。', {'s': '跳过这个姿势'}, wait=False)
    while True:
        if (not window and sys.platform.startswith('linux') and sys.stdin.isatty()
                and select.select([sys.stdin], [], [], 0)[0]):
            command = sys.stdin.readline().strip().lower()
            if command == 'q':
                raise KeyboardInterrupt
            if command == 's':
                return None
        frame = read_frame(stream, size)
        p = corners(frame, stretch=False)
        if window and window.skip_requested():
            return None
        now = time.monotonic()
        if p is None:
            anchor = None
            message, label = pose+'。请让棋盘完整入镜，四周留白。', 'SHOW WHOLE BOARD'
        else:
            position_ok, position_message = pose_check(index, p, size, reference_width)
            if not position_ok:
                anchor = None
                message, label = pose+'。'+position_message, 'MOVE INTO BOX'
            elif duplicate(p, views, size):
                anchor = None
                message, label = pose+'。与之前太像时，再多移动一点。', 'MOVE'
            else:
                if anchor is None or np.linalg.norm(p-anchor, axis=1).mean() > 3:
                    anchor, start = p, now
                elif now-start >= .15:
                    _set_live_guide(stream, index, size, reference_width, p, True, 'CAPTURE')
                    return frame, p
                message, label = '停稳，正在自动拍照', 'HOLD'
            _set_live_guide(stream, index, size, reference_width, p,
                            position_ok and label not in ('MOVE', 'MOVE INTO BOX'), label)
        if p is None:
            _set_live_guide(stream, index, size, reference_width, None, False, label)
        if last_message != message:
            last_message = message
            if isinstance(stream, Preview):
                stream.banner = '' if stream.window else 'AUTO  %d   %s' % (len(views), label)
                stream.show('已收 %d 张，%s' % (len(views), message), {'s': '跳过这个姿势'}, wait=False)
        time.sleep(.06)


def resume_views(paths, folder, size):
    views = []
    for path in paths:
        frame = cv2.imread(str(path))
        if frame is None or list(frame.shape[1::-1]) != size:
            continue
        p = corners(frame, stretch=False)
        if p is not None and not duplicate(p, views, size):
            shutil.copyfile(str(path), str(folder/('lens-%02d-0.png' % len(views))))
            views.append(p)
    print('上次照片复核通过 %d 张。' % len(views))
    return views


def lens(stream, size, folder, manual=False, previous=()):
    status(stream, '内参  ·  手持采集', '至少 %d 个可用视角。棋盘完整入镜即可，位置和倾角要求已放宽。' % CALIBRATION_MIN_VIEWS)
    if previous:
        busy(stream, '正在重新检查上次拍摄的照片…')
    views = resume_views(previous, folder, size) if previous else []
    skipped = 0
    while True:
        n = len(views)
        index = (n+skipped) % len(POSES)
        if n >= CALIBRATION_MIN_VIEWS:
            try:
                busy(stream, '正在计算内参，请稍候…')
                result = intrinsics(views, size)
                if isinstance(stream, Preview):
                    stream.banner = ''
                status(stream, '内参通过', '内参通过，RMS %.3f px，宽松目标 <%.1f px。' %
                       (result['intrinsic_rms'], CALIBRATION_RMS_MAX))
                return dict(result, source='local')
            except (ValueError, cv2.error) as exc:
                span = np.ptp(np.asarray(views).reshape(-1, 2), axis=0)/size
                if span[0] < CALIBRATION_COVERAGE:
                    index = (1, 2, 4, 3)[(n+skipped) % 4]
                elif span[1] < CALIBRATION_COVERAGE:
                    index = (1, 4, 2, 3)[(n+skipped) % 4]
                else:
                    index = (6, 7, 8, 9, 11)[(n+skipped) % 5]
                pose = POSES[index]
                print('还需补拍。', exc)
                status(stream, '补拍', '已收 %d 张，覆盖宽 %.0f%%、高 %.0f%%，各需 ≥%.0f%%。%s。'
                       % (n, 100*span[0], 100*span[1], 100*CALIBRATION_COVERAGE, pose))
                if n % 6 == 0 and n > len(POSES):
                    if prompt('内参尚未通过，请补拍或重新开始。', {'': '继续补拍', 'r': '重新采集'}, stream) == 'r':
                        rejected = Path(tempfile.mkdtemp(prefix='retry-', dir=str(folder)))
                        for path in folder.glob('lens-*.png'):
                            path.replace(rejected/path.name)
                        views.clear()
                        skipped = 0
                        status(stream, '内参  ·  手持采集', '本轮已清空。请重新摆板。')
                        continue
        else:
            pose = POSES[index]
        placement(stream, 'hand', index, pose)
        reference_width = board_metrics(views[0], size)['width'] if views else None
        # Put the orange target on screen before the manual prompt waits for
        # the operator.  The preview thread supplies the live green detection
        # frame while the operator decides when to press the shutter.
        _set_live_guide(stream, index, size, reference_width, None, False, '')
        if manual:
            if prompt('已收 %d 张，%s，停稳拍摄' % (n, pose),
                      {'': '拍摄', 's': '跳过这个姿势'}, stream) == 's':
                skipped += 1
                continue
            photo = manual_view(stream, size, views, pose, index, reference_width)
            if photo is None:
                continue
            frame, p = photo
        else:
            print('已收 %d 张，%s，停稳自动拍。' % (n, pose), flush=True)
            photo = auto_view(stream, size, views, pose, index)
            if photo is None:
                skipped += 1
                status(stream, '手持采集', '已跳过该姿势，不计入有效张数。可在其他位置补拍。')
                continue
            frame, p = photo
        save_photo(folder/('lens-%02d-0.png' % n), frame)
        views.append(p)
        span = np.ptp(np.asarray(views).reshape(-1, 2), axis=0)/size
        status(stream, '内参  ·  手持采集', '已收 %d 张，最少 %d 张。覆盖宽 %.0f%%、高 %.0f%%，各需 ≥%.0f%%。'
               % (len(views), CALIBRATION_MIN_VIEWS, 100*span[0], 100*span[1],
                  100*CALIBRATION_COVERAGE))


def check_stations(stream, cfg, folder, data, mount_cm, initial_stations=(), initial_skipped=()):
    # The first usable station determines the pose. Keep moving away
    # from the vehicle, including when near stations were out of view.
    stations = list(initial_stations) + [item for item in CHECKS if item[0] > mount_cm]
    skipped = list(initial_skipped) + [item for item in CHECKS
                                      if item[0] < mount_cm
                                      and item not in initial_skipped
                                      and item not in initial_stations]
    failed = []
    retry = False
    while True:
        for i, (cm, offset) in enumerate(stations, 1):
            placement(stream, 'floor', cm, offset)
            side = '居中' if not offset else ('向车左偏 8 cm' if offset > 0 else '向车右偏 8 cm')
            while True:
                progress = ('补测 %d/%d' % (i, len(stations)) if retry else
                            '第 %d/%d 站 · 复测' % (CHECKS.index((cm, offset))+1, len(CHECKS)))
                action = prompt('%s　推杆前沿到黑格近边 %d cm，棋盘%s。停稳后拍摄。'
                                % (progress, cm, side),
                                {'': '拍摄 4 帧', 's': '跳过本站', 'm': '重做外参'}, stream)
                if action == 'm':
                    return False
                if action == 's':
                    # Offer a different eligible distance on the next retry.
                    if (cm, offset) in skipped:
                        skipped.remove((cm, offset))
                    skipped.append((cm, offset))
                    status(stream, '外参  ·  地面复测',
                           '已跳过 %d cm %s。当前通过 %d 站，跳过 %d 站。' %
                           (cm, side, len(data['checks']), len(skipped)))
                    break
                samples = capture(stream, cfg['image_size'], folder, 'check-%d-%d' % (cm, offset), 4)
                if samples is None:
                    continue
                try:
                    result = check(data, samples, axle_gap(cfg, cm/100.), offset/100.)
                except (ValueError, cv2.error) as exc:
                    print(exc)
                    status(stream, '复测重拍', '投影异常，请检查相机与板的位置。')
                    continue
                mean, peak = result['mean_mm'], result['max_mm']
                status(stream, '外参  ·  地面复测' if result['passed'] else '超差，请重拍本站',
                       '%s　推杆前方 %d～%d mm，平均 %.2f/20，最大 %.2f/40 mm，余量 %+.2f、%+.2f mm。'
                       % ('通过' if result['passed'] else '超差', cm*10+23, cm*10+138, mean, peak, 20-mean, 40-peak))
                if result['passed']:
                    data['checks'].append(result)
                    for pending in (skipped, failed):
                        if (cm, offset) in pending:
                            pending.remove((cm, offset))
                    break
                if (cm, offset) not in failed:
                    failed.append((cm, offset))

        # Never count a skipped station as evidence, or erase a measured failure.
        gaps = [data['gap']] + [t['gap'] for t in data['checks']]
        far = cfg['wheel_x'] + max(gaps) + .138
        stations = list(failed)
        # Retry failures first, then only skipped stations that extend coverage.
        if not stations and (far < .60 or max(gaps)-data['gap'] < .05-1e-6):
            eligible = [item for item in skipped
                        if item[0] >= mount_cm+5 and cfg['bar_x']+item[0]/100.+.138 >= .60]
            if not eligible:
                status(stream, '需重做外参', '没有可用的远端复测位置，请换用更近的外参距离。')
                return False
            stations.append(eligible[0])
        if not stations:
            near, far = verified_range(data, cfg)
            data['skipped_checks'] = [dict(front_cm=x, left_cm=y) for x, y in skipped]
            print('通过 %d 站，跳过 %d 站，车心前向范围 %.0f～%.0f mm。'
                  % (len(data['checks']), len(skipped), near*1000, far*1000))
            return True
        placement(stream, 'floor', *stations[0])
        status(stream, '需要补测，尚未保存',
               '通过 %d 站，跳过 %d 站，超差未复核 %d 站。至少一站比外参远 5 cm，远端需达到车心前方 600 mm。'
               % (len(data['checks']), len(skipped), len(failed)))
        if prompt('还需补测 %d 站。可重做外参或退出保留原参数。' % len(stations),
                  {'': '进入补测', 'm': '重做外参'}, stream) == 'm':
            return False
        retry = True


def floor(stream, cfg, folder, intr):
    status(stream, '外参  ·  地面摆放',
           '已安装内参 RMS %.3f px。箭头朝前，左右等距。车心到推杆前沿应为 %.1f mm，请核实。'
           % (intr['intrinsic_rms'], cfg['bar_x']*1000))
    skipped = []
    pending = {}
    stations = list(range(10, 81, 10))
    station_index = 0
    while station_index < len(stations):
        cm = stations[station_index]
        placement(stream, 'floor', cm, 0)
        options = {'': '拍摄 %d cm' % cm}
        if cm != MOUNT_CM:
            options['s'] = '跳过，换距离'
        choice = prompt('第 %d/%d 站 · %s　推杆前沿到黑格近边 %d cm，棋盘平铺居中，不含纸边。'
                        % (cm//10, len(CHECKS),
                           '求外参' if cm == MOUNT_CM else '采集复测',
                           cm), options, stream)
        if choice == 's':
            skipped.append(cm)
            status(stream, '外参  ·  地面摆放', '已跳过 %d cm。请按新距离重新摆放，再拍摄。' % cm)
            station_index += 1
            continue
        samples = capture(stream, cfg['image_size'], folder,
                          'mount' if cm == MOUNT_CM else 'check-%d-0' % cm, 4)
        if samples is None:
            continue
        if cm != MOUNT_CM:
            pending[cm] = samples
            status(stream, '外参  ·  地面摆放',
                   '已采集 %d cm，继续到 40 cm 求外参。' % cm)
            station_index += 1
            continue
        try:
            data = fit_front_mount(intr, samples, cfg, MOUNT_CM/100.)
            data['skipped_mount_cm'] = list(skipped)
            status(stream, '外参  ·  地面复测', '外参车前 %d cm，镜头高 %.1f mm，下俯 %.2f°，RMS %.3f px。'
                   % (MOUNT_CM, data['center'][2]*1000, data['down_deg'], data['mount_rms']))
        except (ValueError, cv2.error) as exc:
            print(exc)
            status(stream, '外参重拍', '外参失败，请检查距离、棋盘平整度和焦距。拍摄时保持静止。')
            continue
        data['checks'] = []
        initial_stations, initial_skipped = [], [(item, 0) for item in skipped]
        for near_cm, near_samples in sorted(pending.items()):
            try:
                result = check(data, near_samples, axle_gap(cfg, near_cm/100.), 0.)
            except (ValueError, cv2.error):
                result = None
            if result is not None and result['passed']:
                data['checks'].append(result)
            else:
                initial_stations.append((near_cm, 0))
        if check_stations(stream, cfg, folder, data, MOUNT_CM,
                          initial_stations, initial_skipped):
            return data
        status(stream, '外参  ·  地面摆放', '重新测量推杆前沿到近端黑格外沿。')
        return floor(stream, cfg, folder, intr)


def saved_lens(size, camera):
    path = ROOT/'intrinsics.json'
    if not path.exists():
        raise ValueError('请先标定内参并确认安装，再选择只标外参。')
    intr = None
    try:
        intr = load(path)
        k = np.asarray(intr['K'], dtype=float)
        dist = np.asarray(intr['dist'], dtype=float)
        valid = (intr.get('source', 'local') == 'local' and intr['size'] == size
                 and intr.get('camera_index', camera) == camera
                 and intr['views'] >= CALIBRATION_MIN_VIEWS and 0 <= intr['intrinsic_rms'] < CALIBRATION_RMS_MAX
                 and k.shape == (3, 3) and np.isfinite(k).all()
                 and np.allclose(k[2], [0, 0, 1])
                 and .2*size[0] < k[0, 0] < 3*size[0] and k[1, 1] > 0
                 and .5 < k[0, 0]/k[1, 1] < 2.0
                 and np.all(np.abs(k[:2, 2]/size-.5) < .35)
                 and dist.shape == (5,) and np.isfinite(dist).all())
    except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
        valid = False
    if not valid:
        old_size = intr.get('size') if isinstance(intr, dict) else None
        if (isinstance(old_size, list) and len(old_size) == 2 and old_size != size
                and all(isinstance(n, int) for n in old_size)):
            raise ValueError('已有内参为 %d×%d，当前为 %d×%d。请先按当前分辨率重新标定内参。'
                             % (old_size[0], old_size[1], size[0], size[1]))
        raise ValueError('已存内参格式、精度、相机编号或分辨率不符合要求，请重新标定内参。')
    return intr


def _install_stage(name, data, folder, read_back):
    """Commit one confirmed stage. A failed mount must never undo the lens."""
    path, staged = ROOT/name, folder/name
    save(staged, data)
    backup = folder/('old-'+name) if path.exists() else None
    if backup is not None:
        shutil.copy2(str(path), str(backup))
    staged.replace(path)
    try:
        installed = read_back()
        if installed != data:
            raise ValueError(name+' 回读结果与确认的参数不一致。')
        return installed
    except BaseException:
        if backup is not None:
            shutil.copy2(str(backup), str(staged))
            staged.replace(path)
        elif path.exists():
            path.unlink()
        raise


def install_intrinsics(intr, folder, size, camera):
    return _install_stage('intrinsics.json', intr, folder, lambda: saved_lens(size, camera))


def install_extrinsics(data, cfg, folder):
    def read_back():
        installed = load_camera(cfg)  # Also compares against the currently installed lens.
        verified_range(installed, cfg)
        return installed
    return _install_stage('camera.json', data, folder, read_back)


def confirm_lens(stream, intr, only):
    k = intr['K']
    placement(stream, 'result', '内参', 'intrinsics.json', (
        ('有效视角', '%d 张' % intr['views']),
        ('重投影 RMS', '%.3f px' % intr['intrinsic_rms']),
        ('焦距 fx / fy', '%.1f / %.1f px' % (k[0][0], k[1][1])),
        ('主点 cx / cy', '%.1f / %.1f px' % (k[0][2], k[1][2]))))
    status(stream, '内参  ·  待确认', '仅写入 intrinsics.json。内参改变后，原外参需重新标定。')
    options = {'': '确认安装内参'} if only else {'': '安装内参并继续', 'i': '只安装内参'}
    options['s'] = '暂不安装'
    return prompt('内参拟合完成，%d 个视角，RMS %.3f px。确认后自动安装。'
                  % (intr['views'], intr['intrinsic_rms']), options, stream)


def confirm_mount(stream, data, near, far):
    mean = max(t['mean_mm'] for t in data['checks'])
    peak = max(t['max_mm'] for t in data['checks'])
    placement(stream, 'result', '外参', 'camera.json', (
        ('镜头高度', '%.1f mm' % (data['center'][2]*1000)),
        ('下俯角', '%.2f°' % data['down_deg']),
        ('重投影 RMS', '%.3f px' % data['mount_rms']),
        ('车心前方', '%.0f～%.0f mm' % (near*1000, far*1000))))
    status(stream, '外参  ·  待确认', '仅写入 camera.json，已安装的内参保持不变。')
    return prompt('复测通过 %d/%d 站，各站平均误差最高 %.2f mm，最大误差 %.2f mm。确认后安装。'
                  % (len(data['checks']), len(CHECKS)-1, mean, peak),
                  {'': '确认安装外参', 's': '暂不安装'}, stream) == ''


def finish(stream, message):
    if isinstance(stream, Preview) and stream.window:
        try:
            prompt(message, {'': '完成'}, stream)
        except KeyboardInterrupt:
            pass  # Closing a receipt does not cancel a confirmed installation.


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera', type=int, default=0)
    stage = parser.add_mutually_exclusive_group()
    stage.add_argument('--mount-only', action='store_true', help='reuse saved intrinsics, fit mount and verify')
    stage.add_argument('--intrinsic-only', action='store_true', help='fit and install intrinsics only')
    parser.add_argument('--manual', action='store_true', help='use ENTER for each handheld view')
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--no-preview', action='store_true', help='terminal only')
    mode.add_argument('--web-preview', action='store_true', help='browser instead of X11 window')
    parser.add_argument('--preview-port', type=int, default=0, help='default: automatic port')
    args = parser.parse_args()
    if not 0 <= args.preview_port <= 65535:
        parser.error('Invalid preview port')
    cfg = settings()
    print('相机 %d，分辨率 %s，车心至推杆前沿 %.1f mm。请核对实车，若不符先退出修改 settings.json。'
          % (args.camera, cfg['image_size'], cfg['bar_x']*1000))
    print('A4 横向100%打印，校验线100 mm，棋盘230×161 mm。固定车和镜头，关闭其他相机程序。')
    intr = None
    lens_hint = '请先完成内参，安装后可单独标外参。'
    if args.mount_only or (ROOT/'intrinsics.json').exists():
        try:
            intr = saved_lens(cfg['image_size'], args.camera)
            print('已有内参，%d 个视角，RMS %.3f px。请确认镜头和设置未变。'
                  % (intr['views'], intr['intrinsic_rms']))
        except ValueError as exc:
            if args.mount_only:
                raise
            lens_hint = str(exc)
            print(lens_hint)
    base = ROOT/'captures'
    previous = []
    if not args.mount_only:
        for session in sorted(base.glob('guided-*'), key=lambda d: d.stat().st_mtime, reverse=True):
            previous = sorted(session.glob('lens-*.png'))
            if previous:
                # Each session uses one camera mode. A cropped 720p session
                # cannot seed full-frame calibration, even at the same aspect ratio.
                first = cv2.imread(str(previous[0]), cv2.IMREAD_GRAYSCALE)
                if first is None or list(first.shape[1::-1]) != cfg['image_size']:
                    print('上次照片无法读取或分辨率已变。保留旧照片，本次请重新采集内参。')
                    previous = []
                else:
                    print('找到上次照片 %d 张，只有镜头和设置没变才可以续拍。' % len(previous))
                del first
                break

    def choose(stream):
        status(stream, '准备    ·    相机 %d' % args.camera,
               '%d × %d，车心到推杆前沿 %.1f mm。A4 按 100%% 打印，校验线 100 mm。复用前请确认镜头和设置未变。'
               % (cfg['image_size'][0], cfg['image_size'][1], 1000*cfg['bar_x']))
        if args.mount_only:
            placement(stream, 'floor', CHECKS[0][0], 0)
            prompt('复用已有内参。从 10 cm 开始，每次后移 10 cm，依次拍到 80 cm。', {'': '开始外参'}, stream)
            return 'e'
        scope = '内参' if args.intrinsic_only else '全程'
        choices = {'': scope+('手动' if args.manual else '自动')}
        choices['a' if args.manual else 'm'] = scope+('自动' if args.manual else '手动')
        if previous:
            choices['c'] = '续拍 %d 张' % len(previous)
        if args.intrinsic_only:
            return prompt('只标内参。请选择拍摄方式，拟合后单独确认安装。', choices, stream)
        choices['i'] = '只标内参'
        if intr is not None:
            choices['e'] = '只标外参'
        hint = '内参和外参分别确认安装。'
        if intr is None:
            hint += lens_hint
        else:
            hint += '已有内参（%d 张，RMS %.3f px），可直接标外参。' % (intr['views'], intr['intrinsic_rms'])
        return prompt(hint, choices, stream)
    if args.no_preview:
        choice = choose(None)
    camera = open_camera(args.camera, cfg['image_size'])
    stream = camera
    try:
        if not args.no_preview:
            stream = Preview(camera, cfg['image_size'], args.preview_port,
                             auto_window=not (args.web_preview or args.preview_port))
            if stream.window:
                print('实时窗口已打开。请在窗口里按回车或点按钮，Esc 退出标定。', flush=True)
            else:
                print('电脑浏览器打开以下临时预览链接，请勿转发。')
                print(stream.url, flush=True)
            choice = choose(stream)
        manual = args.manual
        if choice == 'a':
            manual = False
        elif choice == 'm':
            manual = True
        base.mkdir(exist_ok=True)
        folder = Path(tempfile.mkdtemp(prefix='guided-', dir=str(base)))
        print('原图与旧参数备份目录', folder)
        if choice != 'e':
            print('手持棋盘，完整入镜。先移到四角，再靠近、拉远，向不同方向倾斜。')
            if manual:
                print('每张按回车拍摄。棋盘完整入镜即可，至少 %d 张，S 跳过，Ctrl+C 退出。' % CALIBRATION_MIN_VIEWS)
            else:
                print('每次棋盘完整入镜并大致停稳后自动拍摄。至少 %d 张，S 跳过，Ctrl+C 退出。' % CALIBRATION_MIN_VIEWS)
            intr = lens(stream, cfg['image_size'], folder, manual, previous if choice == 'c' else ())
            intr['camera_index'] = args.camera
            only = args.intrinsic_only or choice == 'i'
            decision = confirm_lens(stream, intr, only)
            if decision not in ('', 'i'):
                status(stream, '内参未安装', '已保留本次原图，参数文件未改变。')
                return
            busy(stream, '正在安装内参并回读验证…')
            intr = install_intrinsics(intr, folder, cfg['image_size'], args.camera)
            status(stream, '内参已安装', 'intrinsics.json 已写入并回读验证。外参可稍后单独标定。')
            if only or decision == 'i':
                finish(stream, '内参已安装。下次选择「只标外参」即可继续。')
                return
        data = floor(stream, cfg, folder, intr)
        near, far = verified_range(data, cfg)
        if not confirm_mount(stream, data, near, far):
            status(stream, '外参未安装', '已保留本次原图，camera.json 未改变，已安装的内参保留。')
            return
        busy(stream, '正在安装外参并回读验证…')
        install_extrinsics(data, cfg, folder)
        status(stream, '外参已安装', 'camera.json 已写入并回读验证。车心前方 %.0f～%.0f mm。重启视觉程序后生效。'
               % (near*1000, far*1000))
        finish(stream, '外参已安装。复测通过 %d 站，跳过 %d 站。' % (len(data['checks']), len(data['skipped_checks'])))
    except (OSError, RuntimeError, ValueError, cv2.error) as exc:
        if isinstance(stream, Preview) and stream.window:
            status(stream, '标定未完成', str(exc))
            try:
                prompt('未能完成标定，请检查相机、参数和存储空间。', {'': '关闭'}, stream)
            except KeyboardInterrupt:
                pass
        raise
    finally:
        if isinstance(stream, Preview):
            stream.close()
        camera.release()


if __name__ == '__main__':
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        raise SystemExit('已取消。')
    except (OSError, RuntimeError, ValueError, cv2.error) as exc:
        raise SystemExit('标定失败，请检查设备、分辨率及配置。%s' % exc)
