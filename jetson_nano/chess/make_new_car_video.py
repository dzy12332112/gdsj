"""Render the actual Y-car match log. Requires Pillow and a Chinese font."""
import argparse
from functools import lru_cache
import math
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from duel import duel
from geometry import ROOT, simulation_settings
from replay import Recorder
from simulate import new_car_settings
from strategy import local, to_map

W, H = 1600, 960
INK, MUTED, PAPER = '#192E40', '#536A79', '#F4F5F3'
RED, WHITE, VIOLET = '#C83B37', '#245875', '#754ADE'
STATES = dict(start='起点', depart='驶离起点', observe='观察棋堆', bypass='绕行',
              approach='接近', align='对位', push='推送', retreat='直线后退',
              search='重新观察', release='退出通道', raid='观察对方目标区', park='停车')


@lru_cache(None)
def font(size, bold=False):
    for name in (('msyhbd.ttc' if bold else 'msyh.ttc'), 'NotoSansCJK-Regular.ttc',
                 '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    raise RuntimeError('Install Microsoft YaHei or Noto Sans CJK to render labels')


def label(draw, xy, text, size=21, color=INK, bold=False, anchor='lm'):
    draw.text(xy, text, fill=color, font=font(size, bold), anchor=anchor)


def reconstruct(frames, colors, speed):
    """Apply every delta, even across skipped frames and repeated timestamps."""
    xy = [None]*len(colors)
    tick = 0
    for k, frame in enumerate(frames):
        for i, x, y in frame[5]:
            xy[i] = (x/1000., y/1000.)
        if frame[0]+.0001 >= tick/25 or k == len(frames)-1:
            yield frame, xy
            tick += speed


def draw_car(draw, cfg, point, scale, color):
    # The outline and the two brackets use the collision model's endpoints.
    nose, left, right = cfg['front_edges']
    rear = cfg['rear_edges']
    hull = [nose[0], nose[1], left[1], rear[0][1], rear[1][1],
            rear[3][1], rear[2][1], right[1]]
    draw.polygon([point(p) for p in hull], '#D5DDE0', INK, width=max(2, round(scale*.005)))
    for i in range(3):
        yaw = i*2*math.pi/3
        def wheel(x, y):
            return point(to_map((x+cfg['wheel_x'], y), (0., 0., yaw)))
        draw.polygon([wheel(x, y) for x, y in [(-.014, -.028), (.014, -.028),
                                               (.014, .028), (-.014, .028)]], INK)
        for y in (-.018, 0., .018):
            draw.line([wheel(-.011, y), wheel(.011, y)], '#7995A8', max(1, round(.004*scale)))
    for a, b in cfg['wing_edges']:
        draw.line([point(a), point(b)], VIOLET, max(6, round(scale*.007)))
    draw.polygon([point(p) for p in [(.106, 0.), (-.061, .086), (-.061, -.086)]], color)
    draw.polygon([point(p) for p in [(.074, 0.), (-.024, .042), (-.003, 0.), (-.024, -.042)]], 'white')


def disc(draw, x, y, radius, red):
    def ring(r):
        return x-r, y-r, x+r, y+r
    color = RED if red else WHITE
    draw.ellipse(ring(radius), color if red else 'white', color, width=max(2, round(.13*radius)))
    draw.ellipse(ring(.72*radius), outline='#FFB8A3' if red else '#AAC1CC', width=2)


def background(cfg, seed, speed):
    page = Image.new('RGB', (W, H), PAPER)
    d = ImageDraw.Draw(page)
    label(d, (48, 52), '三轮全向车  /  双侧挡板推棋', 36, bold=True)
    label(d, (50, 96), '离线仿真     ·     3 m × 2 m 场地     ·     32 枚棋子     ·     摆棋种子 %d' % seed, 20, MUTED)
    label(d, (1176, 91), '%g 倍速' % speed, 21, MUTED, anchor='rm')
    label(d, (1220, 161), '目标区内的己方棋', 24, bold=True)
    for x, name, color in [(1220, '红方', RED), (1395, '白方', WHITE)]:
        d.rounded_rectangle((x, 196, x+157, 344), 15, fill='white', outline='#D9E0E0')
        label(d, (x+20, 226), name, 22, color, True)
    label(d, (1220, 395), '红方车头局部', 24, bold=True)
    label(d, (1220, 817), '紫色为左右 L 形挡板', 20, VIOLET, True)
    label(d, (1220, 856), '假设中心距 %.0f mm' % (cfg['wing_spacing']*1000), 20, MUTED)
    label(d, (48, 920), '左侧为红方目标区，右侧为白方目标区。棋子完全进入目标区才计数。', 20, MUTED)
    label(d, (1552, 920), '车体尺寸待实测', 20, MUTED, anchor='rm')
    return page


def field():
    board = Image.new('RGB', (2256, 1504), '#FFFFFF')
    d = ImageDraw.Draw(board)
    for x in range(0, 2256, 188):
        d.line((x, 0, x, 1504), fill='#E6EBEB', width=2)
    for y in range(0, 1504, 188):
        d.line((0, y, 2256, y), fill='#E6EBEB', width=2)
    d.line((1128, 0, 1128, 1504), '#ABBCBE', 3)
    d.rectangle((902, 526, 1354, 978), outline='#BACCCD', width=3)
    for x, name, color, fill in [(0, '红方', RED, '#FCE8E2'), (1955, '白方', WHITE, '#E0EFF6')]:
        d.rectangle((x, 526, x+301, 978), fill, color, width=4)
        label(d, (x+150, 474), name, 36, color, True, 'mm')
    d.rectangle((0, 0, 2255, 1503), outline=INK, width=6)
    return board


def render(page, board, robot, f, xy, trails):
    cfg = robot.cfg
    page, board = page.copy(), board.copy()
    d, b = ImageDraw.Draw(page), ImageDraw.Draw(board)
    inset = Image.new('RGB', (664, 664), '#E5EBED')
    zoom = ImageDraw.Draw(inset)
    def point(p):
        return round(p[0]*752), round((2.-p[1])*752)
    def detail(p):
        return round(332-p[1]*1560), round(451-p[0]*1560)
    label(d, (1552, 61), '%05.1f  /  %d s' % (f[0], cfg['seconds']), 32, bold=True, anchor='rm')
    d.rounded_rectangle((1220, 96, 1552, 104), 4, fill='#DCE3E5')
    d.rectangle((1220, 96, 1220+round(332*f[0]/cfg['seconds']), 104), fill=VIOLET)
    for i, (pose, color, n, phase) in enumerate([(f[2], RED, f[4], f[1]), (f[11], WHITE, f[12], f[14])]):
        x = 1240+i*175
        label(d, (x, 281), str(n), 50, color, True)
        label(d, (x, 320), STATES.get(phase, phase), 16, MUTED)
        trails[i].append(point(pose))
        if len(trails[i]) > 1:
            b.line(trails[i][-15:], '#EDB8AA' if not i else '#A4BECF', 6)
        draw_car(b, cfg, lambda p: point(to_map(p, pose)), 752, color)
    draw_car(zoom, cfg, detail, 1560, RED)
    for p, piece in zip(xy, robot.initial):
        disc(b, *point(p), cfg['piece_radius']*752, piece.color == 'red')
        disc(zoom, *detail(local(p, f[2])), cfg['piece_radius']*1560, piece.color == 'red')
    page.paste(board.resize((1128, 752), Image.Resampling.LANCZOS), (48, 132))
    page.paste(inset.resize((332, 332), Image.Resampling.LANCZOS), (1220, 434))
    return page


def make_video(robot, output, speed, seed):
    writer = cv2.VideoWriter(str(output), cv2.VideoWriter_fourcc(*'mp4v'), 25., (W, H))
    if not writer.isOpened():
        raise RuntimeError('Cannot open MP4 writer')
    page, board = background(robot.cfg, seed, speed), field()
    trails = [], []
    mid = False
    try:
        for f, xy in reconstruct(robot.frames, robot.initial, speed):
            image = render(page, board, robot, f, xy, trails)
            if f[0] == 0.:
                image.save(output.with_name('new_car_first.png'))
            if not mid and f[1] == 'push' and f[15] >= 2:
                image.save(output.with_name('new_car_mid.png'))
                mid = True
            writer.write(cv2.cvtColor(np.asarray(image), cv2.COLOR_RGB2BGR))
        image.save(output.with_name('new_car_last.png'))
    finally:
        writer.release()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT/'output/new_car_simulation_4x.mp4')
    parser.add_argument('--speed', type=int, default=4)
    parser.add_argument('--seed', type=int, default=3)
    args = parser.parse_args()
    if args.speed < 1:
        parser.error('Expected positive speed')
    cfg = new_car_settings(simulation_settings(True))
    robot, reason = duel('red', cfg, args.seed, factory=Recorder, rival_cfg=cfg)
    opponent = robot.arena.cars[1]
    robot.frames[0][11] = opponent.track[0][1]
    output = args.output.resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    make_video(robot, output, args.speed, args.seed)
    print('saved', output, 'reason', reason, 'score', robot.scored(), opponent.scored())


if __name__ == '__main__':
    main()
