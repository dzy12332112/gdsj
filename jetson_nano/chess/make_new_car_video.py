"""Render one new-car duel simulation as a compact MP4 replay."""
import argparse
import math
from pathlib import Path

import cv2
import numpy as np

from duel import duel
from geometry import ROOT, simulation_settings
from replay import Recorder
from simulate import new_car_settings


W, H = 1100, 720
BOARD = (70, 30, 760, 600)
SCALE = BOARD[2] / 3.0
R = 0.0335 * SCALE


def point(xy):
    x, y = xy
    return int(BOARD[0] + x*SCALE), int(BOARD[1] + (2-y)*SCALE)


def rotate(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return x*c-y*s, x*s+y*c


def car_polygon(q, radius, color):
    x, y, yaw = q
    shape = [(radius, 0.), (-radius*.68, radius*.62),
             (-radius*.68, -radius*.62)]
    poly = [point((x+rotate(a, b, yaw)[0], y+rotate(a, b, yaw)[1])) for a, b in shape]
    cv2.fillConvexPoly(canvas, np.int32(poly), color)
    cv2.polylines(canvas, [np.int32(poly)], True, (245, 250, 250), 2)
    for off in (-.025, .025):
        a, b = rotate(0., off, yaw)
        c, d = rotate(radius*.9, off, yaw)
        cv2.line(canvas, point((x+a, y+b)), point((x+c, y+d)), (190, 215, 225), 5)
    a, b = rotate(radius*.95, 0., yaw)
    cv2.circle(canvas, point((x+a, y+b)), 5, (255, 255, 255), -1)


def draw_grid():
    cv2.rectangle(canvas, (BOARD[0], BOARD[1]),
                  (BOARD[0]+BOARD[2], BOARD[1]+BOARD[3]), (236, 239, 234), -1)
    cv2.rectangle(canvas, point((0, 0)), point((3, 2)), (40, 65, 70), 3)
    cv2.rectangle(canvas, point((0, .7)), point((.4, 1.3)), (210, 235, 220), -1)
    cv2.rectangle(canvas, point((2.6, .7)), point((3, 1.3)), (239, 220, 235), -1)
    for x in np.arange(0., 3.01, .25):
        cv2.line(canvas, point((x, 0)), point((x, 2)), (212, 220, 215), 1)
    for y in np.arange(0., 2.01, .25):
        cv2.line(canvas, point((0, y)), point((3, y)), (212, 220, 215), 1)
    cv2.line(canvas, point((1.5, 0)), point((1.5, 2)), (50, 170, 170), 2)
    cv2.putText(canvas, 'RED GOAL', point((.05, 1.85)), cv2.FONT_HERSHEY_SIMPLEX,
                .55, (40, 105, 65), 2)
    cv2.putText(canvas, 'WHITE GOAL', point((2.38, 1.85)), cv2.FONT_HERSHEY_SIMPLEX,
                .55, (120, 65, 110), 2)


def reconstruct(frames, colors, step):
    xy = [None]*len(colors)
    for frame in frames[::step]:
        for i, x, y in frame[5]:
            xy[i] = (x/1000., y/1000.)
        yield frame, xy


def make_video(robot, enemy, output, speed):
    global canvas
    fourcc = cv2.VideoWriter_fourcc(*'mp4v')
    writer = cv2.VideoWriter(str(output), fourcc, 25., (W, H))
    if not writer.isOpened():
        raise RuntimeError('Cannot open MP4 writer')
    # Simulation ticks are 25 Hz. Sampling every `speed` ticks gives the
    # requested time-lapse factor while keeping the output at 25 fps.
    step = max(1, int(round(speed)))
    events = list(robot.events)
    latest_event = ''
    for frame, xy in reconstruct(robot.frames, robot.initial, step):
        canvas = np.full((H, W, 3), (248, 250, 248), dtype=np.uint8)
        draw_grid()
        t, phase, q, pushes, scored, _, _, enemy_q, enemy_score = (
            frame[0], frame[1], frame[2], frame[3], frame[4], frame[5], frame[6], frame[11], frame[12])
        for p, color in zip(xy, robot.initial):
            if p is None:
                continue
            cv2.circle(canvas, point(p), int(R), (65, 75, 220) if color.color == 'red'
                       else (235, 235, 235), -1)
            cv2.circle(canvas, point(p), int(R), (35, 35, 45), 1)
        if enemy_q:
            car_polygon(enemy_q, .17, (120, 70, 130))
        car_polygon(q, .17, (35, 115, 105))
        while events and events[0][0] <= t:
            _, name, info = events.pop(0)
            latest_event = '%s %s' % (name, info) if info else name
        cv2.putText(canvas, 'NEW THREE-WHEEL CAR  |  4x replay', (70, 680),
                    cv2.FONT_HERSHEY_SIMPLEX, .65, (35, 65, 70), 2)
        cv2.putText(canvas, 't=%6.1fs  phase=%s' % (t, phase), (850, 70),
                    cv2.FONT_HERSHEY_SIMPLEX, .55, (35, 65, 70), 2)
        cv2.putText(canvas, 'red inside=%d  opponent=%d' % (scored, enemy_score), (850, 105),
                    cv2.FONT_HERSHEY_SIMPLEX, .55, (35, 65, 70), 2)
        cv2.putText(canvas, 'pushes=%d  event=%s' % (pushes, latest_event[:34]), (850, 140),
                    cv2.FONT_HERSHEY_SIMPLEX, .48, (35, 65, 70), 1)
        cv2.putText(canvas, 'two forward rods on centreline', (850, 180),
                    cv2.FONT_HERSHEY_SIMPLEX, .48, (35, 65, 70), 1)
        writer.write(canvas)
    writer.release()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, default=ROOT/'output/new_car_simulation_4x.mp4')
    parser.add_argument('--speed', type=float, default=4.)
    args = parser.parse_args()
    cfg = new_car_settings(simulation_settings(True))
    robot, reason = duel('red', cfg, 0, factory=Recorder, rival_cfg=cfg)
    robot.ended = robot.now()
    output = args.output.resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    make_video(robot, robot.arena.cars[1], output, args.speed)
    print('saved', output)
    print('reason', reason, 'frames', len(robot.frames), 'red_inside', robot.scored(),
          'white_inside', robot.arena.cars[1].scored())


if __name__ == '__main__':
    main()
