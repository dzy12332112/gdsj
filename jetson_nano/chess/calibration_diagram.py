"""Placement sketches in logical pixels. Camera pixels are never modified."""

MINT = '#6ce4c2'
GOLD = '#ffbf69'
INK = '#101b26'
PAPER = '#f2f6fa'
MUTED = '#aec4d5'
GUIDE = '#597187'

# Centre in the preview sketch, width, and edge to tilt towards the camera.
HAND = (
    (146, 160, 104, ''), (80, 125, 82, ''), (212, 125, 82, ''),
    (212, 195, 82, ''), (80, 195, 82, ''), (146, 160, 166, ''),
    (146, 160, 120, '左'), (146, 160, 120, '右'),
    (146, 160, 126, '上'), (146, 160, 126, '下'),
    (146, 160, 68, ''), (146, 160, 148, '左上'),
)


def checkerboard(canvas, cx, cy, width, tilt=''):
    def point(i, j):
        u, v = i/10.-.5, j/7.-.5
        x = u*(1+(.45 if '下' in tilt else -.45)*v if '上' in tilt or '下' in tilt else 1)
        y = v*(1+(.45 if '右' in tilt else -.45)*u if '左' in tilt or '右' in tilt else 1)
        return round(cx+width*x), round(cy+width*.7*y)

    outline = [point(0, 0), point(10, 0), point(10, 7), point(0, 7)]
    canvas.create_polygon(*outline, fill=PAPER, outline=PAPER, width=7)
    for j in range(7):
        for i in range(10):
            if (i+j) % 2 == 0:
                canvas.create_polygon(point(i, j), point(i+1, j), point(i+1, j+1),
                                      point(i, j+1), fill='#080e15')
    for k, edge in enumerate('上右下左'):
        if edge in tilt:
            canvas.create_line(outline[k], outline[(k+1) % 4], fill=GOLD, width=5)


def draw_placement(canvas, face, diagram):
    canvas.delete('all')

    def text(x, y, content, color=PAPER, size=15, weight='normal'):
        canvas.create_text(x, y, text=content, fill=color, font=(face, -size, weight))

    if diagram[0] == 'result':
        _, stage, filename, metrics = diagram
        text(146, 32, stage+'标定结果', MINT, 17, 'bold')
        for i, (label, value) in enumerate(metrics):
            y = 87+i*54
            canvas.create_line(18, y-27, 274, y-27, fill=GUIDE)
            canvas.create_text(18, y, anchor='w', text=label, fill=MUTED, font=(face, -14))
            canvas.create_text(274, y, anchor='e', text=value, fill=PAPER, font=(face, -15, 'bold'))
        canvas.create_rectangle(18, 292, 274, 338, outline='', fill=INK)
        text(146, 315, filename, MINT, 15)
        return

    if diagram[0] == 'hand':
        _, index, title = diagram
        x, y, width, tilt = HAND[index]
        text(146, 26, '手持摆放  ·  镜头视角', MINT, 16, 'bold')
        canvas.create_rectangle(16, 76, 276, 244, fill=INK, outline=GUIDE)
        for a, b in ((146, 76), (16, 160)):
            canvas.create_line(a, b, 292-a, 320-b, dash=(5, 5), width=2, fill=GUIDE)
        checkerboard(canvas, x, y, width, tilt)
        text(146, 274, title, PAPER, 16, 'bold')
        text(146, 309, '橙色边靠近镜头' if tilt else '保持棋盘四边完整可见', GOLD if tilt else MUTED)
        text(146, 334, '橙虚线为目标，绿实线为识别到的内角点', MUTED, 13)
        return

    _, cm, left = diagram
    text(146, 24, '地面摆放  ·  俯视图', MINT, 16, 'bold')
    centre, front = 162, 246
    x, edge = centre-left*4, front-round(cm*1.05+29)
    # Car front points up. Positive left is the driver's left.
    canvas.create_line(centre, 65, centre, 346, dash=(5, 4), width=2, fill=GUIDE)
    canvas.create_rectangle(112, front+6, 212, 339, fill='#344e62', outline=GUIDE)
    for dx in (-58, 46):
        for y in (264, 306):
            canvas.create_rectangle(centre+dx, y, centre+dx+12, y+22, fill='#081018', outline=GUIDE)
    canvas.create_line(centre, 296, centre, 263, arrow='last', width=3, fill=MINT)
    text(centre, 318, '车头朝上', PAPER, 14)
    canvas.create_line(centre-58, front, centre+58, front, width=5, fill=MINT)
    text(51, front+20, '推杆前沿', MINT, 13)
    checkerboard(canvas, x, edge-28, 80)
    canvas.create_line(50, front, centre-58, front, fill=MINT, dash=(4, 3), width=2)
    canvas.create_line(50, edge, x-40, edge, fill=GOLD, dash=(4, 3), width=2)
    canvas.create_line(x-40, edge, x+40, edge, fill=GOLD, width=3)
    canvas.create_line(50, edge, 50, front, fill=GOLD, arrow='both', width=2)
    mid = (front+edge)//2
    canvas.create_rectangle(12, mid-12, 88, mid+12, fill='#1c3142', outline='')
    text(50, mid, '%d cm' % cm, GOLD, 17, 'bold')
    label = '棋盘与车体中线对齐'
    if left:
        label = '向车%s偏移 %d cm' % ('左' if left > 0 else '右', abs(left))
    text(146, 49, label, PAPER)
    if left:
        canvas.create_line(x, edge+5, x, edge+27, fill=MINT, dash=(3, 2), width=2)
        canvas.create_line(centre, edge+22, x, edge+22, arrow='last', fill=MINT, width=2)
