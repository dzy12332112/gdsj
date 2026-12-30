"""A4 vector target. Coordinates in millimetres, origin at bottom left."""
import argparse
from pathlib import Path

from reportlab.pdfgen.canvas import Canvas
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib.units import mm

def compensated(target, measured):
    """Keep A4 unchanged, scaling only the target geometry and the two rulers."""
    factor = 100. / measured
    pitch = 23. * factor
    left, bottom = 148.5-5*pitch, 105-3.5*pitch
    c = Canvas(str(target), pagesize=(297*mm, 210*mm), invariant=1)
    c.setTitle('OMNI / A4 / 23 mm / %.2f mm print correction' % measured)
    c.scale(mm, mm)
    for i in range(10):
        for j in range(7):
            if (i+j) % 2 == 0:
                c.rect(left+pitch*i, bottom+pitch*j, pitch, pitch, fill=1, stroke=0)
    c.setFont('CN', 3.4)
    c.setLineWidth(.27)
    c.drawString(12, 198, '补偿版   /   原尺实测 %g mm' % measured)
    c.drawRightString(285, 198, '远端   /   沿用上次打印设置')
    c.drawString(12, 8.5, '近端   /   外参 推杆前沿到黑格近边 400 mm')
    c.drawRightString(285, 8.5, '实印黑白区 230 × 161 mm   /   格距 23 mm')
    c.drawCentredString(148.5, 7.4, '车体中线')
    c.line(148.5, 11.5, 148.5, bottom-2.5)
    for x in (12.5, 284.5):
        c.line(x-4, bottom, x+4, bottom)
        c.line(x, bottom-2.5, x, bottom+2.5)
    for x, y, angle in ((148.5, 198.5, 0), (12.5, 105, 90)):
        c.saveState()
        c.translate(x, y)
        c.rotate(angle)
        c.line(-50*factor, 0, 50*factor, 0)
        for i in range(-5, 6):
            c.line(10*i*factor, 0, 10*i*factor, 3.2 if i % 5 == 0 else 1.6)
        c.setFont('CN', 3.1)
        c.drawCentredString(0, -4.1, '100 mm')
        c.restoreState()
    c.translate(282, 105)
    c.rotate(90)
    c.drawCentredString(0, 0, '打印后横竖两尺均应为 100 mm')
    c.showPage()
    c.save()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('font', nargs='?', default='C:/Windows/Fonts/Deng.ttf')
    parser.add_argument('--measured-mm', type=float, help='Printed length of the original 100 mm ruler')
    args = parser.parse_args()
    target = Path(__file__).resolve().parent / 'output/pdf/board_A4.pdf'
    target.parent.mkdir(exist_ok=True, parents=True)
    pdfmetrics.registerFont(TTFont('CN', args.font))
    if args.measured_mm is not None:
        if not 92 <= args.measured_mm <= 100:
            parser.error('Use 92..100 mm so the enlarged target fits inside the page margins.')
        suffix = ('%g' % args.measured_mm).replace('.', 'p')
        compensated(target.with_name('board_A4_compensated_'+suffix+'.pdf'), args.measured_mm)
        raise SystemExit(0)
    c = Canvas(str(target), pagesize=(297*mm, 210*mm), invariant=1)
    c.setTitle('OMNI  /  A4  /  23 mm')
    c.scale(mm, mm)
    for i in range(10):
        for j in range(7):
            if (i+j) % 2 == 0:
                c.rect(33.5+23*i, 24.5+23*j, 23, 23, fill=1, stroke=0)
    c.setLineWidth(.32)
    c.setFont('CN', 3.6)
    c.drawString(13, 196, 'A4 横向   /   原尺寸 100%   /   每格 23 mm')
    c.drawRightString(284, 196, '远端    ·    车头朝向此边')
    c.line(98.5, 197, 198.5, 197)
    for i in range(11):
        x = 98.5+10*i
        c.line(x, 197, x, 199 if i % 5 else 201)
    c.drawCentredString(148.5, 192, '100 mm 校验尺')
    c.drawCentredString(148.5, 9, '车体中线')
    c.drawString(13, 10, '近端    /    外参  推杆前沿到黑格近边 400 mm')
    c.drawRightString(284, 10, '量到黑格近边，勿量到纸边')
    for x in (23, 274):
        c.line(x-6, 24.5, x+6, 24.5)
        c.line(x, 22, x, 27)
        c.line(x, 166, x, 182)
        c.line(x, 182, x-2, 177)
        c.line(x, 182, x+2, 177)
    c.line(148.5, 14, 148.5, 21)
    c.line(146.8, 18, 148.5, 21)
    c.line(150.2, 18, 148.5, 21)
    c.showPage()
    c.save()
