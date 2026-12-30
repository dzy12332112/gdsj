"""Show the current Jetson calibration stream in a native PC window."""
import io
import queue
import sys
import threading
import time
import tkinter as tk
from tkinter import simpledialog
from urllib.parse import unquote
from urllib.request import build_opener, ProxyHandler
from PIL import Image, ImageTk


def fit_image(image, width, height):
    """Fit a display copy inside the label, always starting from the received frame."""
    scale = min(width / image.width, height / image.height)
    if scale >= 1:
        return image
    size = max(1, round(image.width * scale)), max(1, round(image.height * scale))
    return image.resize(size, Image.BILINEAR)


def main():
    root = tk.Tk()
    root.withdraw()
    url = sys.argv[1] if len(sys.argv) > 1 else simpledialog.askstring(
        'Jetson 相机标定', '粘贴标定终端输出的完整 http 预览链接')
    if not url or not url.strip().startswith('http://'):
        return
    url = url.strip().rstrip('/')+'/'
    root.title('Jetson 相机标定')
    root.configure(bg='#121c26')
    raw = threading.Event()
    current = None
    guide = '橙框是目标位置，绿框是实时识别结果。手持阶段按两框重合后拍摄，地面阶段在终端按回车。'

    def draw(event=None):
        if current is not None:
            image = fit_image(current, view.winfo_width(), view.winfo_height())
            view.image = ImageTk.PhotoImage(image)
            view.config(image=view.image)

    def toggle():
        nonlocal current
        if raw.is_set():
            raw.clear()
        else:
            raw.set()
        switch.config(text='显示辅助线' if raw.is_set() else '查看原图')
        help_text.config(text='原图不显示辅助线。切回标定预览可查看目标位置和识别结果。' if raw.is_set() else guide)
        current = None
        view.config(image='')
        status.config(text='正在切换画面…')

    toolbar = tk.Frame(root, bg='#121c26')
    toolbar.pack(fill='x', padx=12, pady=8)
    switch = tk.Button(toolbar, text='查看原图', command=toggle, font=('Microsoft YaHei', 12, 'bold'),
                       bg='#68ebcf', fg='#121c26', padx=12)
    switch.pack(side='right')
    status = tk.Label(toolbar, text='正在接收画面…', font=('Microsoft YaHei', 13),
                      fg='#68ebcf', bg='#121c26')
    status.pack(fill='x')
    help_text = tk.Label(root, text=guide, font=('Microsoft YaHei', 11),
                         fg='white', bg='#121c26', pady=8)
    help_text.pack(side='bottom', fill='x', padx=12)
    help_text.bind('<Configure>', lambda event: help_text.config(wraplength=event.width))
    view = tk.Label(root, bg='#121c26', borderwidth=0, highlightthickness=0)
    view.pack(fill='both', expand=True)
    view.bind('<Configure>', draw)
    root.geometry('%dx%d+25+30' % (min(1920, root.winfo_screenwidth()-60),
                                   min(1230, root.winfo_screenheight()-120)))
    root.deiconify()
    root.attributes('-topmost', True)
    root.after(2500, lambda: root.attributes('-topmost', False))
    frames = queue.Queue(1)

    def receive():
        client = build_opener(ProxyHandler({}))
        while True:
            original = raw.is_set()
            try:
                with client.open(url + ('raw.jpg' if original else 'frame.jpg'), timeout=4) as response:
                    hint = unquote(response.headers.get('X-Hint', ''))
                    image = Image.open(io.BytesIO(response.read()))
                    image.load()
                frames.put((original, image, hint))
                time.sleep(.075)
            except (OSError, ValueError) as exc:
                frames.put((original, None, '连接中断，请检查标定终端是否仍在运行。'+str(exc)))
                time.sleep(1)

    count = 0
    def update():
        nonlocal count, current
        try:
            original, image, hint = frames.get_nowait()
        except queue.Empty:
            pass
        else:
            # A request started before a mode change may finish after it.
            if original != raw.is_set():
                root.after(30, update)
                return
            status.config(text=hint)
            current = image
            if image is not None:
                draw()
                count += 1
                root.title('Jetson 相机标定 · %s · %d×%d · %d 帧' %
                           ('原图' if original else '标定预览', image.width, image.height, count))
            else:
                view.config(image='')
                root.title('Jetson 相机标定 · 正在重连')
        root.after(30, update)

    threading.Thread(target=receive, daemon=True).start()
    update()
    root.mainloop()


if __name__ == '__main__':
    main()
