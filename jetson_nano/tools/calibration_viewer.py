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


def main():
    root = tk.Tk()
    root.withdraw()
    url = sys.argv[1] if len(sys.argv) > 1 else simpledialog.askstring(
        'Jetson 相机标定', '粘贴标定终端输出的完整 http 预览链接')
    if not url or not url.strip().startswith('http://'):
        return
    url = url.strip().rstrip('/')+'/frame.jpg'
    root.title('Jetson 相机标定')
    root.configure(bg='#121c26')
    status = tk.Label(root, text='正在接收画面…', font=('Microsoft YaHei', 13),
                      fg='#68ebcf', bg='#121c26', pady=10)
    status.pack()
    view = tk.Label(root, bg='#121c26')
    view.pack()
    tk.Label(root, text='此窗口仅预览。橙框是目标位置，绿框是实时识别结果。手持阶段按两框重合后拍摄，地面阶段在终端按回车。',
             font=('Microsoft YaHei', 11), fg='white', bg='#121c26', pady=10).pack()
    root.geometry('+25+30')
    root.deiconify()
    root.attributes('-topmost', True)
    root.after(2500, lambda: root.attributes('-topmost', False))
    frames = queue.Queue(1)

    def receive():
        client = build_opener(ProxyHandler({}))
        while True:
            try:
                with client.open(url, timeout=4) as response:
                    hint = unquote(response.headers.get('X-Hint', ''))
                    image = Image.open(io.BytesIO(response.read()))
                    image.load()
                frames.put((image, hint))
                time.sleep(.075)
            except (OSError, ValueError) as exc:
                frames.put((None, '连接中断，请检查标定终端是否仍在运行。'+str(exc)))
                time.sleep(1)

    count = 0
    def update():
        nonlocal count
        try:
            image, hint = frames.get_nowait()
            status.config(text=hint)
            if image is not None:
                view.image = ImageTk.PhotoImage(image)
                view.config(image=view.image)
                count += 1
                if count in (1, 5, 15) or count % 100 == 0:
                    root.title('Jetson 相机标定 · 实时预览 · %d 帧' % count)
            else:
                view.config(image='')
                root.title('Jetson 相机标定 · 正在重连')
        except queue.Empty:
            pass
        root.after(30, update)

    threading.Thread(target=receive, daemon=True).start()
    update()
    root.mainloop()


if __name__ == '__main__':
    main()
