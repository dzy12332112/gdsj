"""Interactive X11 calibration panel and a temporary, read-only web fallback."""
import multiprocessing
import os
import queue
import secrets
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from urllib.parse import quote

import cv2
import numpy as np
from calibrate import read_frame
from calibration_diagram import draw_placement


class CalibrationPanel:
    """Tk runs in the display process so taking photos never blocks its event loop."""
    def __init__(self, root, reply, cancel, original=None):
        import tkinter as tk
        self.root, self.reply = root, reply
        self.original = original if original is not None else threading.Event()
        # Leave space for the placement diagram, controls and window chrome.
        self.view_width = max(1, root.winfo_screenwidth()-390)
        self.view_height = max(1, root.winfo_screenheight()-310)
        self.options = ()
        self.serial = -1
        self.last_submit = -1.
        self.last_value = None
        root.title('Jetson Calibration  ·  摄像头标定')
        root.configure(bg='#101b26')
        root.resizable(False, False)
        # Enumerating every X11 font can block for several seconds over an
        # SSH-forwarded display.  Tk will fall back when this family is absent,
        # so keep startup deterministic instead of probing the remote font list.
        self.face = 'Noto Sans CJK SC'
        header = tk.Frame(root, bg='#101b26')
        header.pack(fill='x', padx=18, pady=(12, 10))
        tk.Label(header, text='摄像头标定', bg='#101b26', fg='white',
                 font=(self.face, -20, 'bold')).pack(side='left')
        self.toggle = tk.Button(header, text='查看原图', command=self.toggle_original,
                                bg='#253b4d', fg='white', font=(self.face, -14), takefocus=0)
        self.toggle.pack(side='left', padx=16)
        self.resolution = tk.Label(header, bg='#101b26', fg='#adc6d6', font=(self.face, -14))
        self.resolution.pack(side='left')
        self.stage = tk.Label(header, fg='#71dfc6', bg='#101b26', font=(self.face, -16))
        self.stage.pack(side='right')
        content = tk.Frame(root, bg='#101b26')
        content.pack(padx=18)
        self.view = tk.Label(content, borderwidth=0, bg='#07111c', highlightthickness=0)
        self.view.pack(side='left')
        self.sketch = tk.Canvas(content, width=292, height=360, highlightthickness=0, bg='#1c3142')
        self.sketch.pack(side='right', padx=(12, 0))
        self.diagram = None
        self.hint = tk.Label(root, anchor='w', justify='left', wraplength=940, height=2,
                             fg='white', bg='#101b26', font=(self.face, -18, 'bold'))
        self.hint.pack(fill='x', padx=18, pady=(6, 0))
        self.detail = tk.Label(root, anchor='nw', justify='left', wraplength=940, height=2,
                               fg='#adc6d6', bg='#101b26', font=(self.face, -15))
        self.detail.pack(fill='x', padx=18, pady=(2, 6))
        self.actions = tk.Frame(root, bg='#101b26', height=42)
        self.actions.pack(fill='x', padx=18, pady=(0, 14))
        self.actions.pack_propagate(False)
        self.quit = self.button('退出  Esc', cancel, False)
        self.quit.pack(side='right', fill='y')
        self.buttons = []
        root.protocol('WM_DELETE_WINDOW', cancel)
        root.bind('<Escape>', lambda event: cancel())
        root.bind('<KeyPress>', self.key)

    def button(self, label, command, primary):
        import tkinter as tk
        return tk.Button(self.actions, text=label, command=command, takefocus=0,
                         relief='flat', borderwidth=0, padx=12, cursor='hand2',
                         font=(self.face, -14, 'bold'), activebackground='#c4f5e9',
                         activeforeground='#082620', bg='#6ce4c2' if primary else '#253b4d',
                         fg='#082620' if primary else 'white')

    def key(self, event):
        if event.keysym in ('Return', 'KP_Enter'):
            self.submit('')
        elif event.keysym.lower() == 'q':
            self.quit.invoke()
        else:
            self.submit(event.keysym.lower())
        return 'break'

    def submit(self, value):
        # Consume one response per prompt, even on a double click.
        if value not in self.options or (value == self.last_value and time.monotonic() - self.last_submit < .4):
            return
        self.last_value = value
        self.last_submit = time.monotonic()
        self.options = ()
        for button in self.buttons:
            button.configure(state='disabled')
        self.reply((self.serial, value))

    def show(self, serial, stage, hint, detail, options, diagram=None):
        import tkinter as tk
        if diagram != self.diagram:
            self.diagram = diagram
            if diagram:
                draw_placement(self.sketch, self.face, diagram)
            else:
                self.sketch.delete('all')
        self.stage.configure(text=stage)
        self.hint.configure(text=hint)
        self.detail.configure(text=detail)
        self.serial, self.options = serial, options
        for button in self.buttons:
            button.destroy()
        self.buttons.clear()
        for key, name in options.items():
            suffix = '  Enter' if key == '' else ('  '+key.upper() if len(key) == 1 else '')
            button = self.button(name+suffix, lambda k=key: self.submit(k), not key)
            button.pack(side='left', fill='y', padx=(0, 8))
            self.buttons.append(button)
        if '' not in options:
            label = tk.Label(self.actions, text='停稳自动拍摄，不用按回车' if 's' in options else '处理中，请稍候…', fg='#71dfc6',
                             bg='#101b26', font=(self.face, -14))
            label.pack(side='left', fill='y')
            self.buttons.append(label)
        elif 's' in options and diagram and diagram[0] == 'hand':
            label = tk.Label(self.actions, text='手动模式：橙框与绿框重合后按拍摄', fg='#71dfc6',
                             bg='#101b26', font=(self.face, -14))
            label.pack(side='left', fill='y')
            self.buttons.append(label)

    def toggle_original(self):
        if self.original.is_set():
            self.original.clear()
            self.toggle.configure(text='查看原图')
        else:
            self.original.set()
            self.toggle.configure(text='显示辅助线')

    def draw(self, frame):
        import tkinter as tk
        h, w = frame.shape[:2]
        if not hasattr(self.view, 'image'):
            self.resolution.configure(text='%d × %d' % (w, h))
        scale = min(self.view_width/w, self.view_height/h)
        if scale < 1:
            frame = cv2.resize(frame, (max(1, round(w*scale)), max(1, round(h*scale))))
        image = tk.PhotoImage(data=cv2.imencode('.ppm', frame)[1].tobytes(), format='PPM')
        self.view.configure(image=image)
        self.view.image = image


def display_frames(frames, channel, ready, stop, original):
    try:
        import tkinter as tk
        root = tk.Tk()
        panel = CalibrationPanel(root, channel.send, stop.set, original)
        while not stop.is_set():
            root.update()
            while channel.poll():
                panel.show(*channel.recv())
            try:
                stamp, raw, frame = frames.get(timeout=.03)
            except queue.Empty:
                continue
            if time.monotonic() - stamp > 1 or raw != original.is_set():
                continue
            panel.draw(frame)
            root.update_idletasks()
            if not ready.is_set():
                root.focus_force()
                ready.set()
        root.destroy()
    except (KeyboardInterrupt, EOFError):
        pass
    except Exception as exc:
        # Keep the fallback path visible on headless Jetson runs.  The repr is
        # useful when X11/Tk or a native image codec fails before the panel is
        # ready, while preserving the browser-preview fallback behaviour.
        print('标定窗口无法显示: %r' % (exc,), flush=True)
    finally:
        stop.set()
        channel.close()


class Window:
    def __init__(self, preview):
        ctx = multiprocessing.get_context('spawn')
        self.frames = ctx.Queue(1)
        self.channel, child = ctx.Pipe()
        self.serial = 0
        self.live_pose = None
        self.ready, self.stop = ctx.Event(), ctx.Event()
        self.original = ctx.Event()
        self.process = ctx.Process(target=display_frames,
                                   args=(self.frames, child, self.ready, self.stop, self.original), daemon=True)
        self.process.start()
        child.close()
        self.sender = threading.Thread(target=self.send, args=(preview,), daemon=True)
        self.sender.start()

    def send(self, preview):
        while not self.stop.wait(.08) and self.process.is_alive():
            try:
                raw = self.original.is_set()
                frame = preview.frame(original=raw)
                self.frames.put_nowait((time.monotonic(), raw, frame))
            except queue.Full:
                pass
            except (ValueError, cv2.error):
                if self.ready.is_set():
                    print('预览读帧失败，请检查相机连接。', flush=True)
                self.stop.set()
            except Exception as exc:
                print('预览发送失败: %r' % (exc,), flush=True)
                self.stop.set()

    def check(self):
        if self.stop.is_set() or not self.process.is_alive():
            raise KeyboardInterrupt

    def show(self, stage, message, detail, actions, diagram=None, wait=True):
        self.check()
        # A changing "move / hold" message belongs to the same skippable pose.
        token = (stage, diagram) if not wait else None
        if wait or token != self.live_pose:
            self.serial += 1
        self.live_pose = token
        try:
            self.channel.send((self.serial, stage, message, detail, actions, diagram))
            while actions and wait:
                self.check()
                if self.channel.poll(.1):
                    serial, value = self.channel.recv()
                    if serial == self.serial and value in actions:
                        return value
        except (OSError, EOFError):
            raise KeyboardInterrupt

    def skip_requested(self):
        self.check()
        try:
            while self.channel.poll():
                serial, value = self.channel.recv()
                if serial == self.serial and value == 's':
                    return True
        except (OSError, EOFError):
            raise KeyboardInterrupt
        return False

    def wait_visible(self, timeout=30):
        deadline = time.monotonic() + timeout
        while self.process.is_alive() and not self.stop.is_set() and time.monotonic() < deadline:
            if self.ready.wait(.1):
                return True
        return False

    def close(self):
        self.stop.set()
        self.sender.join()
        self.process.join(1)
        if self.process.is_alive():
            self.process.terminate()
            self.process.join(1)
        self.channel.close()
        self.frames.cancel_join_thread()
        self.frames.close()


PAGE = """<!doctype html><html lang="zh"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta name="referrer" content="no-referrer"><title>Jetson 相机标定</title>
<style>
body{background:#10171e;color:#edf3f7;font:17px system-ui;margin:2vh auto;width:min(96vw,1920px)}
header{display:flex;gap:16px;align-items:center;flex-wrap:wrap}
button,a{font:inherit;color:#63ddc4}button{cursor:pointer;background:#1c3142;border:0;padding:8px 16px}
b{color:#63ddc4}h2{font-size:21px}img{display:block;width:100%;max-height:70vh;object-fit:contain;background:#070c10}
p{line-height:1.6}footer{color:#a4b7c5;font-size:15px}
</style>
<header><h2>Jetson · 摄像头标定</h2><button id="toggle">查看原图</button>
<a href="raw.png" download="jetson.png">保存全幅 PNG</a><b id="status">正在连接</b></header>
<img id="view" alt="等待相机画面"><p id="hint">请查看标定终端</p>
<footer>手持时把棋盘中心移入画面目标框并停稳，位置不符不会拍照。地面阶段在 Jetson 终端按回车。辅助线不会保存。</footer>
<script>
const view=document.querySelector('#view'), state=document.querySelector('#status');
const toggle=document.querySelector('#toggle');
let last=0, original=false;
toggle.onclick=()=>{
 original=!original;
 toggle.textContent=original?'显示辅助线':'查看原图';
};
view.onload=()=>{
 last=Date.now();state.textContent='实时预览 · '+view.naturalWidth+' × '+view.naturalHeight;view.style.opacity=1;
};
async function refresh(){
 const controller=new AbortController(), timer=setTimeout(()=>controller.abort(),3500);
 const raw=original;
 try{
  const r=await fetch(raw?'raw.jpg':'frame.jpg',{cache:'no-store',signal:controller.signal});
  if(!r.ok)throw Error();
  const blob=await r.blob(), previous=view.src;
  if(raw!==original)return;
  view.src=URL.createObjectURL(blob);
  if(previous)URL.revokeObjectURL(previous);
  document.querySelector('#hint').textContent=decodeURIComponent(r.headers.get('X-Hint'));
 }catch(e){state.textContent='连接中断或标定已结束';view.style.opacity=.35}
 finally{clearTimeout(timer);setTimeout(refresh,90)}
}
setInterval(()=>{if(last && Date.now()-last>2000){state.textContent='画面已暂停';view.style.opacity=.35}},500);
refresh();
</script></html>""".encode('utf8')


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_GET(self):
        preview = self.server.preview
        if self.client_address[0] not in preview.allowed:
            return self.send_error(403)
        if self.path == preview.path:
            mime, body = 'text/html; charset=utf-8', PAGE
        elif self.path in (preview.path+'frame.jpg', preview.path+'raw.jpg', preview.path+'raw.png'):
            try:
                if self.path.endswith('raw.png'):
                    mime, body = 'image/png', preview.png()
                else:
                    mime, body = 'image/jpeg', preview.jpeg(original=self.path.endswith('raw.jpg'))
            except (ValueError, cv2.error):
                return self.send_error(503)
        else:
            return self.send_error(404)
        self.send_response(200)
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Type', mime)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('X-Hint', quote(preview.hint))
        self.end_headers()
        self.wfile.write(body)


class Server(HTTPServer):
    def get_request(self):
        sock, addr = super().get_request()
        sock.settimeout(1)
        return sock, addr


class Preview:
    def __init__(self, stream, size, port=0, auto_window=False):
        self.stream, self.size = stream, size
        self.lock = threading.Lock()
        self.hint = '等待摆板'
        self.banner = ''
        self.stage = '准备'
        self.detail = ''
        self.diagram = ('hand', 0, '将棋盘放在画面中央')
        # Show the first centre target even before the operator chooses auto
        # or manual capture.  Later poses replace this outline explicitly.
        w = .42
        h = w * float(size[0]) / float(size[1]) / (8.0 / 5.0)
        self.guide_shape = ((.5-w/2, .5-h/2), (.5+w/2, .5-h/2),
                            (.5+w/2, .5+h/2), (.5-w/2, .5+h/2))
        self.guide_points = None
        self._live_points = None
        self._detect_at = 0.
        self.guide_ok = False
        self.guide_label = ''
        self.window = self.url = None
        if auto_window and os.environ.get('DISPLAY'):
            print('正在打开 Jetson Calibration 实时窗口…', flush=True)
            try:
                self.window = Window(self)
                if self.window.wait_visible():
                    return
            except (OSError, RuntimeError) as exc:
                print('图形窗口启动失败', exc)
            except BaseException:
                if self.window:
                    self.window.close()
                raise
            if self.window:
                self.window.close()
                self.window = None
        if auto_window:
            print('未能显示窗口。请开启 MobaXterm 的 X server，通过 ssh -X 重新连接。已切换至网页预览。')
        ssh = os.environ.get('SSH_CONNECTION', '').split()
        host = ssh[2] if len(ssh) == 4 else '127.0.0.1'
        self.allowed = {ssh[0]} if len(ssh) == 4 else {host}
        self.path = '/'+secrets.token_urlsafe(18)+'/'
        class Listener(Server):
            address_family = socket.AF_INET6 if ':' in host else socket.AF_INET
        self.server = Listener((host, port), Handler)
        self.server.preview = self
        self.url = 'http://%s:%d%s' % ('['+host+']' if ':' in host else host,
                                       self.server.server_port, self.path)
        self.thread = threading.Thread(target=self.server.serve_forever, args=(.1,), daemon=True)
        self.thread.start()

    def show(self, message, actions=None, wait=True):
        self.hint = message
        if self.window:
            return self.window.show(self.stage, message, self.detail, actions or {},
                                    diagram=self.diagram, wait=wait)

    def read(self):
        if self.window and threading.current_thread() is threading.main_thread():
            self.window.check()
        with self.lock:
            return self.stream.read()

    def set_guide(self, box, points=None, valid=False, label=''):
        """Set the target checkerboard outline and last detected board."""
        with self.lock:
            if box is None:
                self.guide_shape = None
            elif len(box) == 4 and all(not hasattr(v, '__iter__') for v in box):
                left, top, right, bottom = (float(v) for v in box)
                self.guide_shape = ((left, top), (right, top), (right, bottom), (left, bottom))
            else:
                self.guide_shape = tuple(tuple(float(v) for v in point) for point in box)
            self.guide_points = np.asarray(points).reshape(-1, 2).tolist() if points is not None else None
            self.guide_ok = bool(valid)
            self.guide_label = label or ''

    @staticmethod
    def _dashed_line(frame, start, end, color, dash=10, gap=6):
        import math
        x1, y1 = start
        x2, y2 = end
        length = max(1., math.hypot(x2-x1, y2-y1))
        ux, uy = (x2-x1)/length, (y2-y1)/length
        distance = 0.
        while distance < length:
            a = (round(x1+ux*distance), round(y1+uy*distance))
            b = (round(x1+ux*min(distance+dash, length)),
                 round(y1+uy*min(distance+dash, length)))
            cv2.line(frame, a, b, color, 2, cv2.LINE_AA)
            distance += dash+gap

    def frame(self, *, original=False):
        raw = read_frame(self, self.size)
        if original:
            return raw
        # The recorder owns a reference to raw. Only annotate the display copy.
        frame = raw.copy()
        w, h = self.size
        with self.lock:
            guide_shape = self.guide_shape
            guide_points = self.guide_points
            live_points = self._live_points
            detect_at = self._detect_at
            guide_label = self.guide_label
        now = time.monotonic()
        if guide_shape is not None and guide_points is None:
            if now - detect_at >= .12:
                # Limit only the fast, advisory corner search. Photos, fitting
                # and both video feeds retain every pixel of the USB image.
                sample = raw if w <= 960 else cv2.resize(raw, (960, round(h*960/w)))
                gray = cv2.cvtColor(sample, cv2.COLOR_BGR2GRAY)
                found, points = cv2.findChessboardCorners(gray, (9, 6),
                                                          cv2.CALIB_CB_FAST_CHECK)
                detected = None
                if found:
                    scale = np.asarray((w/gray.shape[1], h/gray.shape[0]))
                    detected = (points.reshape(-1, 2)*scale).tolist()
                with self.lock:
                    self._detect_at = now
                    self._live_points = detected
                    live_points = detected
            guide_points = live_points
        color = (175, 225, 50)
        for x in range(0, w, 20):
            cv2.line(frame, (x, h//2), (x+8, h//2), color, 1)
        for y in range(0, h, 20):
            cv2.line(frame, (w//2, y), (w//2, y+8), color, 1)
        if guide_shape is not None:
            target = [(round(point[0]*w), round(point[1]*h)) for point in guide_shape]
            # Orange dashed outline is the requested pose. Green solid outline
            # below is the board found by the corner detector.
            target_color = (0, 165, 255)
            for start, end in zip(target, target[1:]+target[:1]):
                self._dashed_line(frame, start, end, target_color)
            centre = tuple(np.asarray(target, dtype=int).mean(axis=0).round().astype(int))
            cv2.line(frame, (centre[0]-12, centre[1]),
                     (centre[0]+12, centre[1]), target_color, 1, cv2.LINE_AA)
            cv2.line(frame, (centre[0], centre[1]-12),
                     (centre[0], centre[1]+12), target_color, 1, cv2.LINE_AA)
            if guide_points:
                points = [(round(p[0]), round(p[1])) for p in guide_points]
                outline = np.asarray([points[0], points[8], points[-1], points[-9]], dtype='int32')
                found_color = (75, 220, 110)
                cv2.polylines(frame, [outline], True, found_color, 2, cv2.LINE_AA)
            # Separate the labels even when both outlines coincide.
            cv2.putText(frame, 'TARGET', (8, h-10), cv2.FONT_HERSHEY_SIMPLEX,
                        .52, target_color, 1, cv2.LINE_AA)
            if guide_points:
                cv2.putText(frame, 'FOUND', (90, h-10), cv2.FONT_HERSHEY_SIMPLEX,
                            .52, found_color, 1, cv2.LINE_AA)
            if guide_label:
                cv2.putText(frame, guide_label, (175, h-10),
                            cv2.FONT_HERSHEY_SIMPLEX, .52, target_color, 1, cv2.LINE_AA)
        banner = self.banner
        if banner:
            cv2.rectangle(frame, (0, 0), (335, 29), (22, 30, 35), -1)
            cv2.putText(frame, banner, (8, 21), cv2.FONT_HERSHEY_SIMPLEX, .55, color, 1, cv2.LINE_AA)
        return frame

    def jpeg(self, original=False):
        frame = self.frame(original=original)
        ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 92])
        if not ok:
            raise ValueError('JPEG encoding failed')
        return buf.tobytes()

    def png(self):
        ok, buf = cv2.imencode('.png', self.frame(original=True))
        if not ok:
            raise ValueError('PNG encoding failed')
        return buf.tobytes()

    def close(self):
        if self.window:
            self.window.close()
            return
        self.server.shutdown()
        self.server.server_close()
        self.thread.join()
