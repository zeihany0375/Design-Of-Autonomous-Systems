"""Throwaway live camera viewer for the Pi: open http://<pi>:8080 in a browser.

Runs rpicam-vid (MJPEG) for 10 minutes and always serves the newest frame,
so a slow network drops frames instead of building up delay.
"""
import os
import subprocess
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

W, H, FPS, QUALITY, SECONDS, PORT = 640, 480, 30, 90, 600, 8080
CMD = ['rpicam-vid', '-n', '-t', str(SECONDS * 1000), '--width', str(W),
       '--height', str(H), '--framerate', str(FPS), '--rotation', '180',
       '--codec', 'mjpeg', '-q', str(QUALITY), '-o', '-']

latest = None
seq = 0
cond = threading.Condition()


def reader():
    global latest, seq
    proc = subprocess.Popen(CMD, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
    buf = b''
    while True:
        chunk = proc.stdout.read1(65536)  # return as soon as data arrives
        if not chunk:
            break
        buf += chunk
        while True:
            s = buf.find(b'\xff\xd8')
            e = buf.find(b'\xff\xd9', s + 2) if s >= 0 else -1
            if s < 0 or e < 0:
                break
            frame, buf = buf[s:e + 2], buf[e + 2:]
            with cond:
                latest, seq = frame, seq + 1
                cond.notify_all()
    print('camera stopped, exiting', flush=True)
    os._exit(0)


PAGE = (b'<html><body style="margin:0;background:#111;color:#ccc;font-family:sans-serif">'
        b'<p style="margin:8px">Pi camera live view (640x480, rotated 180)</p>'
        b'<img src="/stream" style="max-width:100%"></body></html>')


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_GET(self):
        if self.path != '/stream':
            self.send_response(200)
            self.send_header('Content-Type', 'text/html')
            self.end_headers()
            self.wfile.write(PAGE)
            return
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.send_header('Cache-Control', 'no-cache')
        self.end_headers()
        last = -1
        try:
            while True:
                with cond:
                    cond.wait_for(lambda: seq != last, timeout=5)
                    frame, last = latest, seq
                if frame is None:
                    continue
                self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                 + str(len(frame)).encode() + b'\r\n\r\n' + frame + b'\r\n')
        except (BrokenPipeError, ConnectionResetError):
            pass


threading.Thread(target=reader, daemon=True).start()
print(f'ready on port {PORT}', flush=True)
ThreadingHTTPServer(('0.0.0.0', PORT), Handler).serve_forever()
