"""Loopback-only live Gazebo viewport for WSL without a working X server."""
import io
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess as sp
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from tempfile import TemporaryDirectory

from PIL import Image
from world import ET, HERE, generate, plugin

urdf = ET.parse(HERE / 'go2_arm.urdf')
limits = {j.get('name'): tuple(float(j.find('limit').get(k)) for k in ('lower', 'upper'))
          for j in urdf.findall("joint[@type='revolute']") if j.get('name').startswith(('arm_', 'finger_'))}


def read_frames(bridge, server):
    while True:
        data = bridge.stdout.read(768*640*3)
        if len(data) != 768*640*3:
            return
        jpg = io.BytesIO()
        Image.frombytes("RGB", (768, 640), data).save(jpg, 'JPEG', quality=89)
        server.frame = (time.monotonic(), jpg.getvalue())


class View(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def respond(self, code, mime, data=b''):
        self.send_response(code)
        self.send_header('Content-Type', mime)
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path == '/':
            self.respond(200, 'text/html; charset=utf-8', (HERE / 'live.html').read_bytes())
        elif self.path == '/frame':
            stamp, frame = self.server.frame
            self.respond(200 if time.monotonic()-stamp < 4 else 503, 'image/jpeg', frame)
        else:
            self.send_error(404)

    def do_POST(self):
        if (self.path != '/target' or self.headers.get('Origin') != self.server.url
                or self.headers.get('Content-Type') != 'application/json'):
            return self.send_error(403)
        try:
            length = int(self.headers.get('Content-Length', '0'))
            if not 0 < length < 512:
                raise ValueError()
            targets = json.loads(self.rfile.read(length))
            if not isinstance(targets, dict):
                raise ValueError()
            for name, value in targets.items():
                low, high = limits[name]
                if type(value) not in (int, float) or not low <= value <= high:
                    raise ValueError()
        except (ValueError, KeyError):
            return self.send_error(400)
        self.server.bridge.stdin.write(''.join(f'{n} {v}\n' for n,v in targets.items()).encode())
        self.server.bridge.stdin.flush()
        self.respond(204, 'text/plain')


def run(folder, server):
    os.environ.pop("DISPLAY", None)
    os.environ.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")
    scene = generate("--free" in sys.argv, "--cad" in sys.argv)
    world = scene.find("world")
    plugin(world, "sensors", "Sensors", render_engine="ogre2")
    world.append(ET.fromstring("""<model name="overview"><static>true</static>
      <pose>1.04 -1.57 0.93 0 0.235 2.096</pose>
      <link name="body"><sensor name="camera" type="camera">
        <camera><horizontal_fov>0.86</horizontal_fov>
          <image><width>768</width><height>640</height><format>R8G8B8</format></image>
          <clip><near>0.05</near><far>20</far></clip></camera>
        <always_on>1</always_on><update_rate>10</update_rate>
        <topic>arm_overview</topic>
      </sensor></link></model>"""))
    path = folder / 'live.sdf'
    ET.ElementTree(scene).write(path, encoding='utf-8')
    bridge = HERE / '__pycache__' / 'camera'
    bridge.parent.mkdir(exist_ok=True)
    if not bridge.exists() or bridge.stat().st_mtime < (HERE/'camera.cc').stat().st_mtime:
        print('Building the Gazebo camera bridge…', flush=True)
        flags = sp.check_output(['pkg-config','--cflags','--libs','ignition-transport11'],text=True)
        sp.run(['g++',str(HERE/'camera.cc'),'-o',str(bridge), *flags.split()], check=True)
    server.frame = (0, b'')
    server.url = 'http://127.0.0.1:' + str(server.server_port)
    server.timeout = .35
    print('Starting Gazebo. Live view at', server.url, ' • Ctrl+C to stop', flush=True)
    processes = []
    try:
        p = sp.Popen([str(bridge)], stdin=sp.PIPE, stdout=sp.PIPE, start_new_session=True)
        processes.append(p)
        server.bridge = p
        threading.Thread(target=read_frames, args=(p, server), daemon=True).start()
        sim = sp.Popen(['ign','gazebo','--headless-rendering','-s','-r',str(path)], start_new_session=True)
        processes.append(sim)
        start = time.monotonic()
        ready = False
        while all(proc.poll() is None for proc in processes):
            if not ready and server.frame[0]:
                ready = True
                print('Live camera ready', server.url, flush=True)
                if shutil.which('explorer.exe') and not os.getenv('GO2_NO_OPEN'):
                    sp.Popen(['explorer.exe',server.url], cwd='/mnt/c', stderr=sp.DEVNULL)
            if not ready and time.monotonic()-start > 50:
                raise RuntimeError('No camera frame in 50 seconds. Check EGL and Gazebo output.')
            server.handle_request()
        raise RuntimeError('Gazebo or its camera bridge exited')
    finally:
        for proc in reversed(processes):
            if proc.poll() is None:
                os.killpg(proc.pid,signal.SIGINT)
                try:
                    proc.wait(timeout=5)
                except sp.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGKILL)
                    proc.wait()


if __name__ == '__main__':
    try:
        with TemporaryDirectory() as tmp, ThreadingHTTPServer(('127.0.0.1',8765),View) as http:
            run(Path(tmp), http)
    except KeyboardInterrupt:
        pass
    except OSError as error:
        if error.errno != 98:
            raise
        sys.exit('Port 8765 is busy. If already running, open http://127.0.0.1:8765')

