"""
phone_joy.py — ใช้มือถือเป็นจอยบังคับหุ่นยนต์ในแบบจำลอง 3D ผ่าน Wi-Fi

คอมพิวเตอร์เปิดเว็บเซิร์ฟเวอร์เล็ก ๆ (ไลบรารีมาตรฐานของ Python เท่านั้น)
มือถือที่อยู่ใน Wi-Fi เดียวกันเปิดเบราว์เซอร์ไปที่ http://<IP คอม>:<พอร์ต>/?k=<รหัส>
แล้วจะได้หน้าจอยสัมผัส ส่งคำสั่ง 20 ครั้ง/วินาที

ความปลอดภัย:
  * ต้องมีรหัส 4 หลัก (สุ่มทุกครั้งที่เปิด) คนอื่นในเครือข่ายเดียวกันบังคับไม่ได้ถ้าไม่รู้รหัส
  * Dead-man: ถ้าไม่ได้รับคำสั่งเกิน 0.4 วินาที (หลุด Wi-Fi / ปิดจอ) หุ่นยนต์หยุดเอง
"""
import json
import os
import random
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

from i18n import tr, get_lang
import watermark
WM = watermark.require("ffc4630ae4941800cd845021")

DEADMAN = 0.4          # วินาที
PORTS = range(8765, 8776)
TOKEN_FILE = os.path.join(os.path.expanduser("~"), ".drive_sim_phone.json")


def load_token():
    """รหัสคงที่ (เก็บในไฟล์) เพื่อให้ไอคอนแอปบนมือถือใช้ได้ทุกครั้ง ไม่ต้องสแกน/พิมพ์ใหม่"""
    try:
        with open(TOKEN_FILE, encoding="utf-8") as f:
            t = json.load(f).get("token", "")
        if len(t) == 4 and t.isdigit():
            return t
    except (OSError, ValueError, AttributeError):
        pass
    t = f"{random.SystemRandom().randint(0, 9999):04d}"
    try:
        with open(TOKEN_FILE, "w", encoding="utf-8") as f:
            json.dump({"token": t}, f)
    except OSError:
        pass
    return t


def new_token():
    try:
        os.remove(TOKEN_FILE)
    except OSError:
        pass
    return load_token()


def _png(size):
    """ไอคอนแอป (PNG) วาดด้วยโค้ด ไม่ต้องใช้ไลบรารีภาพ: พื้นน้ำเงินเข้ม + จอยวงกลม + ปุ่มแดง"""
    import struct
    import zlib
    rows = []
    c = size / 2
    for y in range(size):
        row = bytearray([0])
        for x in range(size):
            dx, dy = x - c + 0.5, y - c + 0.5
            r = (dx * dx + dy * dy) ** 0.5
            col = (20, 23, 26)
            # มุมมน
            k = size * 0.22
            qx, qy = max(abs(dx) - (c - k), 0), max(abs(dy) - (c - k), 0)
            if (qx * qx + qy * qy) ** 0.5 > k:
                col = (0, 0, 0, 0)
            else:
                if r < size * 0.36:
                    col = (43, 48, 53)
                if abs(r - size * 0.36) < size * 0.025:
                    col = (116, 192, 252)
                if r < size * 0.17:
                    col = (25, 113, 194)
                if ((x - size * 0.78) ** 2 + (y - size * 0.22) ** 2) ** 0.5 < size * 0.09:
                    col = (201, 42, 42)
            row += bytes(col if len(col) == 4 else col + (255,))
        rows.append(bytes(row))
    raw = zlib.compress(b"".join(rows), 9)

    def chunk(t, d):
        return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xffffffff)
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", size, size, 8, 6, 0, 0, 0))
            + chunk(b"IDAT", raw) + chunk(b"IEND", b""))


_ICONS = {}


def icon(size):
    if size not in _ICONS:
        _ICONS[size] = _png(size)
    return _ICONS[size]


def local_ips():
    """IPv4 ของเครื่องนี้ทั้งหมด (ยกเว้น 127.x) — เรียงให้ IP ที่ใช้ออกเน็ตขึ้นก่อน"""
    ips = []
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))
        ips.append(s.getsockname()[0])
        s.close()
    except OSError:
        pass
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = info[4][0]
            if ip not in ips:
                ips.append(ip)
    except OSError:
        pass
    ips = [ip for ip in ips if not ip.startswith(("127.", "169.254."))]
    return ips or ["127.0.0.1"]


def ip_kinds():
    """{ip: "Wi-Fi" | "USB"} จาก ipconfig /all (Windows) — ใช้จัดลำดับและติดป้ายลิงก์"""
    import subprocess
    import sys
    if sys.platform != "win32":
        return {}
    try:
        out = subprocess.run(["ipconfig", "/all"], capture_output=True, timeout=4,
                             creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0)).stdout
    except (OSError, subprocess.SubprocessError):
        return {}
    kinds, block = {}, []

    def flush():
        text = " ".join(block).lower()
        kind = ("USB" if ("remote ndis" in text or "rndis" in text or "usb" in text)
                else "Wi-Fi" if ("wireless" in text or "wi-fi" in text or "wlan" in text) else None)
        if kind:
            for line in block:
                if "IPv4" in line and ":" in line:
                    kinds[line.rsplit(":", 1)[1].split("(")[0].strip()] = kind
    for line in out.decode("mbcs", "ignore").splitlines():
        if line and not line[0].isspace():                 # หัวข้อการ์ดเครือข่ายใหม่
            flush()
            block = []
        block.append(line)
    flush()
    return kinds


class _Server(ThreadingHTTPServer):
    """จองพอร์ตแบบเฉพาะตัว: บน Windows ถ้าใช้ SO_REUSEADDR โปรแกรมที่เปิดซ้ำจะ bind พอร์ตเดียวกันได้
    โดยไม่ error แล้วมือถือจะไปต่อกับโปรแกรมเก่า จึงปิด reuse และใช้ SO_EXCLUSIVEADDRUSE แทน"""
    allow_reuse_address = False
    daemon_threads = True

    def server_bind(self):
        if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
            self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
        super().server_bind()


class PhoneServer:
    def __init__(self):
        self.token = load_token()
        self.lock = threading.Lock()
        self.cmd = {"mode": "game", "jx": 0.0, "jy": 0.0, "L": 0.0, "R": 0.0, "rot": 0.0, "flip": 0.0,
                    "cx": 0.0, "cy": 0.0}
        self.last = 0.0
        self.clients = {}            # ip -> เวลาล่าสุด
        self.actions = []
        self.telemetry = {}
        self.httpd = None
        self.port = None

    # -------------------------------------------------------- เปิด/ปิด
    def start(self):
        srv = self
        last_err = None
        for port in PORTS:
            try:
                self.httpd = _Server(("0.0.0.0", port), _make_handler(srv))
                self.port = port
                break
            except OSError as e:
                last_err = e
        if not self.httpd:
            raise OSError(f"เปิดพอร์ต {PORTS.start}-{PORTS.stop - 1} ไม่ได้: {last_err}")
        self.httpd.daemon_threads = True
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        return self

    def stop(self):
        if self.httpd:
            self.httpd.shutdown()
            self.httpd.server_close()
            self.httpd = None

    def urls(self, labelled=False):
        """ลิงก์สำหรับมือถือ — USB tethering ขึ้นก่อน (เสถียรสุด) ตามด้วย Wi-Fi"""
        kinds = ip_kinds()
        order = {"USB": 0, "Wi-Fi": 1}
        ips = sorted(local_ips(), key=lambda ip: order.get(kinds.get(ip), 2))
        out = []
        for ip in ips:
            u = f"http://{ip}:{self.port}/?k={self.token}"
            out.append(f"{kinds.get(ip, 'อื่น ๆ'):<6} {u}" if labelled else u)
        return out

    # -------------------------------------------------------- ใช้จากแบบจำลอง
    def command(self):
        """คืน dict คำสั่งล่าสุด ถ้ามาภายใน DEADMAN วินาที ไม่งั้นคืน None (หุ่นยนต์หยุด)
        mode "game": จอยเดียว jy = เดินหน้า/ถอย, jx = เลี้ยว (Mecanum = สไลด์ข้าง), rot = หมุนตัว
        mode "tank": L, R = ข้างซ้าย/ขวา (สไลเดอร์)
        ทั้งสองแบบ: flip = Flipper, cx/cy = หมุนกล้อง ซ้าย-ขวา/ขึ้น-ลง (อัตรา -1..1)"""
        with self.lock:
            if time.time() - self.last > DEADMAN:
                return None
            return dict(self.cmd)

    def pop_actions(self):
        with self.lock:
            a, self.actions = self.actions, []
            return a

    def n_clients(self):
        now = time.time()
        with self.lock:
            return sum(1 for t in self.clients.values() if now - t < 2.0)

    def set_telemetry(self, d):
        with self.lock:
            self.telemetry = d

    # -------------------------------------------------------- รับจากมือถือ
    def _receive(self, ip, data):
        def num(k, lo=-1.0, hi=1.0):
            try:
                v = float(data.get(k, 0))
            except (TypeError, ValueError):
                return 0.0
            return max(lo, min(hi, v)) if v == v else 0.0     # ตัด NaN
        with self.lock:
            self.cmd = {"mode": "tank" if data.get("mode") == "tank" else "game",
                        "jx": num("jx"), "jy": num("jy"), "L": num("L"), "R": num("R"),
                        "rot": num("rot"), "flip": num("flip"), "cx": num("cx"), "cy": num("cy")}
            self.last = time.time()
            self.clients[ip] = self.last
            act = data.get("a")
            if act in ("stop", "reset", "view", "camc"):
                self.actions.append(act)
            return dict(self.telemetry)


def _make_handler(srv):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):            # ไม่พิมพ์ log ทุกคำขอ
            pass

        def _ok_token(self):
            q = parse_qs(urlparse(self.path).query)
            return q.get("k", [""])[0] == srv.token

        def _send(self, code, body, ctype):
            b = body if isinstance(body, bytes) else body.encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(b)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(b)

        def do_GET(self):
            path = urlparse(self.path).path
            if path in ("/icon-192.png", "/icon-512.png"):
                self._send(200, icon(192 if "192" in path else 512), "image/png")
                return
            if path == "/manifest.json":
                k = parse_qs(urlparse(self.path).query).get("k", [""])[0]
                self._send(200, json.dumps({
                    "name": "จอยหุ่นยนต์ (แบบจำลอง 3D)", "short_name": "จอยหุ่นยนต์",
                    "start_url": f"/?k={k}", "scope": "/", "display": "fullscreen",
                    "orientation": "landscape", "background_color": "#14171a", "theme_color": "#14171a",
                    "icons": [{"src": "/icon-192.png", "sizes": "192x192", "type": "image/png"},
                              {"src": "/icon-512.png", "sizes": "512x512", "type": "image/png"}]},
                    ensure_ascii=False), "application/manifest+json; charset=utf-8")
                return
            if path in ("/", "/index.html"):
                if not self._ok_token():
                    self._send(403, tr(PIN_PAGE).replace("</body>", watermark.HTML + "</body>"),
                               "text/html; charset=utf-8")
                else:
                    self._send(200, tr(PAGE).replace('lang="th"', f'lang="{get_lang()}"')
                               .replace("</body>", watermark.HTML + "</body>"),
                               "text/html; charset=utf-8")
            else:
                self._send(404, "not found", "text/plain")

        def do_POST(self):
            if urlparse(self.path).path != "/cmd" or not self._ok_token():
                self._send(403, '{"err":"รหัสไม่ถูกต้อง"}', "application/json")
                return
            n = min(int(self.headers.get("Content-Length") or 0), 4096)
            try:
                data = json.loads(self.rfile.read(n) or b"{}")
                if not isinstance(data, dict):
                    raise ValueError
            except ValueError:
                self._send(400, '{"err":"bad json"}', "application/json")
                return
            tel = srv._receive(self.client_address[0], data)
            self._send(200, json.dumps(tel, ensure_ascii=False), "application/json; charset=utf-8")
    return H


PIN_PAGE = """<!doctype html><html lang="th"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>จอยหุ่นยนต์</title>
<body style="font-family:sans-serif;background:#111;color:#eee;display:flex;flex-direction:column;
align-items:center;justify-content:center;height:100vh;margin:0">
<h2>ใส่รหัส 4 หลัก</h2><p style="color:#aaa">ดูรหัสได้ที่แท็บ "ควบคุม" ในแบบจำลอง 3D บนคอม</p>
<form onsubmit="location.search='?k='+document.getElementById('k').value;return false">
<input id="k" inputmode="numeric" maxlength="4" autofocus
 style="font-size:40px;width:160px;text-align:center;letter-spacing:8px">
<button style="font-size:28px;margin-left:8px">ตกลง</button></form></body></html>"""


PAGE = r"""<!doctype html>
<html lang="th">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<meta name="apple-mobile-web-app-capable" content="yes">
<meta name="mobile-web-app-capable" content="yes">
<title>จอยหุ่นยนต์</title>
<link rel="manifest" id="mf" href="/manifest.json">
<link rel="icon" href="/icon-192.png">
<link rel="apple-touch-icon" href="/icon-192.png">
<meta name="theme-color" content="#14171a">
<style>
  * { box-sizing: border-box; -webkit-user-select: none; user-select: none; -webkit-tap-highlight-color: transparent; }
  html, body { margin: 0; height: 100%; background: #14171a; color: #e9ecef;
    font-family: "Leelawadee UI", "Noto Sans Thai", system-ui, sans-serif; overflow: hidden; touch-action: none; }
  #top { display: flex; gap: 10px; align-items: center; padding: 6px 10px; background: #1f2428; font-size: 14px;
    flex-wrap: wrap; min-height: 44px; }
  #dot { width: 12px; height: 12px; border-radius: 50%; background: #e03131; flex: none; }
  #dot.ok { background: #2f9e44; }
  #name { font-weight: 700; }
  .t { color: #adb5bd; } .t b { color: #fff; }
  #status { margin-left: auto; font-weight: 700; }
  #main { display: flex; height: calc(100% - 44px); }
  .zone { flex: 1; display: flex; flex-direction: column; align-items: center; justify-content: center;
    position: relative; min-width: 0; }
  .lbl { color: #868e96; font-size: 13px; text-align: center; margin: 6px 4px; min-height: 18px; }
  /* round stick */
  .stick { width: min(40vw, 62vh, 280px); height: min(40vw, 62vh, 280px); border-radius: 50%;
    background: radial-gradient(#2b3035, #1f2428); border: 3px solid #495057; position: relative; }
  .stick::before, .stick::after { content: ""; position: absolute; background: #343a40; }
  .stick::before { left: 50%; top: 8%; bottom: 8%; width: 2px; }
  .stick::after { top: 50%; left: 8%; right: 8%; height: 2px; }
  .stick.v::after, .stick.h::before { display: none; }
  .stick.v { width: min(26vw, 62vh, 170px); border-radius: 85px; }      /* vertical-only stick */
  .stick.h { height: min(26vw, 40vh, 170px); border-radius: 85px; }     /* horizontal-only stick */
  .knob { width: 36%; height: 36%; border-radius: 50%; background: #1971c2; border: 3px solid #74c0fc;
    position: absolute; left: 32%; top: 32%; box-shadow: 0 4px 14px #0008; pointer-events: none; z-index: 1; }
  .stick.v .knob { width: 70%; height: auto; aspect-ratio: 1; left: 15%; top: 50%; transform: translateY(-50%); }
  .stick.h .knob { height: 70%; width: auto; aspect-ratio: 1; top: 15%; left: 50%; transform: translateX(-50%); }
  .knob.r { background: #e8590c; border-color: #ffa94d; }
  .knob.cam { background: #7048e8; border-color: #b197fc; }
  #camPad button { font-size: 18px; padding: 10px 2px; background: #3b2f6e; }
  #camPad #camC { background: #495057; font-size: 15px; }
  .mode-tank #stop { padding: 12px 6px; font-size: 21px; }
  .mode-tank #camPad #camC { flex: 1.3; font-size: 13px; padding: 6px 2px; }
  .mode-tank #pad { gap: 6px; }
  #pad { overflow-y: auto; overflow-x: hidden; }
  /* tank sliders */
  .slider { width: min(24vw, 150px); height: min(68vh, 360px); border-radius: 22px; background: #1f2428;
    border: 3px solid #495057; position: relative; }
  .slider::after { content: ""; position: absolute; left: 10%; right: 10%; top: 50%; height: 2px; background: #495057; }
  .fill { position: absolute; left: 0; right: 0; background: #1971c255; }
  .thumb { position: absolute; left: 6%; right: 6%; height: 22%; top: 39%; border-radius: 16px; background: #1971c2;
    border: 3px solid #74c0fc; box-shadow: 0 4px 14px #0008; display: flex; align-items: center;
    justify-content: center; font-weight: 700; font-size: 18px; pointer-events: none; z-index: 1; }
  .thumb.r { background: #e8590c; border-color: #ffa94d; }
  .mode-tank .game, .mode-game .tank, .notmec .mec { display: none !important; }
  #pad { width: min(30vw, 250px); flex: none; display: flex; flex-direction: column; gap: 8px; padding: 8px;
    justify-content: center; }
  button { font: inherit; font-size: 17px; font-weight: 700; border: 0; border-radius: 12px; color: #fff;
    background: #343a40; padding: 12px 6px; touch-action: none; }
  button:active, button.on { filter: brightness(1.5); }
  .row { display: flex; gap: 8px; } .row button { flex: 1; min-width: 0; }
  #stop { background: #c92a2a; font-size: 24px; padding: 18px 6px; }
  #modes button { font-size: 15px; padding: 9px 4px; background: #25292e; border: 2px solid #343a40; }
  #modes button.sel { background: #1864ab; border-color: #74c0fc; }
  .grp { color: #868e96; font-size: 12px; margin-bottom: -4px; }
  #speed { width: 100%; }
  @media (orientation: portrait) {
    #top { font-size: 12px; gap: 6px; }
    #main { flex-wrap: wrap; align-content: flex-start; }
    .zone { flex: 1 1 50%; height: 52%; }
    #pad { width: 100%; order: 3; padding-top: 0; }
    .stick { width: min(44vw, 40vh); height: min(44vw, 40vh); }
    .stick.v { width: min(28vw, 120px); } .stick.h { height: min(28vw, 120px); }
    .slider { height: 44vh; }
    button { font-size: 15px; padding: 10px 4px; }
  }
</style>
</head>
<body class="mode-game">
<div id="top">
  <div id="dot"></div><span id="name">กำลังเชื่อมต่อ...</span>
  <span class="t">ความเร็ว <b id="v">-</b></span>
  <span class="t">แบต <b id="bat">-</b></span>
  <span class="t">เอียง <b id="pitch">-</b></span>
  <span class="t">พื้น <b id="surf">-</b></span>
  <span id="status"></span>
  <button id="fs" style="font-size:14px;padding:4px 10px;border-radius:8px">⛶ เต็มจอ</button>
</div>
<div id="main">
  <div class="zone">
    <div class="game stick" id="sL"><div class="knob"></div></div>
    <div class="tank slider" id="tL"><div class="fill"></div><div class="thumb">L</div></div>
    <div class="lbl" id="lblL">ลากจอย: ขึ้น/ลง = เดินหน้า/ถอย · ซ้าย/ขวา = เลี้ยว</div>
  </div>
  <div id="pad">
    <div class="row" id="modes"><button id="mGame">🎮 แบบเกม</button><button id="mTank">🚜 แบบรถถัง</button></div>
    <button id="stop">■ หยุด</button>
    <div class="grp game mec">หมุนตัว</div>
    <div class="row game mec"><button id="rotL">⟲ หมุนซ้าย</button><button id="rotR">หมุนขวา ⟳</button></div>
    <div class="grp flipper">Flipper</div>
    <div class="row flipper"><button id="flipU">▲ Flipper ขึ้น</button><button id="flipD">▼ Flipper ลง</button></div>
    <div class="grp">ความไวจอย <b id="sv">100%</b></div>
    <input id="speed" type="range" min="20" max="100" value="100">
    <div class="grp">กล้อง ±30°</div>
    <div class="row" id="camPad"><button class="tank" id="camL">◀</button><button class="tank" id="camU">▲</button><button class="tank" id="camD">▼</button><button class="tank" id="camR">▶</button><button id="camC">⌖ กล้องตรง</button></div>
    <div class="row"><button id="reset">↺ รีเซ็ต</button><button id="view">📷 มุมมอง</button></div>
  </div>
  <div class="zone">
    <div class="game stick" id="sR"><div class="knob cam"></div></div>
    <div class="tank slider" id="tR"><div class="fill"></div><div class="thumb r">R</div></div>
    <div class="lbl" id="lblR">หมุนกล้อง: ซ้าย/ขวา = หัน · ขึ้น/ลง = เงย/ก้ม</div>
  </div>
</div>
<script>
const K = new URLSearchParams(location.search).get("k") || "";
const $ = id => document.getElementById(id);
$("mf").href = "/manifest.json?k=" + encodeURIComponent(K);
// fullscreen + landscape lock (Android Chrome)
async function goFull() {
  try { await document.documentElement.requestFullscreen({ navigationUI: "hide" }); } catch (e) {}
  try { await screen.orientation.lock("landscape"); } catch (e) {}
}
$("fs").addEventListener("click", goFull);
if (navigator.wakeLock) { const wl = () => navigator.wakeLock.request("screen").catch(() => {}); wl();
  document.addEventListener("visibilitychange", () => { if (!document.hidden) wl(); }); }
const st = { flip: 0, rot: 0, cx: 0, cy: 0, a: null };
let kind = "", gain = 1;
const dz = v => Math.abs(v) < 0.08 ? 0 : v;                 // dead zone

// ---------- sticks / sliders (one finger each, multi-touch, spring back to centre)
function control(el, kindOf, onMove) {
  let pid = null; const val = { x: 0, y: 0 };
  const knob = el.querySelector(".knob, .thumb"), fill = el.querySelector(".fill");
  function draw() {
    const k = kindOf();
    if (el.classList.contains("slider")) {
      knob.style.top = (39 - val.y * 39) + "%";
      fill.style.top = (val.y > 0 ? 50 - val.y * 39 : 50) + "%";
      fill.style.bottom = (val.y < 0 ? 50 + val.y * 39 : 50) + "%";
    } else if (k === "v") { knob.style.top = (50 - val.y * 32) + "%"; }
    else if (k === "h") { knob.style.left = (50 + val.x * 32) + "%"; }
    else { knob.style.left = (32 + val.x * 32) + "%"; knob.style.top = (32 - val.y * 32) + "%"; }
  }
  function set(e) {
    const r = el.getBoundingClientRect();
    let x = (e.clientX - r.left) / r.width * 2 - 1, y = -((e.clientY - r.top) / r.height * 2 - 1);
    const k = kindOf();
    if (el.classList.contains("slider")) { x = 0; y = Math.max(-1, Math.min(1, y / 0.78)); }
    else if (k === "v") { x = 0; y = Math.max(-1, Math.min(1, y)); }
    else if (k === "h") { y = 0; x = Math.max(-1, Math.min(1, x)); }
    else { const m = Math.hypot(x, y); if (m > 1) { x /= m; y /= m; } }
    val.x = x; val.y = y; draw(); onMove(dz(x), dz(y));
  }
  function release() { pid = null; val.x = val.y = 0; draw(); onMove(0, 0); }
  el.addEventListener("pointerdown", e => { e.preventDefault(); pid = e.pointerId; el.setPointerCapture(pid); set(e); });
  el.addEventListener("pointermove", e => { if (e.pointerId === pid) set(e); });
  el.addEventListener("pointerup", release); el.addEventListener("pointercancel", release);
  el.addEventListener("lostpointercapture", release);
  return { release, redraw: () => { el.classList.toggle("v", kindOf() === "v"); el.classList.toggle("h", kindOf() === "h");
                                     release(); } };
}
const cmd = { jy: 0, jx: 0, L: 0, R: 0, cx: 0, cy: 0 };
// game mode: one drive stick (left) + camera stick (right)
const sL = control($("sL"), () => "xy", (x, y) => { cmd.jx = x; cmd.jy = y; });
const sR = control($("sR"), () => "xy", (x, y) => { cmd.cx = x; cmd.cy = y; });
const tL = control($("tL"), () => "v", (x, y) => { cmd.L = y; });
const tR = control($("tR"), () => "v", (x, y) => { cmd.R = y; });
function releaseAll() { [sL, sR, tL, tR].forEach(c => c.release()); }

// ---------- control mode (remembered on the phone)
const qm = new URLSearchParams(location.search).get("m");          // ?m=tank or ?m=game overrides
let mode = (qm || localStorage.getItem("joyMode")) === "tank" ? "tank" : "game";
function setMode(m) {
  mode = m; localStorage.setItem("joyMode", m); releaseAll();
  document.body.className = "mode-" + m + (kind !== "mecanum" ? " notmec" : "");
  $("mGame").classList.toggle("sel", m === "game"); $("mTank").classList.toggle("sel", m === "tank");
  hints();
}
$("mGame").addEventListener("click", () => setMode("game"));
$("mTank").addEventListener("click", () => setMode("tank"));

// ---------- hold buttons
function hold(id, key, val) {
  const b = $(id);
  const on = e => { e.preventDefault(); b.setPointerCapture(e.pointerId); st[key] = val; b.classList.add("on"); };
  const off = () => { st[key] = 0; b.classList.remove("on"); };
  b.addEventListener("pointerdown", on); b.addEventListener("pointerup", off);
  b.addEventListener("pointercancel", off); b.addEventListener("lostpointercapture", off);
}
hold("flipU", "flip", 1); hold("flipD", "flip", -1); hold("rotL", "rot", 1); hold("rotR", "rot", -1);
hold("camL", "cx", -1); hold("camR", "cx", 1); hold("camU", "cy", 1); hold("camD", "cy", -1);
$("camC").addEventListener("pointerdown", () => { st.a = "camc"; });
$("stop").addEventListener("pointerdown", () => { st.a = "stop"; releaseAll(); if (navigator.vibrate) navigator.vibrate(60); });
$("reset").addEventListener("pointerdown", () => { st.a = "reset"; });
$("view").addEventListener("pointerdown", () => { st.a = "view"; });
const sp = $("speed");
sp.addEventListener("input", () => { gain = sp.value / 100; $("sv").textContent = sp.value + "%"; });
document.addEventListener("visibilitychange", () => { if (document.hidden) releaseAll(); });
document.addEventListener("contextmenu", e => e.preventDefault());

function hints() {
  const mec = kind === "mecanum", ack = kind === "ackermann";
  if (mode === "tank") {
    $("lblL").textContent = ack ? "แบบรถยนต์: ดันเท่ากัน = ตรง · ต่างกัน = หักพวงมาลัย" : "สายพาน/ล้อซ้าย: ขึ้น = เดินหน้า";
    $("lblR").textContent = ack ? "" : "สายพาน/ล้อขวา: ดันสวนกัน = หมุนรอบตัว";
  } else {
    $("lblL").textContent = mec ? "ลากจอย: ขึ้น/ลง = เดินหน้า/ถอย · ซ้าย/ขวา = สไลด์ข้าง"
      : ack ? "ลากจอย: ขึ้น/ลง = เดินหน้า/ถอย · ซ้าย/ขวา = หักพวงมาลัย"
      : "ลากจอย: ขึ้น/ลง = เดินหน้า/ถอย · ซ้าย/ขวา = เลี้ยว (ไม่เดินหน้า = หมุนรอบตัว)";
    $("lblR").textContent = "หมุนกล้อง: ซ้าย/ขวา = หัน · ขึ้น/ลง = เงย/ก้ม";
  }
}
function layout(k) {
  if (k === kind) return; kind = k;
  document.querySelectorAll(".flipper").forEach(e => e.style.display = k === "hybrid" ? "" : "none");
  document.querySelectorAll(".mec").forEach(e => e.style.visibility = "");
  document.body.classList.toggle("notmec", k !== "mecanum");
  sL.redraw(); hints();
}
setMode(mode); layout("wheel");

// ---------- send commands 20 times per second
let busy = false, fails = 0;
async function tick() {
  if (busy) return; busy = true;
  const g = gain;
  const body = { mode, jy: cmd.jy * g, jx: cmd.jx * g, L: cmd.L * g, R: cmd.R * g, rot: st.rot * g,
                 flip: st.flip, cx: cmd.cx || st.cx, cy: cmd.cy || st.cy, a: st.a };
  st.a = null;
  try {
    const ctl = new AbortController(); const to = setTimeout(() => ctl.abort(), 800);
    const r = await fetch("/cmd?k=" + encodeURIComponent(K), { method: "POST", body: JSON.stringify(body),
      headers: { "Content-Type": "application/json" }, signal: ctl.signal, cache: "no-store" });
    clearTimeout(to);
    if (r.status === 403) { location.search = ""; return; }
    const t = await r.json(); fails = 0;
    $("dot").className = "ok";
    if (t.name) {
      $("name").textContent = t.name; layout(t.kind);
      $("v").textContent = t.v; $("bat").textContent = t.bat; $("pitch").textContent = t.pitch;
      $("surf").textContent = t.surf;
      $("view").textContent = "📷 " + (t.view || "มุมมอง");
      $("status").textContent = t.auto ? "ทดสอบอัตโนมัติ (จอยไม่ทำงาน)" : t.status;
      $("status").style.color = t.ok && !t.auto ? "#69db7c" : "#ff8787";
    }
  } catch (e) {
    if (++fails > 3) { $("dot").className = ""; $("name").textContent = "ขาดการเชื่อมต่อ"; $("status").textContent = ""; }
  } finally { busy = false; }
}
setInterval(tick, 50); tick();
</script>
</body>
</html>"""


if __name__ == "__main__":
    srv = PhoneServer().start()
    print("เปิดเซิร์ฟเวอร์ทดสอบแล้ว (ไม่มีแบบจำลอง):")
    for u in srv.urls():
        print("  ", u)
    try:
        while True:
            time.sleep(1)
            print("cmd:", srv.command(), "clients:", srv.n_clients(), end="\r")
    except KeyboardInterrupt:
        srv.stop()
