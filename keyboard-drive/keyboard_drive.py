#!/usr/bin/env python3
"""Drive the car from a web page with a keyboard. Keys must be held, or the car stops."""

import hmac
import json
import math
import sys
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import rclpy
from car_config_msg.msg import CarConfig
from car_state_msg.msg import CarState
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

PORT = 8099
WHEELBASE = 0.187
SLOW, FAST = 0.15, 0.30  # m/s
STEERING = math.radians(20)
PAGE_TIMEOUT = 0.4  # stop when the page has been quiet for this long (s)
PUBLISH_RATE = 20.0
LAST_DATA = Path(__file__).resolve().parent / "last_data"
VIEW_ONLY = Path(__file__).resolve().parent / "view_only"  # while this file exists the page cannot drive
STEERING_ERROR, STEERING_ERROR_TIME = 10.0, 2.0  # stop when it is this far off (degrees) for this long (s)
STEERING_LIMIT = 45.0  # degrees; the encoder cannot really read more than this

PAGE = """<!DOCTYPE html><html><head><meta charset="utf-8"><title>Keyboard drive</title><style>
body{font:18px system-ui;background:#14181d;color:#e8edf2;max-width:640px;margin:40px auto;padding:0 16px}
#s{font-size:30px;padding:18px;border-radius:10px;background:#28303a;text-align:center;margin:20px 0}
#s.go{background:#1d6b3a}#s.bad{background:#8a2525}td{padding:5px 18px 5px 0}kbd{background:#38424e;border-radius:5px;padding:2px 9px}
#e{font-size:56px;font-variant-numeric:tabular-nums}#n{min-height:26px}canvas{width:100%;background:#1b2128;border-radius:8px;margin-top:8px}.d{color:#9aa7b4;font-size:14px}
</style></head><body><h1>Keyboard drive</h1><div id="s">Click here, then hold a key</div><table>
<tr><td><kbd>W</kbd> or <kbd>&uarr;</kbd></td><td>forward</td></tr><tr><td><kbd>S</kbd> or <kbd>&darr;</kbd></td><td>reverse</td></tr>
<tr><td><kbd>A</kbd> <kbd>D</kbd> or <kbd>&larr;</kbd> <kbd>&rarr;</kbd></td><td>steer while driving</td></tr>
<tr><td><kbd>Shift</kbd></td><td>faster (0.30 instead of 0.15 m/s)</td></tr><tr><td>let go</td><td>stop</td></tr>
<tr><td><kbd>H</kbd></td><td>headlights</td></tr><tr><td><kbd>Q</kbd> <kbd>E</kbd></td><td>left or right blinker (turns off after the turn)</td></tr>
<tr><td><kbd>Z</kbd></td><td>hazard lights</td></tr></table>
<h2>Steering encoder</h2><div id="e">--</div><div id="n"></div><canvas id="g" width="640" height="180"></canvas>
<div class="d">Encoder angle, 0 to 360 degrees, last 20 seconds</div><pre id="t"></pre><script>
const M={KeyW:'f',ArrowUp:'f',KeyS:'b',ArrowDown:'b',KeyA:'l',ArrowLeft:'l',KeyD:'r',ArrowRight:'r'};
const id=Math.random().toString(36).slice(2),s=document.getElementById('s'),t=document.getElementById('t');
const L={KeyH:'headlights',KeyQ:'left',KeyE:'right',KeyZ:'hazard'};let press=[];
let view=false;const c=document.getElementById('g').getContext('2d'),W=640,H=180;
function enc(a){const e=document.getElementById('e'),n=document.getElementById('n'),v=a.length?a[a.length-1][1]:null;
 const live=v!==null&&a[a.length-1][0]<1;e.textContent=live?v.toFixed(1)+'\u00b0':'--';
 n.textContent=!live?'No data from the board':(v<1||v>359)?'Reading 0: no magnet in range, or no signal':'Signal present';n.style.color=live&&v>=1&&v<=359?'#5fd38a':'#ff9b8a';
 c.clearRect(0,0,W,H);c.strokeStyle='#323c47';for(const d of[90,180,270]){c.beginPath();c.moveTo(0,H-d/2);c.lineTo(W,H-d/2);c.stroke()}
 c.fillStyle='#5aa9ff';for(const[age,d]of a)c.fillRect(W-age*W/20-2,H-2-d*(H-4)/360,3,3)}
let held=new Set(),fast=false,seq=0,last=0;
function send(){const b=JSON.stringify({id,seq:++seq,keys:[...held].map(c=>M[c]),fast,press});press=[];
 fetch('cmd',{method:'POST',body:b}).then(r=>r.json()).then(j=>{last=Date.now();t.textContent=j.telemetry;view=j.view_only;enc(j.encoder);
 if(j.busy){s.className='bad';s.textContent='Another page is driving'}}).catch(()=>{})}
function show(){if(!document.hasFocus()){s.className='';s.textContent='Click here to drive';return}
 if(Date.now()-last>1000){s.className='bad';s.textContent='No connection to the car';return}
 if(view){s.className='';s.textContent='View only: driving is switched off';return}
 s.className=held.size?'go':'';s.textContent=held.size?[...held].map(c=>({f:'forward',b:'reverse',l:'left',r:'right'})[M[c]]).join(' + '):'Stopped'}
function clear(){held.clear();fast=false;send()}
addEventListener('keydown',e=>{fast=e.shiftKey;if(L[e.code]&&!e.repeat&&!e.ctrlKey&&!e.metaKey){press.push(L[e.code]);send()}
 if(M[e.code]){e.preventDefault();if(!e.repeat){held.add(e.code);send()}}});
addEventListener('keyup',e=>{fast=e.shiftKey;if(held.delete(e.code))send()});
addEventListener('blur',clear);document.addEventListener('visibilitychange',()=>{if(document.hidden)clear()});
setInterval(send,80);setInterval(show,100);</script></body></html>"""


class KeyboardDrive(Node):
    def __init__(self):
        super().__init__("keyboard_drive")
        self.lock = threading.Lock()
        self.driver = None
        self.seq = 0
        self.linear = self.angular = self.sent_speed = 0.0
        self.last_page = -math.inf
        self.state = None
        self.state_time = -math.inf
        self.offset = None
        self.headlights, self.signal, self.turning = False, "off", False
        self.lights_shown, self.light_index = None, 0
        self.light_publisher = self.create_publisher(String, "/car/light_command", qos_profile_sensor_data)
        self.create_timer(0.05, self.publish_lights)
        self.touched = -math.inf
        self.target = 0.0
        self.fault, self.off_since = False, None  # steering does not follow the command
        self.history = deque(maxlen=200)  # (time, encoder degrees), 10 per second
        self.publisher = self.create_publisher(Twist, "/cmd_vel_filtered", qos_profile_sensor_data)
        self.create_subscription(CarState, "/car/car_state", self.on_state, qos_profile_sensor_data)
        self.create_subscription(CarConfig, "/car/config", self.on_config, qos_profile_sensor_data)
        self.create_timer(1.0 / PUBLISH_RATE, self.publish)

    def on_state(self, msg):
        now = time.monotonic()
        if now - self.touched > 1.0:
            LAST_DATA.touch()  # keyboard_drive.sh reopens the port when this gets old
            self.touched = now
        self.state, self.state_time = msg, now
        if self.offset is not None and (not self.history or now - self.history[-1][0] >= 0.09):
            self.history.append((now, (msg.steering_angle + self.offset) % 360.0))

    def on_config(self, msg):
        self.offset = msg.encoder_offset

    def answer(self, **extra):
        now = time.monotonic()
        points = [(round(now - t, 2), round(d, 1)) for t, d in list(self.history) if now - t < 20]
        return {"telemetry": self.telemetry(), "encoder": points, "view_only": VIEW_ONLY.exists(), **extra}

    def on_page(self, request):
        now = time.monotonic()
        keys = set(request["keys"])
        with self.lock:
            fresh = now - self.last_page <= PAGE_TIMEOUT
            if fresh and self.driver != request["id"]:
                return self.answer(busy=True)
            if self.driver == request["id"] and request["seq"] <= self.seq:
                return self.answer()  # arrived out of order
            self.driver, self.seq, self.last_page = request["id"], request["seq"], now
            self.on_lights(request.get("press", []), keys)
            if self.blocked():
                keys = set()
            speed = (FAST if request["fast"] else SLOW) * (("f" in keys) - ("b" in keys))
            angle = STEERING * (("l" in keys) - ("r" in keys))
            # The firmware reports the opposite sign to the one it is given.
            self.target = -math.degrees(angle)
            if not request["keys"]:
                self.fault, self.off_since = False, None
            # On this chassis a negative speed drives forward.
            self.linear = -speed
            self.angular = self.linear * math.tan(angle) / WHEELBASE
        return self.answer()

    def on_lights(self, presses, keys):
        for press in presses:
            if press == "headlights":
                self.headlights = not self.headlights
            elif press in ("left", "right", "hazard"):
                self.signal, self.turning = "off" if self.signal == press else press, False
        # Like a car: the blinker goes off once the wheels come back from the turn.
        if self.signal in ("left", "right"):
            if self.signal[0] in keys:
                self.turning = True
            elif self.turning:
                self.signal, self.turning = "off", False

    def publish_lights(self):
        """Send changes at once, and repeat everything in turn: messages can get lost."""
        with self.lock:
            speed = self.sent_speed
            wanted = ["headlights on" if self.headlights else "headlights off", f"signal {self.signal}",
                      "brake off" if speed else "brake on", "reverse on" if speed > 0 else "reverse off"]
        changed = [w for w in wanted if w not in (self.lights_shown or [])]
        self.lights_shown = wanted
        self.light_index += 1
        if not changed and self.light_index % 5 == 0:
            changed = [wanted[self.light_index // 5 % 4]]
        for command in changed:
            self.light_publisher.publish(String(data=command))

    def publish(self):
        msg = Twist()
        with self.lock:
            if time.monotonic() - self.last_page <= PAGE_TIMEOUT and not self.blocked():
                msg.linear.x, msg.angular.z = float(self.linear), float(self.angular)
            if msg.linear.x and abs(self.state.steering_angle - self.target) > STEERING_ERROR:
                self.off_since = self.off_since or time.monotonic()
                if time.monotonic() - self.off_since > STEERING_ERROR_TIME:
                    self.fault = True
                    msg = Twist()
            elif msg.linear.x:
                self.off_since = None
            self.sent_speed = msg.linear.x
        self.publisher.publish(msg)

    def blocked(self):
        """Return why driving is not safe, or an empty string."""
        if VIEW_ONLY.exists():
            return "VIEW ONLY: driving is switched off"
        if self.state is None or time.monotonic() - self.state_time > 0.5:
            return "No data from the board"
        if not abs(self.state.steering_angle) <= STEERING_LIMIT:
            return "DRIVING LOCKED: the steering encoder reading is impossible"
        if self.fault:
            return "STOPPED: the steering is not following. Let go of all keys."
        return ""

    def telemetry(self):
        if self.state is None or time.monotonic() - self.state_time > 0.5:
            return "No data from the board"
        s = self.state
        return ((self.blocked() + "\n\n").lstrip() + f"wheels  right {s.right_motor_rpm:7.1f} rpm   left {s.left_motor_rpm:7.1f} rpm\n"
                f"steering {s.steering_angle:6.1f} deg   turn rate {s.gyro_z:6.2f} rad/s")


def make_handler(node, token):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"
        timeout = 10

        def reply(self, status, kind, body):
            self.send_response(status)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def allowed(self, path):
            return hmac.compare_digest(self.path.encode(), f"/{token}/{path}".encode())

        def do_GET(self):
            if self.allowed(""):
                self.reply(200, "text/html; charset=utf-8", PAGE.encode())
            else:
                self.reply(404, "text/plain", b"Not found")

        def do_POST(self):
            body = self.rfile.read(min(int(self.headers.get("Content-Length", 0)), 4096))
            if not self.allowed("cmd"):
                return self.reply(404, "text/plain", b"Not found")
            try:
                answer = node.on_page(json.loads(body))
            except (ValueError, KeyError, TypeError):
                return self.reply(400, "text/plain", b"Bad request")
            self.reply(200, "application/json", json.dumps(answer).encode())

        def log_message(self, *args):
            pass

    return Handler


def main():
    rclpy.init()
    node = KeyboardDrive()
    server = ThreadingHTTPServer(("0.0.0.0", PORT), make_handler(node, sys.argv[1]))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    rclpy.spin(node)


if __name__ == "__main__":
    main()
