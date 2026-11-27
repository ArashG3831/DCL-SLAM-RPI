#!/usr/bin/env python3
"""Small LAN dashboard for Robot 2's map, route, pose trail, and stack log."""

from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
import struct
import threading
from urllib.parse import urlsplit
import zlib
import subprocess

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy, QoSDurabilityPolicy
from tf2_msgs.msg import TFMessage


HTML_PAGE = r"""<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<meta name="theme-color" content="#101820"><title>Robot 2 view</title>
<style>
*{box-sizing:border-box}html,body{margin:0;width:100%;height:100%;overflow:hidden;background:#101820;color:#e8eef2;font:14px system-ui,-apple-system,Segoe UI,sans-serif}
body{height:100dvh;display:grid;grid-template-rows:40px minmax(0,1fr) minmax(110px,29dvh);gap:2px}
header{display:flex;align-items:center;justify-content:space-between;padding:0 10px;background:#17232d;white-space:nowrap;overflow:hidden}
#title{font-weight:700}#info{font-size:11px;color:#a9bdc9;overflow:hidden;text-overflow:ellipsis;margin-left:10px}
#mapbox{position:relative;min-height:0;background:#202b32;overflow:hidden}canvas{display:block;width:100%;height:100%}
#overlay{position:absolute;left:8px;top:7px;padding:4px 7px;border-radius:5px;background:#101820cc;color:#dce8ee;font-size:11px;pointer-events:none}
#logsbox{min-height:0;display:grid;grid-template-rows:23px minmax(0,1fr);background:#0b1014;border-top:1px solid #34444f}
#loghead{padding:3px 9px;color:#a9bdc9;font-size:11px;background:#17232d}
#logs{margin:0;padding:5px 8px;overflow:auto;white-space:pre-wrap;overflow-wrap:anywhere;font:10px/1.35 ui-monospace,SFMono-Regular,Consolas,monospace;color:#c8d3da}
@media (orientation:landscape){body{grid-template-rows:34px minmax(0,1fr) minmax(90px,26dvh)}}
</style></head><body><header><span id="title">R2 map</span><span id="info">Connecting...</span></header>
<section id="mapbox"><canvas id="map"></canvas><span id="overlay">Waiting for /robot2/map</span></section>
<section id="logsbox"><div id="loghead">LIVE REPORTER</div><pre id="logs">Waiting for logs...</pre></section>
<script>
const canvas=document.getElementById("map"),ctx=canvas.getContext("2d");
const overlay=document.getElementById("overlay"),info=document.getElementById("info"),logs=document.getElementById("logs"),loghead=document.getElementById("loghead");
let state=null,mapImage=null,mapRevision=-1,busy=false;
function mapPoint(p){const m=state&&state.map;if(!m||!p)return null;const dx=p[0]-m.origin_x,dy=p[1]-m.origin_y,c=Math.cos(m.origin_yaw),s=Math.sin(m.origin_yaw);return [(c*dx+s*dy)/m.resolution,m.height-(-s*dx+c*dy)/m.resolution]}
function draw(){
 const r=canvas.getBoundingClientRect(),dpr=window.devicePixelRatio||1;if(!r.width||!r.height)return;
 const w=Math.round(r.width*dpr),h=Math.round(r.height*dpr);if(canvas.width!==w||canvas.height!==h){canvas.width=w;canvas.height=h}
 ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,r.width,r.height);
 const m=state&&state.map;if(!mapImage||!m){overlay.textContent="Waiting for /robot2/map";return}
 const scale=Math.min(r.width/m.width,r.height/m.height),ox=(r.width-m.width*scale)/2,oy=(r.height-m.height*scale)/2;
 ctx.imageSmoothingEnabled=false;ctx.drawImage(mapImage,ox,oy,m.width*scale,m.height*scale);
 const screen=p=>{const q=mapPoint(p);return q?[ox+q[0]*scale,oy+q[1]*scale]:null};
 if(state.trail&&state.trail.length>1){ctx.beginPath();let started=false;for(const p of state.trail){const q=screen(p);if(!q)continue;if(!started){ctx.moveTo(q[0],q[1]);started=true}else ctx.lineTo(q[0],q[1])}ctx.strokeStyle="#28c98b";ctx.lineWidth=2.2;ctx.globalAlpha=.85;ctx.stroke();ctx.globalAlpha=1}
 if(state.path&&state.path.points&&state.path.points.length>1&&state.path.frame===m.frame){ctx.beginPath();let started=false;for(const p of state.path.points){const q=screen(p);if(!q)continue;if(!started){ctx.moveTo(q[0],q[1]);started=true}else ctx.lineTo(q[0],q[1])}ctx.strokeStyle="#ffbf47";ctx.lineWidth=2.4;ctx.stroke()}
 if(state.pose){const q=screen([state.pose.x,state.pose.y]);if(q){ctx.save();ctx.translate(q[0],q[1]);ctx.rotate(-state.pose.yaw);ctx.beginPath();ctx.moveTo(13,0);ctx.lineTo(-9,-7);ctx.lineTo(-6,0);ctx.lineTo(-9,7);ctx.closePath();ctx.fillStyle="#39a9ff";ctx.fill();ctx.lineWidth=1.5;ctx.strokeStyle="#071018";ctx.stroke();ctx.restore()}}
 overlay.textContent=state.path?state.path.source+" · "+state.path.points.length+" points":"No planned path";
}
async function update(){if(busy)return;busy=true;try{
 const response=await fetch("/api/state",{cache:"no-store"});if(!response.ok)throw new Error("HTTP "+response.status);state=await response.json();
 if(state.map&&state.map.revision!==mapRevision){const ir=await fetch("/api/map.png?r="+state.map.revision,{cache:"no-store"});if(ir.ok){const blob=await ir.blob(),url=URL.createObjectURL(blob),img=new Image();img.onload=()=>{mapImage=img;mapRevision=state.map.revision;URL.revokeObjectURL(url);draw()};img.onerror=()=>URL.revokeObjectURL(url);img.src=url}}
 const m=state.map,p=state.pose;info.textContent=(m?m.width+"x"+m.height+" · "+(m.resolution*100).toFixed(0)+" cm/cell":"map waiting")+(p?" · R2 "+p.x.toFixed(2)+", "+p.y.toFixed(2)+" m":" · R2 pose waiting for TF");
 loghead.textContent=state.log_source||"LIVE REPORTER";logs.textContent=(state.logs||[]).join("\n")||"Waiting for live reporter...";logs.scrollTop=logs.scrollHeight;if(!mapImage&&m)overlay.textContent="Loading map...";
 }catch(e){info.textContent="Viewer reconnecting"}finally{busy=false;draw()}}
new ResizeObserver(draw).observe(document.getElementById("mapbox"));window.addEventListener("resize",draw);setInterval(update,900);update();
</script></body></html>"""


def _frame(value):
    return str(value or "").lstrip("/")


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _png_chunk(tag, data):
    return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)


def _grid_png(message):
    width, height = int(message.info.width), int(message.info.height)
    if width <= 0 or height <= 0 or width * height != len(message.data):
        return b""
    values = np.asarray(message.data, dtype=np.int16).reshape(height, width)
    gray = np.full((height, width), 132, dtype=np.uint8)
    free, occupied = values == 0, values > 0
    gray[free] = 250
    gray[occupied] = 250 - (np.clip(values[occupied], 0, 100).astype(np.uint16) * 215 // 100).astype(np.uint8)
    rgb = np.repeat(gray[:, :, None], 3, axis=2)
    raw = b"".join(b"\x00" + row.tobytes() for row in rgb[::-1])
    return (b"\x89PNG\r\n\x1a\n"
            + _png_chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0))
            + _png_chunk(b"IDAT", zlib.compress(raw, 3))
            + _png_chunk(b"IEND", b""))


def _inverse(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return -c * x - s * y, s * x - c * y, -yaw


class _HTTPServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


class Robot2PhoneDashboard(Node):
    def __init__(self):
        super().__init__("robot2_phone_dashboard")
        defaults = {
            "map_topic": "/robot2/map",
            "plan_topic": "/robot2/plan",
            "active_path_topic": "/robot2/active_follow_path",
            "odom_topic": "/robot2/odom",
            "tf_topic": "/tf",
            "map_frame": "robot2/map",
            "odom_frame": "robot2/odom",
            "log_path": "",
            "http_port": 8088,
        }
        for name, default in defaults.items():
            self.declare_parameter(name, default)
        self.map_frame = _frame(self.get_parameter("map_frame").value)
        self.odom_frame = _frame(self.get_parameter("odom_frame").value)
        self.log_path = str(self.get_parameter("log_path").value)
        self.http_port = int(self.get_parameter("http_port").value)
        self.lock = threading.RLock()
        self.map_meta, self.map_png, self.map_revision = None, b"", 0
        self.last_plan, self.active_path = None, None
        self.odom_pose, self.map_odom = None, None
        # Keep the complete trail for the lifetime of this dashboard run.
        # A fixed-length deque silently erased the oldest traveled path once
        # the robot had accumulated 500 pose samples.
        self.trail_odom = deque()
        self.reporter_lines = deque(maxlen=200)
        self.last_trail_ns = 0

        map_qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1,
                             reliability=QoSReliabilityPolicy.RELIABLE,
                             durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        path_qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1,
                              reliability=QoSReliabilityPolicy.RELIABLE,
                              durability=QoSDurabilityPolicy.VOLATILE)
        odom_qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=10,
                              reliability=QoSReliabilityPolicy.BEST_EFFORT,
                              durability=QoSDurabilityPolicy.VOLATILE)
        tf_qos = QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=100,
                            reliability=QoSReliabilityPolicy.BEST_EFFORT,
                            durability=QoSDurabilityPolicy.VOLATILE)
        self.create_subscription(OccupancyGrid, self.get_parameter("map_topic").value, self._on_map, map_qos)
        self.create_subscription(RosPath, self.get_parameter("plan_topic").value, self._on_plan, path_qos)
        self.create_subscription(RosPath, self.get_parameter("active_path_topic").value, self._on_active, path_qos)
        self.create_subscription(Odometry, self.get_parameter("odom_topic").value, self._on_odom, odom_qos)
        self.create_subscription(TFMessage, self.get_parameter("tf_topic").value, self._on_tf, tf_qos)
        self._start_http()

    def _on_map(self, msg):
        png = _grid_png(msg)
        if not png:
            return
        o = msg.info.origin
        with self.lock:
            self.map_revision += 1
            self.map_png = png
            self.map_meta = {
                "revision": self.map_revision, "frame": _frame(msg.header.frame_id),
                "width": int(msg.info.width), "height": int(msg.info.height),
                "resolution": float(msg.info.resolution),
                "origin_x": float(o.position.x), "origin_y": float(o.position.y),
                "origin_yaw": _yaw(o.orientation),
            }

    @staticmethod
    def _path(msg, source):
        pts = [(float(p.pose.position.x), float(p.pose.position.y)) for p in msg.poses]
        if len(pts) > 2500:
            stride = math.ceil((len(pts) - 1) / 2499)
            sampled = pts[::stride]
            if sampled[-1] != pts[-1]:
                sampled.append(pts[-1])
            pts = sampled
        return {"frame": _frame(msg.header.frame_id), "source": source,
                "points": [[round(x, 4), round(y, 4)] for x, y in pts]}

    def _on_plan(self, msg):
        with self.lock:
            self.last_plan = self._path(msg, "last planned path")

    def _on_active(self, msg):
        with self.lock:
            self.active_path = self._path(msg, "active FollowPath") if msg.poses else None

    def _on_odom(self, msg):
        p = msg.pose.pose
        item = (float(p.position.x), float(p.position.y), _yaw(p.orientation))
        now = self.get_clock().now().nanoseconds
        with self.lock:
            self.odom_pose = item
            if (not self.trail_odom or
                    math.hypot(item[0] - self.trail_odom[-1][0], item[1] - self.trail_odom[-1][1]) >= 0.025 or
                    now - self.last_trail_ns >= 500_000_000):
                self.trail_odom.append(item)
                self.last_trail_ns = now

    def _on_tf(self, msg):
        updates = []
        for t in msg.transforms:
            parent, child = _frame(t.header.frame_id), _frame(t.child_frame_id)
            x, y = float(t.transform.translation.x), float(t.transform.translation.y)
            yaw = _yaw(t.transform.rotation)
            if parent == self.map_frame and child == self.odom_frame:
                updates.append((x, y, yaw))
            elif parent == self.odom_frame and child == self.map_frame:
                c, s = math.cos(yaw), math.sin(yaw)
                updates.append((-c*x - s*y, s*x - c*y, -yaw))
        if updates:
            with self.lock:
                self.map_odom = updates[-1]

    @staticmethod
    def _to_map(pose, tf):
        if pose is None or tf is None:
            return None
        tx, ty, tyaw = tf
        x, y, yaw = pose
        c, s = math.cos(tyaw), math.sin(tyaw)
        return {"x": tx + c*x - s*y, "y": ty + s*x + c*y,
                "yaw": math.atan2(math.sin(tyaw + yaw), math.cos(tyaw + yaw))}

    def _logs(self):
        if not self.log_path:
            return []
        try:
            with open(self.log_path, "rb") as f:
                f.seek(0, os.SEEK_END)
                f.seek(max(0, f.tell() - 48_000))
                return f.read().decode("utf-8", "replace").splitlines()[-100:]
        except OSError:
            return []

    def snapshot(self):
        with self.lock:
            meta = dict(self.map_meta) if self.map_meta else None
            pose = self._to_map(self.odom_pose, self.map_odom)
            trail = [[round(p["x"], 3), round(p["y"], 3)]
                     for item in self.trail_odom
                     if (p := self._to_map(item, self.map_odom)) is not None]
            path = dict(self.active_path or self.last_plan) if (self.active_path or self.last_plan) else None
        with self.lock:
            reporter_logs = list(self.reporter_lines)
        return {
            "map": meta, "pose": pose, "trail": trail, "path": path,
            "logs": reporter_logs,
            "log_source": "LIVE REPORTER" if reporter_logs else "LIVE REPORTER (waiting)",
        }

    @staticmethod
    def _lan_ip():
        try:
            output = subprocess.check_output(["hostname", "-I"], text=True, timeout=1)
            for address in output.split():
                if "." in address and not address.startswith("127."):
                    return address
        except (OSError, subprocess.SubprocessError):
            pass
        return "localhost"

    def _start_http(self):
        node = self
        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *_args):
                pass
            def reply(self, code, content_type, body):
                self.send_response(code)
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    self.wfile.write(body)
                except (BrokenPipeError, ConnectionResetError):
                    pass
            def do_GET(self):
                route = urlsplit(self.path).path
                if route == "/":
                    self.reply(200, "text/html; charset=utf-8", HTML_PAGE.encode())
                elif route == "/api/state":
                    body = json.dumps(node.snapshot(), separators=(",", ":")).encode()
                    self.reply(200, "application/json; charset=utf-8", body)
                elif route == "/api/map.png":
                    with node.lock:
                        png = node.map_png
                    self.reply(200, "image/png", png) if png else self.reply(503, "text/plain", b"Map not ready")
                else:
                    self.reply(404, "text/plain", b"Not found")
            def do_POST(self):
                if urlsplit(self.path).path != "/api/reporter":
                    self.reply(404, "text/plain", b"Not found")
                    return
                try:
                    length = int(self.headers.get("Content-Length", "0"))
                    if length <= 0 or length > 65536:
                        self.reply(413, "text/plain", b"Invalid reporter payload")
                        return
                    payload = json.loads(self.rfile.read(length))
                    lines = payload.get("lines", [])
                    if not isinstance(lines, list):
                        raise ValueError("lines must be a list")
                    with node.lock:
                        for line in lines[-100:]:
                            node.reporter_lines.append(str(line)[:2000])
                    self.reply(204, "text/plain", b"")
                except (ValueError, TypeError, json.JSONDecodeError):
                    self.reply(400, "text/plain", b"Invalid reporter payload")
        try:
            self.http_server = _HTTPServer(("0.0.0.0", self.http_port), Handler)
        except OSError as exc:
            self.http_server = None
            self.get_logger().error(f"PHONE_VIEW_START_FAILED port={self.http_port}: {exc}")
            return
        threading.Thread(target=self.http_server.serve_forever, name="robot2-phone-view", daemon=True).start()
        self.get_logger().info(f"PHONE_VIEW_READY url=http://{self._lan_ip()}:{self.http_port}/")

    def close(self):
        if getattr(self, "http_server", None):
            self.http_server.shutdown()
            self.http_server.server_close()
            self.http_server = None


def main(args=None):
    rclpy.init(args=args)
    node = Robot2PhoneDashboard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

