#!/usr/bin/env python3
"""Minimal two-robot WSL map and live status dashboard."""
import bisect, hashlib, json, math, struct, threading, zlib, re, argparse, time, os, subprocess, sys, signal
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit, parse_qs
import numpy as np
CANONICAL_PROJECT_SRC = "/home/arash/webots_peer_lifecycle_validation_20260912_clean_20260915/src/my_epuck_project"
if CANONICAL_PROJECT_SRC not in sys.path:
    sys.path.insert(0, CANONICAL_PROJECT_SRC)
from my_epuck_project.handoff_map_alignment import estimate_occupancy_map_alignment
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy, QoSDurabilityPolicy
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from tf2_msgs.msg import TFMessage
from my_epuck_interfaces.msg import RelativePoseHypothesis, PeerMap
from robot_pair_map_gaps import summarize as summarize_map_gaps

PAGE = r"""<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Robot Pair</title>
<style>
*{box-sizing:border-box}
html,body{width:100%;height:100%;margin:0;overflow:hidden;background:#101820;color:#e7edf2;font:13px system-ui,Segoe UI,sans-serif}
body{height:100dvh;min-height:0;display:grid;grid-template-rows:auto auto minmax(0,1fr) minmax(112px,20dvh);gap:4px;padding:4px;overscroll-behavior:none}
header,#cards>.card,#logsbox{background:#18232d;min-width:0}
header{display:flex;align-items:center;justify-content:space-between;gap:8px;padding:4px 10px;min-height:36px}
#robot-controls{display:flex;align-items:center;gap:5px;flex-shrink:0}
.control-button{border:0;border-radius:4px;color:white;padding:4px 6px;font:600 10px system-ui;cursor:pointer;white-space:nowrap}
.launch-button{background:#18794e}
.stop-button{background:#b4232e}
.control-button:disabled{opacity:.55;cursor:wait}
h1{font-size:14px;line-height:1.2;margin:0;min-width:0;overflow-wrap:anywhere}
#conn{font-size:10px;color:#afc1cb;min-width:0;max-width:48%;text-align:right;overflow-wrap:anywhere;line-height:1.2}
#cards{display:grid;grid-template-columns:minmax(0,1fr) minmax(0,1fr) minmax(240px,1.5fr);gap:4px;min-width:0;min-height:0}
.card{padding:5px 8px;display:grid;grid-template-columns:minmax(62px,auto) minmax(0,1fr);gap:5px 8px;align-items:center;align-content:center;min-width:0;min-height:0;line-height:1.2}
.name{font-size:11px;font-weight:700;white-space:nowrap}
.metric{font-size:11px;line-height:1.25;color:#c3cfd6;min-width:0;overflow-wrap:anywhere}
#transform-value{color:#e7edf2}
#mapbox{position:relative;min-width:0;min-height:0;background:#202b32;overflow:hidden}
canvas{display:block;width:100%;height:100%}
#badge{position:absolute;left:9px;top:8px;z-index:1;max-width:calc(100% - 18px);padding:5px 8px;border-radius:5px;background:#101820dc;font-size:11px;line-height:1.25;white-space:normal;overflow-wrap:anywhere}
#logsbox{min-height:0;min-width:0;display:grid;grid-template-rows:auto minmax(0,1fr)}
#loghead{padding:3px 9px;color:#adbdc7;font-size:10px;line-height:1.2;min-width:0;overflow-wrap:anywhere}
#logs{min-width:0;min-height:0;overflow:auto;overscroll-behavior:contain;margin:0;padding:5px 9px;white-space:pre-wrap;overflow-wrap:anywhere;font:10px/1.35 ui-monospace,Consolas,monospace;color:#cbd5db}
@media(max-width:700px){
 body{grid-template-rows:auto auto minmax(0,1fr) minmax(125px,22dvh);gap:3px;padding:3px}
 header{gap:6px;padding:4px 7px;flex-wrap:wrap}
 h1{font-size:12px}
 #robot-controls{order:2;gap:3px}
 #conn{order:3;flex-basis:100%;font-size:9px;max-width:none;text-align:left}
 #cards{grid-template-columns:minmax(0,1fr) minmax(0,1fr);gap:3px}
 #handoff{grid-column:1/-1;grid-template-columns:minmax(92px,auto) minmax(0,1fr);gap:2px 5px;align-items:start}
 #handoff .name{white-space:normal}
 #transform-value{display:block;min-width:0;max-width:100%;overflow-wrap:anywhere;word-break:break-word}
 .card{padding:5px 6px;gap:3px 5px}
 .metric{font-size:10px}
 #badge{left:6px;top:6px;padding:4px 6px;font-size:10px}
 #loghead{padding:3px 7px}
 #logs{padding:4px 7px;font-size:9px}
}
@media (min-width:701px) and (max-width:820px){
 body{grid-template-rows:auto auto minmax(0,1fr) minmax(105px,18dvh);gap:4px}
 header{gap:5px;padding:4px 7px;flex-wrap:wrap}
 #robot-controls{order:2;gap:3px}
 #conn{order:3;flex-basis:100%;max-width:none;text-align:left}
 #cards{grid-template-columns:minmax(0,1fr) minmax(0,1fr);gap:4px}
 #handoff{grid-column:1/-1;grid-template-columns:minmax(110px,auto) minmax(0,1fr);gap:3px 8px}
 #handoff .name{white-space:nowrap}
 #transform-value{display:block;max-width:100%;overflow-wrap:anywhere;word-break:break-word}
}
@media(max-width:380px){
 .robot-card{grid-template-columns:minmax(0,1fr);gap:2px}
 .robot-card .name{font-size:10px}
 .map-gap{grid-column:1/-1;color:#a9c7d8}

 #transform-value{font-size:9px}
}
@media(max-height:520px){
 body{grid-template-rows:auto auto minmax(70px,1fr) minmax(88px,22dvh)}
 #logs{font-size:9px}
}
</style></head>
<body><header><h1>ROBOT PAIR · LIVE MAP</h1><div id="robot-controls"><button class="control-button launch-button" data-launch="robot1" onclick="launchRobot('robot1',this)">Launch R1</button><button class="control-button stop-button" onclick="stopRobot('robot1',this)">Stop R1</button><button class="control-button launch-button" data-launch="robot2" onclick="launchRobot('robot2',this)">Launch R2</button><button class="control-button stop-button" onclick="stopRobot('robot2',this)">Stop R2</button></div><span id="conn">Connecting to WSL ROS</span></header>
<section id="cards"><div class="card robot-card"><b class="name" style="color:#54b5ff">ROBOT 1</b><span id="a1" class="metric">Waiting</span><span id="m1" class="map-gap metric">Peer map: waiting for handoff</span></div><div class="card robot-card"><b class="name" style="color:#ff9c54">ROBOT 2</b><span id="a2" class="metric">Waiting</span><span id="m2" class="map-gap metric">Peer map: waiting for handoff</span></div><div id="handoff" class="card"><b class="name">HANDOFF TRANSFORM</b><span id="transform-value" class="metric">Waiting for accepted relative pose</span><b class="name">REGISTRATION MAP-CONTENT FIT</b><span id="map-fit-value" class="metric">Waiting for exact registration-input map snapshots</span></div></section>
<section id="mapbox"><canvas></canvas><span id="badge">Waiting for maps</span></section><section id="logsbox"><div id="loghead">LIVE REPORTER · ROBOT 1 + ROBOT 2</div><pre id="logs">Start both normal robot launchers to receive live reports.</pre></section>
<script>
const cv=document.querySelector("canvas"),ctx=cv.getContext("2d"),badge=document.querySelector("#badge"),conn=document.querySelector("#conn"),logs=document.querySelector("#logs");let S=null,imgs={},busy=false;
function mk(m){return m.robot+":"+m.kind+":"+m.revision}
async function update(){if(busy)return;busy=true;try{S=await(await fetch("/api/state",{cache:"no-store"})).json();for(const m of S.maps){let k=mk(m);if(!imgs[k]){let q=await fetch("/api/map.png?robot="+m.robot+"&kind="+m.kind+"&r="+m.revision);if(q.ok){let u=URL.createObjectURL(await q.blob()),im=new Image();im.onload=()=>{imgs[k]=im;URL.revokeObjectURL(u);draw()};im.src=u}}}
for(let n=1;n<=2;n++){let r=S.robots["robot"+n]||{},v=document.querySelector("#a"+n),mg=document.querySelector("#m"+n);if(mg)mg.textContent="Incoming peer map: "+(r.peerMapStatus||"waiting for handoff");if(!r.online){v.textContent="OFFLINE";continue}if(!r.active){v.textContent="NOT EXPLORING";continue}const details=[];details.push(r.productivity==null?"Productivity n/a":"Productivity "+r.productivity.toFixed(1)+"%");details.push(r.speed==null?"Speed n/a":"Speed "+r.speed.toFixed(2)+" m/s");v.textContent=details.join(" | ")}const h=S.handoffTransform,te=document.querySelector("#transform-value");te.textContent=h?(h.source+"/map -> "+h.target+"/map | x="+h.x.toFixed(2)+" m, y="+h.y.toFixed(2)+" m, yaw="+h.yaw_deg.toFixed(1)+" deg"):(S.handoffAccepted?"Accepted, transform details unavailable":"Waiting for accepted relative pose");const fit=S.handoffMapFit,fe=document.querySelector("#map-fit-value");if(fe){if(fit&&fit.status==="estimated"){const t=fit.best_fit_source_to_target,d=fit.delta_source_to_target;fe.textContent="Best "+t[0].toFixed(2)+", "+t[1].toFixed(2)+" m; yaw "+(t[2]*180/Math.PI).toFixed(1)+" deg; delta "+(d[0]*100).toFixed(1)+"/"+(d[1]*100).toFixed(1)+" cm, "+(d[2]*180/Math.PI).toFixed(2)+" deg; median "+(fit.best_fit_metrics.symmetric_median_wall_distance_m*100).toFixed(1)+" cm"}else if(fit&&fit.status==="unavailable")fe.textContent="Registration-input map fit unavailable: "+fit.reason;else fe.textContent="Registration-input map fit "+(fit&&fit.status==="calculating"?"calculating":"waiting for exact recorded map snapshots")}if(fe&&fit&&fit.status==="estimated"){const sm=new Date(fit.source_map_stamp_ns/1e6).toISOString().slice(11,23),tm=new Date(fit.target_map_stamp_ns/1e6).toISOString().slice(11,23);fe.textContent="Matching map samples r"+fit.source_map_revision+" @"+sm+"Z / r"+fit.target_map_revision+" @"+tm+"Z | "+fe.textContent}conn.textContent=S.onlineCount===0?"NO ROBOTS ONLINE":(S.activeCount===0?"NO ACTIVE EXPLORATION":(S.handoff?"SHARED MAP":(S.handoffAccepted?"HANDOFF | WAITING FOR MAP":"SEPARATE MAPS")));logs.textContent=S.logs.map(x=>String(x).replace(/\u2014/g,"-")).join("\n")||"Waiting for live reports";logs.scrollTop=logs.scrollHeight
}catch(e){conn.textContent="Reconnecting"}finally{busy=false;draw()}}
async function launchRobot(robot,button){
 if(!confirm("Launch "+robot.toUpperCase()+"? This may move the robot."))return;
 button.disabled=true;button.textContent="Starting";
 try{
  const r=await fetch("/api/launch/"+robot,{method:"POST",headers:{"Content-Type":"application/json"},body:"{}"});
  const d=await r.json();if(!r.ok||!d.ok)throw new Error(d.output||d.error||("HTTP "+r.status));
  const deadline=Date.now()+120000;
  while(Date.now()<deadline){
   await new Promise(resolve=>setTimeout(resolve,750));
   const q=await fetch("/api/launch-status/"+robot,{cache:"no-store"}),status=await q.json();
   if(status.state==="ready"){button.textContent="Running";return}
   if(status.state==="failed")throw new Error(status.output||"launch helper exited before startup completed");
  }
  throw new Error("startup is still pending; check the WSL launch log");
 }catch(e){alert("Launch failed: "+e.message);button.disabled=false;button.textContent="Launch R"+robot.slice(-1)}
}
async function stopRobot(robot,button){
 if(!confirm("Send the "+robot.toUpperCase()+" stop command?"))return;
 const label=button.textContent;button.disabled=true;button.textContent="Stopping";
 try{
  const r=await fetch("/api/stop/"+robot,{method:"POST",headers:{"Content-Type":"application/json"},body:"{}"});
  const d=await r.json();
  if(!r.ok||!d.ok)throw new Error(d.output||d.error||("HTTP "+r.status));
  alert(d.output||"Stop helper completed.");const runButton=document.querySelector('[data-launch="'+robot+'"]');if(runButton){runButton.disabled=false;runButton.textContent="Launch R"+robot.slice(-1)}
 }catch(e){alert("Stop command failed: "+e.message)}
 finally{button.disabled=false;button.textContent=label}
}
function local(p,m){let dx=p[0]-m.origin_x,dy=p[1]-m.origin_y,c=Math.cos(m.origin_yaw),s=Math.sin(m.origin_yaw);return [c*dx+s*dy,-s*dx+c*dy]}
function draw(){
let b=cv.getBoundingClientRect(),d=devicePixelRatio||1;if(!b.width||!b.height||!S)return;
cv.width=b.width*d;cv.height=b.height*d;ctx.setTransform(d,0,0,d,0,0);ctx.clearRect(0,0,b.width,b.height);
if(S.handoffAccepted&&!S.handoff){badge.textContent="HANDOFF ACCEPTED | WAITING FOR ONE FUSED MAP";return}
if(!S.maps.length){badge.textContent=S.onlineCount===0?"No robots online":(S.activeCount===0?"No active exploration":"Waiting for a live map");return}
const split=!S.handoff,map1=S.maps.find(m=>m.robot==="robot1"),gapM=.5;
const offset2=map1?map1.width*map1.resolution+gapM:0;
const layers=S.maps.map(m=>({m,off:split&&m.robot==="robot2"?offset2:0}));
let bounds=[Infinity,Infinity,-Infinity,-Infinity];
function addBound(x,y){bounds[0]=Math.min(bounds[0],x);bounds[1]=Math.min(bounds[1],y);bounds[2]=Math.max(bounds[2],x);bounds[3]=Math.max(bounds[3],y)}
for(const {m,off} of layers){
const w=m.width*m.resolution,h=m.height*m.resolution;
for(const [x,y] of [[0,0],[w,0],[0,h],[w,h]])addBound(x+off,y);
}
for(let n=1;n<=2;n++){
const id="robot"+n,r=S.robots[id],layer=layers.find(x=>x.m.robot===id)||layers[0];
if(!r||!r.online||!r.active||!layer)continue;
const m=layer.m,w=m.width*m.resolution,h=m.height*m.resolution,margin=1.0;
const points=[...(r.trail||[]),...(r.path||[])];if(r.pose)points.push([r.pose.x,r.pose.y]);
for(const p of points){const q=local(p,m);if(q[0]>=-margin&&q[0]<=w+margin&&q[1]>=-margin&&q[1]<=h+margin)addBound(q[0]+layer.off,q[1])}
}
const spanX=Math.max(.1,bounds[2]-bounds[0]),spanY=Math.max(.1,bounds[3]-bounds[1]),pad=16;
const sx=Math.min((b.width-2*pad)/spanX,(b.height-2*pad)/spanY);
const ox=pad-bounds[0]*sx+(b.width-2*pad-spanX*sx)/2;
const oy=pad+(b.height-2*pad-spanY*sx)/2;
const screen=(p,m,off)=>{const q=local(p,m);return [ox+(q[0]+off)*sx,oy+(bounds[3]-q[1])*sx]};
ctx.save();ctx.beginPath();ctx.rect(0,0,b.width,b.height);ctx.clip();
for(const {m,off} of layers){
const im=imgs[mk(m)];if(!im)continue;
const w=m.width*m.resolution,h=m.height*m.resolution,c=Math.cos(m.origin_yaw),s=Math.sin(m.origin_yaw);
const pp=[[0,0],[w,0],[0,h],[w,h]].map(([x,y])=>screen([m.origin_x+x*c-y*s,m.origin_y+x*s+y*c],m,off));
const xs=pp.map(p=>p[0]),ys=pp.map(p=>p[1]);
ctx.globalAlpha=split ? 0.94 : 1;ctx.imageSmoothingEnabled=false;
ctx.drawImage(im,Math.min(...xs),Math.min(...ys),Math.max(...xs)-Math.min(...xs),Math.max(...ys)-Math.min(...ys));ctx.globalAlpha=1;
}
for(let n=1;n<=2;n++){
const id="robot"+n,r=S.robots[id],layer=layers.find(x=>x.m.robot===id)||layers[0];
if(!r||!r.online||!r.active||!layer)continue;
const m=layer.m,off=layer.off,col=n===1?"#54b5ff":"#ff9c54";
function line(points,color,width,dashed=false){
if(!points||points.length<2)return;ctx.beginPath();
points.forEach((p,i)=>{const q=screen(p,m,off);i?ctx.lineTo(q[0],q[1]):ctx.moveTo(q[0],q[1])});
ctx.strokeStyle=color;ctx.lineWidth=width;ctx.setLineDash(dashed?[6,4]:[]);ctx.stroke();ctx.setLineDash([]);
}
for(const segment of (r.trailSegments||[r.trail||[]]))line(segment,col,2.2);line(r.path,col,2.6,true);
if(r.pose){const q=screen([r.pose.x,r.pose.y],m,off);ctx.save();ctx.translate(q[0],q[1]);ctx.rotate(-r.pose.yaw);ctx.beginPath();ctx.moveTo(12,0);ctx.lineTo(-8,-6);ctx.lineTo(-6,0);ctx.lineTo(-8,6);ctx.closePath();ctx.fillStyle=col;ctx.fill();ctx.strokeStyle="#101820";ctx.stroke();ctx.restore()}
}
ctx.restore();
badge.textContent=split?"SEPARATE MAPS | BLUE R1, ORANGE R2":"ONE FUSED MAP | BLUE R1, ORANGE R2";
}
new ResizeObserver(draw).observe(document.querySelector("#mapbox"));window.addEventListener("resize",draw);setInterval(update,900);update();
</script></body></html>"""

def _frame(x): return str(x or "").lstrip("/")
def _yaw(q): return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def _norm(x): return math.atan2(math.sin(x),math.cos(x))
def _smooth_trail(points):
    # Light five-sample smoothing removes odometry/map-frame jitter while
    # keeping the observed endpoints fixed. This affects display only.
    if len(points) < 5:
        return points
    weights = (1, 2, 3, 2, 1)
    out = [points[0]]
    for i in range(1, len(points) - 1):
        pairs = [(points[j], weights[j - i + 2])
                 for j in range(max(0, i - 2), min(len(points), i + 3))]
        total = sum(w for _, w in pairs)
        out.append((sum(pt[0] * w for pt, w in pairs) / total,
                    sum(pt[1] * w for pt, w in pairs) / total))
    out.append(points[-1])
    return out
TRAIL_MAX_GAP_S=5.0
TRAIL_MAX_JUMP_M=1.0
def _tf_at(samples,stamp_ns,max_gap_ns=30_000_000_000):
    """Interpolate one TF edge at the odometry sample time."""
    if not samples or stamp_ns < samples[0][0]:return None
    times=[item[0] for item in samples]
    index=bisect.bisect_left(times,stamp_ns)
    if index<len(samples) and times[index]==stamp_ns:return samples[index][1]
    if index==len(samples):
        last_stamp,value=samples[-1]
        return value if stamp_ns-last_stamp<=max_gap_ns else None
    left_stamp,left=samples[index-1];right_stamp,right=samples[index]
    span=right_stamp-left_stamp
    if span<=0 or span>max_gap_ns:return None
    alpha=(stamp_ns-left_stamp)/span
    yaw_delta=_norm(right[2]-left[2])
    return (left[0]+alpha*(right[0]-left[0]),
            left[1]+alpha*(right[1]-left[1]),
            _norm(left[2]+alpha*yaw_delta))

def _mul(a,b):
    x,y,t=a;X,Y,T=b;c,s=math.cos(t),math.sin(t);return x+c*X-s*Y,y+s*X+c*Y,_norm(t+T)
def _inv(a):
    x,y,t=a;c,s=math.cos(t),math.sin(t);return -c*x-s*y,s*x-c*y,-t
def _chunk(tag,data):return struct.pack(">I",len(data))+tag+data+struct.pack(">I",zlib.crc32(tag+data)&0xffffffff)
def _png(msg, occupancy=None):
    w,h=int(msg.info.width),int(msg.info.height)
    if w<1 or h<1 or w*h!=len(msg.data):return b""
    a=(np.asarray(msg.data,dtype=np.int16).reshape(h,w) if occupancy is None
       else np.asarray(occupancy,dtype=np.int16));g=np.full((h,w),132,dtype=np.uint8);g[a==0]=250;o=a>0;g[o]=250-(np.clip(a[o],0,100).astype(np.uint16)*215//100).astype(np.uint8)
    rgb=np.repeat(g[:,:,None],3,axis=2);raw=b"".join(b"\x00"+row.tobytes() for row in rgb[::-1])
    return b"\x89PNG\r\n\x1a\n"+_chunk(b"IHDR",struct.pack(">IIBBBBB",w,h,8,2,0,0,0))+_chunk(b"IDAT",zlib.compress(raw,3))+_chunk(b"IEND",b"")

def _base_full_map_snapshot_id(value):
    value=str(value or "").split("-witness-",1)[0]
    return value if re.fullmatch(r"robot[12]-full-map-\d{8}-[0-9a-fA-F]{12,}",value) else ""

def _full_map_snapshot_owner(value):
    match=re.match(r"^(robot[12])-full-map-\d{8}-[0-9a-fA-F]{12,}$",
                   str(value or "").split("-witness-",1)[0])
    return match.group(1) if match else None

def _accepted_registration_snapshot_ids(message):
    source=(getattr(message,"stationary_canonical_source_snapshot_id","")
            or getattr(message,"source_keyframe_id",""))
    target=(getattr(message,"stationary_canonical_target_snapshot_id","")
            or getattr(message,"target_keyframe_id",""))
    source=_base_full_map_snapshot_id(source)
    target=_base_full_map_snapshot_id(target)
    source_owner=_full_map_snapshot_owner(source)
    target_owner=_full_map_snapshot_owner(target)
    if not source_owner or not target_owner or source_owner==target_owner:
        return {}
    return {source_owner:source,target_owner:target}

def _accepted_registration_snapshot_hashes(message):
    source=str(getattr(message,"stationary_canonical_source_snapshot_id","") or "")
    target=str(getattr(message,"stationary_canonical_target_snapshot_id","") or "")
    if not source or not target:
        return {}
    source_owner=_full_map_snapshot_owner(source)
    target_owner=_full_map_snapshot_owner(target)
    if not source_owner or not target_owner or source_owner==target_owner:
        return {}
    source_hash=str(getattr(message,"stationary_canonical_source_map_hash","") or "")
    target_hash=str(getattr(message,"stationary_canonical_target_map_hash","") or "")
    values={source_owner:source_hash,target_owner:target_hash}
    for owner,snapshot_id in ((source_owner,source),(target_owner,target)):
        digest=str(snapshot_id).split("-witness-",1)[0].rsplit("-",1)[-1]
        if values[owner] and not values[owner].startswith(digest):
            return {}
    return values

def _map_content_fingerprint(message,values):
    info=message.info
    origin=info.origin
    orientation=origin.orientation
    metadata=(int(info.width),int(info.height),float(info.resolution),
        float(origin.position.x),float(origin.position.y),float(origin.position.z),
        float(orientation.x),float(orientation.y),float(orientation.z),
        float(orientation.w))
    digest=hashlib.blake2b(digest_size=16)
    digest.update(repr(metadata).encode("ascii"))
    digest.update(np.ascontiguousarray(values,dtype=np.int8).tobytes())
    return digest.hexdigest()

def _registration_map_sample(robot,message,values,geometry,stamp_ns):
    return {"robot":robot,"fingerprint":_map_content_fingerprint(message,values),
        "frame":_frame(message.header.frame_id),"header_stamp_ns":stamp_ns,
        "grid":values.copy(),"geometry":dict(geometry)}

def _select_registration_map_pair(histories,expected_ids,expected_hashes=None):
    selected={}
    for robot in ("robot1","robot2"):
        expected=str(expected_ids.get(robot,""))
        match=re.match(r"^robot[12]-full-map-(\d{8})-([0-9a-fA-F]{12,})$",expected)
        if not match:
            return None
        expected_revision=int(match.group(1))
        expected_hash=str((expected_hashes or {}).get(robot,"") or "")
        expected_prefix=match.group(2)
        candidates=[item for item in histories.get(robot,())
                    if item.get("robot")==robot
                    and item.get("frame")==f"{robot}/map"
                    and ((item.get("fingerprint","")==expected_hash) if expected_hash
                         else item.get("fingerprint","").startswith(expected_prefix))]
        if not candidates:
            return None
        sample=min(candidates,key=lambda item:int(item["header_stamp_ns"]))
        selected[robot]={**sample,"snapshot_id":expected,
                         "revision":expected_revision}
    return selected

class Dashboard(Node):
    def __init__(self,port):
        super().__init__("robot_pair_dashboard");self.lock=threading.RLock();self.launch_lock=threading.Lock();self.launches={};self.maps={};self.rev={};self.odom={};self.odom_wall={};self.map_frames={r:f"{r}/map" for r in ("robot1","robot2")};self.trails={r:deque(maxlen=8000) for r in ("robot1","robot2")};self.ttrail={};self.paths={r:{"plan":None,"active":None} for r in ("robot1","robot2")};self.tf={};self.tf_stamp={};self.tf_history={};self.tf_static={};self.handoff=False;self.logs=deque(maxlen=300);self.prod={};self.speed={};self.report_wall={};self.report_terminal={r:False for r in ("robot1","robot2")};self.handoff_transform=None;self.previous_active_count=0;self.handoff_start_wall=None;self.handoff_stamp_ns=0;self.peer_map_receipts={r:[] for r in ("robot1","robot2")};self.peer_map_latest={r:None for r in ("robot1","robot2")};self.peer_map_baseline={r:None for r in ("robot1","robot2")};self.registration_map_history={r:deque(maxlen=16) for r in ("robot1","robot2")};self.handoff_map_snapshot_ids={};self.handoff_map_snapshot_hashes={};self.handoff_map_fit=None
        mq=QoSProfile(history=QoSHistoryPolicy.KEEP_LAST,depth=1,reliability=QoSReliabilityPolicy.RELIABLE,durability=QoSDurabilityPolicy.TRANSIENT_LOCAL);pq=QoSProfile(depth=1,reliability=QoSReliabilityPolicy.RELIABLE,durability=QoSDurabilityPolicy.VOLATILE);oq=QoSProfile(depth=10,reliability=QoSReliabilityPolicy.BEST_EFFORT);tq=QoSProfile(depth=100,reliability=QoSReliabilityPolicy.BEST_EFFORT)
        for r in ("robot1","robot2"):
            for k in ("map","shared_map"):self.create_subscription(OccupancyGrid,f"/{r}/{k}",lambda m,r=r,k=k:self.map_cb(r,k,m),mq)
            self.create_subscription(Odometry,f"/{r}/odom",lambda m,r=r:self.odom_cb(r,m),oq)
            for k in ("plan","active_follow_path"):self.create_subscription(Path,f"/{r}/{k}",lambda m,r=r,k=k:self.path_cb(r,k,m),pq)
        self.create_subscription(TFMessage,"/tf",lambda m:self.tf_cb(m,False),tq)
        self.create_subscription(TFMessage,"/tf_static",lambda m:self.tf_cb(m,True),mq)
        self.create_subscription(RelativePoseHypothesis,"/cslam/relative_pose/hypotheses",self.hand_cb,QoSProfile(depth=10,reliability=QoSReliabilityPolicy.RELIABLE))
        for r in ("robot1","robot2"):
            peer="robot2" if r=="robot1" else "robot1"
            self.create_subscription(PeerMap,f"/cslam/unknown_pose/{peer}/local_map",lambda m,r=r:self.peer_map_cb(r,m),mq)
        self.http=self.http_start(port)
    def map_cb(self,r,k,m):
        h,w=int(m.info.height),int(m.info.width)
        if h<1 or w<1 or h*w!=len(m.data):return
        occupancy=np.asarray(m.data,dtype=np.int8).reshape(h,w)
        b=_png(m,occupancy)
        if not b:return
        o=m.info.origin
        stamp_ns=int(m.header.stamp.sec)*1_000_000_000+int(m.header.stamp.nanosec)
        geometry={"origin_x":float(o.position.x),"origin_y":float(o.position.y),
            "origin_yaw":_yaw(o.orientation),"resolution":float(m.info.resolution)}
        registration_sample=(_registration_map_sample(r,m,occupancy,geometry,stamp_ns)
                             if k=="map" else None)
        with self.lock:
            key=(r,k);self.rev[key]=self.rev.get(key,0)+1;self.maps[key]={"robot":r,"kind":k,"revision":self.rev[key],"frame":_frame(m.header.frame_id),"width":w,"height":h,"resolution":float(m.info.resolution),"origin_x":geometry["origin_x"],"origin_y":geometry["origin_y"],"origin_yaw":geometry["origin_yaw"],"header_stamp_ns":stamp_ns,"png":b}
            if k=="map":
                self.map_frames[r]=_frame(m.header.frame_id)
                history=self.registration_map_history[r]
                if not any(item["fingerprint"]==registration_sample["fingerprint"]
                           for item in history):
                    history.append(registration_sample)
        if k=="map":self._maybe_fit_handoff_maps()
    def odom_cb(self,r,m):
        p=m.pose.pose;item=(float(p.position.x),float(p.position.y),_yaw(p.orientation));wall_now=time.monotonic()
        stamp_ns=int(m.header.stamp.sec)*1_000_000_000+int(m.header.stamp.nanosec)
        if stamp_ns==0:stamp_ns=int(self.get_clock().now().nanoseconds)
        with self.lock:
            self.odom_wall[r]=wall_now
            odom_frame=_frame(m.header.frame_id);self.odom[r]=(item,odom_frame);self.speed[r]=abs(float(m.twist.twist.linear.x))
            # Freeze each trail sample in its local map frame using the TF at
            # that odometry timestamp. Later SLAM corrections must not move
            # all previously drawn samples together.
            local_frame=self.map_frames.get(r,f"{r}/map")
            transform=self.xform_at(local_frame,odom_frame,stamp_ns)
            if transform is None:return
            local_pose=_mul(transform,item)
            tr=self.trails[r]
            if (not tr or math.hypot(local_pose[0]-tr[-1][0],local_pose[1]-tr[-1][1])>=.025
                    or wall_now-self.ttrail.get(r,0)>=.5):
                tr.append((local_pose[0],local_pose[1],local_pose[2],local_frame,stamp_ns));self.ttrail[r]=wall_now
    def path_cb(self,r,k,m):
        pts=[(float(p.pose.position.x),float(p.pose.position.y)) for p in m.poses]
        with self.lock:
            name="active" if k=="active_follow_path" else "plan"
            value=(pts,_frame(m.header.frame_id)) if pts else None
            self.paths[r][name]=value
            if name=="active" and value is None:
                self.paths[r]["plan"]=None
    def peer_map_cb(self,receiver,m):
        stamp=int(m.export_stamp.sec)*1_000_000_000+int(m.export_stamp.nanosec)
        identity=(stamp,int(m.revision))
        with self.lock:
            previous=self.peer_map_latest.get(receiver)
            self.peer_map_latest[receiver]=identity if previous is None or identity>previous else previous
            baseline=self.peer_map_baseline.get(receiver)
            expected_source="robot2" if receiver=="robot1" else "robot1"
            newer_than_handoff=(not self.handoff_stamp_ns or stamp>self.handoff_stamp_ns)
            if (self.handoff_start_wall is not None
                    and m.source_robot_id==expected_source and newer_than_handoff
                    and (baseline is None or identity>baseline)):
                self.peer_map_receipts[receiver].append(time.monotonic())
                self.peer_map_baseline[receiver]=identity
    def hand_cb(self,m):
        if m.accepted and m.status=="ACCEPTED":
            source,target=str(m.source_robot_id),str(m.target_robot_id)
            t=m.source_to_target
            pose=(float(t.translation.x),float(t.translation.y),_yaw(t.rotation))
            if (source,target)==("robot2","robot1"):
                pose=_inv(pose)
                source,target="robot1","robot2"
            if (source,target)!=("robot1","robot2"):
                return
            snapshot_ids=_accepted_registration_snapshot_ids(m)
            snapshot_hashes=_accepted_registration_snapshot_hashes(m)
            with self.lock:
                first_handoff=not self.handoff
                if first_handoff:
                    self.handoff_start_wall=time.monotonic()
                    self.handoff_stamp_ns=int(m.header.stamp.sec)*1_000_000_000+int(m.header.stamp.nanosec)
                    self.peer_map_receipts={r:[] for r in ("robot1","robot2")}
                    self.peer_map_baseline=dict(self.peer_map_latest)
                    self.handoff_map_fit={"status":"waiting",
                        "reason":"waiting for exact registration-input map snapshots"}
                self.handoff=True
                if first_handoff or self.handoff_transform is None:
                    self.handoff_transform={"source":source,"target":target,
                        "x":pose[0],"y":pose[1],"yaw_deg":math.degrees(pose[2])}
                    self.handoff_map_snapshot_ids=snapshot_ids
                    self.handoff_map_snapshot_hashes=snapshot_hashes
            self._maybe_fit_handoff_maps()
    def _maybe_fit_handoff_maps(self):
        with self.lock:
            if (not self.handoff or not self.handoff_transform or
                    (self.handoff_map_fit and self.handoff_map_fit.get("status")
                     in ("calculating","estimated"))):
                return
            expected=dict(self.handoff_map_snapshot_ids)
            if set(expected)!={"robot1","robot2"}:
                self.handoff_map_fit={"status":"unavailable",
                    "reason":"accepted hypothesis does not identify full-map registration inputs"}
                return
            pair=_select_registration_map_pair(self.registration_map_history,expected,
                self.handoff_map_snapshot_hashes)
            if pair is None:
                self.handoff_map_fit={"status":"waiting",
                    "reason":"waiting for the exact map snapshots used by registration"}
                return
            source=self.handoff_transform.get("source")
            target=self.handoff_transform.get("target")
            source_map=pair[source]
            target_map=pair[target]
            accepted=(self.handoff_transform["x"],self.handoff_transform["y"],
                math.radians(self.handoff_transform["yaw_deg"]))
            self.handoff_map_fit={"status":"calculating"}
        threading.Thread(target=self._calculate_handoff_map_fit,
            args=(source_map,target_map,accepted),daemon=True).start()
    def _calculate_handoff_map_fit(self,source_map,target_map,accepted):
        try:
            fit=estimate_occupancy_map_alignment(
                source_map["grid"],source_map["geometry"],
                target_map["grid"],target_map["geometry"],accepted)
            fit["source_map_frame"]=source_map["frame"]
            fit["target_map_frame"]=target_map["frame"]
            fit["source_map_stamp_ns"]=source_map["header_stamp_ns"]
            fit["target_map_stamp_ns"]=target_map["header_stamp_ns"]
            fit["source_map_snapshot_id"]=source_map["snapshot_id"]
            fit["target_map_snapshot_id"]=target_map["snapshot_id"]
            fit["source_map_revision"]=source_map["revision"]
            fit["target_map_revision"]=target_map["revision"]
            fit["map_fit_time_basis"]=(
                "exact registration map content; displayed stamp is the first "
                "recorded local OccupancyGrid sample with the same fingerprint")
        except Exception as exc:
            fit={"status":"unavailable","reason":f"map fit failed: {exc}"}
        with self.lock:
            self.handoff_map_fit=fit
    def tf_cb(self,m,is_static=False):
        with self.lock:
            for t in m.transforms:
                key=(_frame(t.header.frame_id),_frame(t.child_frame_id))
                value=(float(t.transform.translation.x),float(t.transform.translation.y),_yaw(t.transform.rotation))
                if is_static:
                    self.tf[key]=value
                    self.tf_static[key]=value
                    continue
                stamp=int(t.header.stamp.sec)*1_000_000_000+int(t.header.stamp.nanosec)
                previous=self.tf_stamp.get(key)
                if previous is not None and stamp<previous:continue
                self.tf[key]=value
                self.tf_stamp[key]=stamp
                history=self.tf_history.setdefault(key,deque(maxlen=512))
                if history and stamp==history[-1][0]:history[-1]=(stamp,value)
                else:history.append((stamp,value))
    def xform_at(self,target,source,stamp_ns):
        if target==source:return (0.,0.,0.)
        edges=dict(self.tf_static)
        for key,history in self.tf_history.items():
            value=_tf_at(history,stamp_ns)
            if value is not None:edges[key]=value
        adj={}
        for (parent,child),value in edges.items():
            adj.setdefault(child,[]).append((parent,value))
            adj.setdefault(parent,[]).append((child,_inv(value)))
        todo=[(source,(0.,0.,0.))];seen={source}
        while todo:
            frame,value=todo.pop(0)
            for nxt,edge in adj.get(frame,[]):
                if nxt in seen:continue
                composed=_mul(edge,value)
                if nxt==target:return composed
                seen.add(nxt);todo.append((nxt,composed))
        return None
    def trail_in_frame(self,r,target):
        segments=[];current=[];previous_stamp=None;previous_point=None;frame_transforms={}
        for x,y,yaw,source_frame,stamp_ns in self.trails[r]:
            transform=frame_transforms.get(source_frame)
            if transform is None:
                transform=(0.,0.,0.) if source_frame==target else self.xform(target,source_frame)
                frame_transforms[source_frame]=transform
            if transform is None:
                if len(current)>=2:segments.append(current)
                current=[];previous_stamp=None;previous_point=None
                continue
            point=_mul(transform,(x,y,yaw))
            xy=(point[0],point[1])
            dt_s=(stamp_ns-previous_stamp)/1e9 if previous_stamp is not None else 0.0
            jump=(math.hypot(xy[0]-previous_point[0],xy[1]-previous_point[1])
                  if previous_point is not None else 0.0)
            if current and (dt_s<=0.0 or dt_s>TRAIL_MAX_GAP_S or jump>TRAIL_MAX_JUMP_M):
                if len(current)>=2:segments.append(current)
                current=[]
            current.append(xy);previous_stamp=stamp_ns;previous_point=xy
        if len(current)>=2:segments.append(current)
        smoothed=[_smooth_trail(segment) for segment in segments]
        flat=[point for segment in smoothed for point in segment]
        return flat,smoothed
    def xform(self,target,source):
        if target==source:return (0.,0.,0.)
        adj={}
        for (p,c),v in self.tf.items():adj.setdefault(c,[]).append((p,v));adj.setdefault(p,[]).append((c,_inv(v)))
        todo=[(source,(0.,0.,0.))];seen={source}
        while todo:
            f,v=todo.pop(0)
            for nxt,e in adj.get(f,[]):
                if nxt in seen:continue
                u=_mul(e,v)
                if nxt==target:return u
                seen.add(nxt);todo.append((nxt,u))
        return None
    def pts(self,pts,src,dst):
        t=self.xform(dst,src)
        if t is None:return []
        return [[_mul(t,(item[0],item[1],0.))[0],_mul(t,(item[0],item[1],0.))[1]] for item in pts]
    def snapshot(self):
        with self.lock:
            wall_now=time.monotonic()
            online={r:(r in self.odom_wall and 0.0<=wall_now-self.odom_wall[r]<=3.0)
                    for r in ("robot1","robot2")}
            online_count=sum(online.values())
            active={r:(r in self.report_wall and wall_now-self.report_wall[r]<=12.0
                       and not self.report_terminal.get(r,False))
                    for r in ("robot1","robot2")}
            active_count=sum(active.values())
            visible={r:(online[r] and active[r]) for r in ("robot1","robot2")}
            if active_count>0 and self.previous_active_count==0:
                self.handoff=False
                self.handoff_transform=None
                self.handoff_map_fit=None
                self.handoff_map_snapshot_ids={}
                self.handoff_map_snapshot_hashes={}
                self.handoff_start_wall=None
                self.peer_map_receipts={r:[] for r in ("robot1","robot2")}
                self.peer_map_baseline=dict(self.peer_map_latest)
            self.previous_active_count=active_count
            if active_count==0:
                self.handoff=False
            shared_maps=[self.maps[(r,"shared_map")] for r in ("robot1","robot2")
                         if visible[r] and (r,"shared_map") in self.maps]
            merged=self.handoff and bool(shared_maps)
            if merged:
                m=shared_maps[0];maps=[{k:v for k,v in m.items() if k!="png"}]
            else:
                maps=[{k:v for k,v in self.maps[(r,"map")].items() if k!="png"}
                      for r in ("robot1","robot2") if visible[r] and (r,"map") in self.maps]
            robots={}
            for r in ("robot1","robot2"):
                own=next((m for m in maps if m["robot"]==r),None)
                # Shared map frames are expected to be common; pre-handoff each robot uses its local frame.
                target=own["frame"] if own else (maps[0]["frame"] if maps and merged else "")
                od=self.odom.get(r);pose=None;trail=[];trail_segments=[];path=[]
                if od and target:
                    t=self.xform(target,od[1])
                    if t is not None:
                        p=_mul(t,od[0]);pose={"x":p[0],"y":p[1],"yaw":p[2]}
                        trail,trail_segments=self.trail_in_frame(r,target)
                pa=self.paths[r]["active"] or self.paths[r]["plan"]
                if pa and pa[0] and target:path=self.pts(pa[0],pa[1],target)
                gap=summarize_map_gaps(self.handoff_start_wall, self.peer_map_receipts[r], wall_now)
                if self.handoff_start_wall is None:
                    gap_text="waiting for handoff"
                elif gap["current_gap_s"]>0:
                    gap_text=f"GAP {gap['current_gap_s']:.1f}s · {gap['gap_count']} total · {gap['total_gap_s']:.1f}s"
                elif gap["gap_count"]:
                    gap_text=f"reconnected · {gap['gap_count']} gaps · {gap['total_gap_s']:.1f}s total"
                elif gap["received"]:
                    gap_text="connected"
                else:
                    gap_text="awaiting first peer map"
                robots[r]={"online":online[r],"active":active[r],"pose":pose,"trail":trail,"trailSegments":trail_segments,"path":path,"speed":self.speed.get(r),"productivity":self.prod.get(r),"peerMapStatus":gap_text}
            return {"handoff":merged,"handoffAccepted":self.handoff,"handoffTransform":dict(self.handoff_transform) if self.handoff_transform else None,"handoffMapFit":dict(self.handoff_map_fit) if self.handoff_map_fit else None,"onlineCount":online_count,"activeCount":active_count,"maps":maps,"robots":robots,"logs":list(self.logs)}
    def map_bytes(self,r,k,rev):
        with self.lock:
            m=self.maps.get((r,k));return m["png"] if m and m["revision"]==rev else b""
    def http_start(self,port):
        n=self
        class H(BaseHTTPRequestHandler):
            def log_message(self,*a):pass
            def out(self,c,t,b):
                self.send_response(c);self.send_header("Content-Type",t);self.send_header("Content-Length",str(len(b)));self.send_header("Cache-Control","no-store");self.end_headers()
                try:self.wfile.write(b)
                except (BrokenPipeError,ConnectionResetError):pass
            def do_GET(self):
                u=urlsplit(self.path)
                if u.path=="/":self.out(200,"text/html; charset=utf-8",PAGE.encode())
                elif u.path.startswith("/api/launch-status/"):
                    robot=u.path.rsplit("/",1)[-1]
                    if robot not in ("robot1","robot2"):
                        self.out(404,"application/json",b"{}")
                        return
                    with n.launch_lock: entry=n.launches.get(robot)
                    if entry is None:
                        status={"state":"idle","output":""}
                    else:
                        process=entry["process"]
                        try:
                            with open(entry["log_path"],"r",encoding="utf-8",errors="replace") as f: output=f.read()[-3000:]
                        except OSError: output=""
                        if "run remains remote after the viewer closes." in output:
                            state="ready"
                        elif "ERROR:" in output or process.poll() is not None:
                            state="failed"
                        else:
                            state="starting"
                        status={"state":state,"output":output}
                    self.out(200,"application/json",json.dumps(status).encode())
                elif u.path=="/api/state":self.out(200,"application/json",json.dumps(n.snapshot(),separators=(",",":")).encode())
                elif u.path=="/api/map.png":
                    q=parse_qs(u.query);b=n.map_bytes(q.get("robot",[""])[0],q.get("kind",["map"])[0],int(q.get("r",["0"])[0]));self.out(200,"image/png",b) if b else self.out(404,"text/plain",b"map revision expired")
                else:self.out(404,"text/plain",b"not found")
            def do_POST(self):
                u=urlsplit(self.path)
                if u.path.startswith("/api/launch/"):
                    robot=u.path.rsplit("/",1)[-1]
                    try:
                        size=int(self.headers.get("Content-Length","0"))
                        if not 0<size<=1024: raise ValueError()
                        self.rfile.read(size)
                    except (ValueError,TypeError):
                        self.out(400,"application/json",b"{\"ok\":false,\"error\":\"bad request\"}")
                        return
                    origin=self.headers.get("Origin","");host=self.headers.get("Host","")
                    if robot not in ("robot1","robot2") or not origin or urlsplit(origin).netloc!=host:
                        self.out(403,"application/json",b"{\"ok\":false,\"error\":\"forbidden\"}")
                        return
                    helper=os.path.expanduser("~/"+robot+"_visual")
                    if not os.path.isfile(helper) or not os.access(helper,os.X_OK):
                        self.out(500,"application/json",json.dumps({"ok":False,"error":"launch helper is missing or not executable"}).encode())
                        return
                    with n.launch_lock:
                        old=n.launches.get(robot)
                        if old is not None and old["process"].poll() is None:
                            self.out(409,"application/json",b"{\"ok\":false,\"error\":\"launch helper is already running\"}")
                            return
                        log_path=f"/tmp/robot_pair_{robot}_visual_launch.log"
                        try:
                            with open(log_path,"wb") as log:
                                process=subprocess.Popen([helper],stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT,start_new_session=True,close_fds=True)
                        except OSError as e:
                            self.out(500,"application/json",json.dumps({"ok":False,"error":str(e)}).encode())
                            return
                        n.launches[robot]={"process":process,"log_path":log_path}
                    self.out(202,"application/json",json.dumps({"ok":True,"pid":process.pid}).encode())
                    return
                if u.path.startswith("/api/stop/"):
                    robot=u.path.rsplit("/",1)[-1]
                    try:
                        size=int(self.headers.get("Content-Length","0"))
                        if not 0<size<=1024: raise ValueError()
                        self.rfile.read(size)
                    except (ValueError,TypeError):
                        self.out(400,"application/json",b"{\"ok\":false,\"error\":\"bad request\"}")
                        return
                    origin=self.headers.get("Origin","")
                    host=self.headers.get("Host","")
                    if robot not in ("robot1","robot2") or not origin or urlsplit(origin).netloc != host:
                        self.out(403,"application/json",b"{\"ok\":false,\"error\":\"forbidden\"}")
                        return
                    helper=os.path.expanduser("~/"+robot+"_stop")
                    try:
                        result=subprocess.run([helper],capture_output=True,text=True,timeout=55,check=False)
                        payload={"ok":result.returncode==0,"returncode":result.returncode,"output":(result.stdout+result.stderr)[-4000:]}
                        if payload["ok"]:
                            with n.launch_lock: entry=n.launches.pop(robot,None)
                            if entry is not None and entry["process"].poll() is None:
                                try: os.killpg(entry["process"].pid,signal.SIGINT)
                                except ProcessLookupError: pass
                                try: entry["process"].wait(timeout=3)
                                except subprocess.TimeoutExpired:
                                    try: os.killpg(entry["process"].pid,signal.SIGTERM)
                                    except ProcessLookupError: pass
                                    try: entry["process"].wait(timeout=1)
                                    except subprocess.TimeoutExpired:
                                        try: os.killpg(entry["process"].pid,signal.SIGKILL)
                                        except ProcessLookupError: pass
                        self.out(200 if payload["ok"] else 502,"application/json",json.dumps(payload).encode())
                    except subprocess.TimeoutExpired:
                        self.out(504,"application/json",b"{\"ok\":false,\"error\":\"stop helper timed out\"}")
                    except OSError as e:
                        self.out(500,"application/json",json.dumps({"ok":False,"error":str(e)}).encode())
                    return
                robot=u.path.rsplit("/",1)[-1]
                try:
                    size=int(self.headers.get("Content-Length","0"))
                    if robot not in ("robot1","robot2") or not 0<size<=65536:raise ValueError()
                    lines=json.loads(self.rfile.read(size)).get("lines",[])
                    if not isinstance(lines,list):raise ValueError()
                    if lines:
                        now=time.monotonic()
                        with n.lock:
                            n.report_wall[robot]=now
                            for line in lines[-50:]:
                                s=str(line)[:2000];n.logs.append(s);low=s.lower()
                                m=re.search(r"productivity=([0-9.]+)%",s)
                                if m:n.prod[robot]=float(m.group(1))
                                if (any(token in low for token in ("mission complete","mission incomplete","mission failed","state 5"))
                                        or re.search(r"\bcomplete\b",low)):
                                    n.report_terminal[robot]=True
                                elif any(token in low for token in ("allocating","navigating","evaluating","goal pending","navigation succeeded","productivity=","new local work invalidated completion")):
                                    n.report_terminal[robot]=False
                    self.out(204,"text/plain",b"")
                except Exception:self.out(400,"text/plain",b"bad payload")
        server=ThreadingHTTPServer(("0.0.0.0",port),H);server.daemon_threads=True;threading.Thread(target=server.serve_forever,daemon=True).start();return server
    def close(self):self.http.shutdown();self.http.server_close()

def dashboard_self_test():
    from types import SimpleNamespace
    source="robot1-full-map-00000006-35bbadee48e6-witness-abc"
    target="robot2-full-map-00000006-5d3545156f94-witness-def"
    message=SimpleNamespace(
        stationary_canonical_source_snapshot_id=source,
        stationary_canonical_target_snapshot_id=target,
        stationary_canonical_source_map_hash="35bbadee48e6"+"0"*20,
        stationary_canonical_target_map_hash="5d3545156f94"+"1"*20,
        source_keyframe_id="",target_keyframe_id="")
    expected=_accepted_registration_snapshot_ids(message)
    hashes=_accepted_registration_snapshot_hashes(message)
    assert expected=={
        "robot1":"robot1-full-map-00000006-35bbadee48e6",
        "robot2":"robot2-full-map-00000006-5d3545156f94"}
    old={"robot":"robot1","fingerprint":hashes["robot1"],
         "frame":"robot1/map","header_stamp_ns":100}
    other={"robot":"robot2","fingerprint":hashes["robot2"],
           "frame":"robot2/map","header_stamp_ns":101}
    histories={
        "robot1":[{"robot":"robot1","fingerprint":"aaaaaaaaaaaa",
                   "frame":"robot1/map","header_stamp_ns":200},old],
        "robot2":[{"robot":"robot2","fingerprint":"bbbbbbbbbbbb",
                   "frame":"robot2/map","header_stamp_ns":201},other]}
    selected=_select_registration_map_pair(histories,expected,hashes)
    assert selected["robot1"]["header_stamp_ns"]==100
    assert selected["robot2"]["header_stamp_ns"]==101
    assert _select_registration_map_pair(histories,{
        "robot1":"missing","robot2":expected["robot2"]}) is None

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("--port",type=int,default=8090)
    ap.add_argument("--self-test",action="store_true")
    args=ap.parse_args()
    if args.self_test:
        dashboard_self_test()
        print("dashboard self-test passed")
        return 0
    rclpy.init()
    n=Dashboard(args.port)
    print(f"ROBOT_PAIR_DASHBOARD_READY http://localhost:{args.port}/",flush=True)
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n.close();n.destroy_node();rclpy.shutdown()
    return 0

if __name__=="__main__":main()
