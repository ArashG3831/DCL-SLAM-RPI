#!/usr/bin/env python3
"""Offline rosbag-to-observer adapter used by ~/robot_pair_video."""
from __future__ import annotations
import datetime as dt
import io
import json
from pathlib import Path
import shlex
import subprocess
import tarfile
import tempfile
import shutil

SSH_OPTIONS = ["-o", "BatchMode=yes", "-o", "ConnectTimeout=4",
               "-o", "ConnectionAttempts=1"]

REMOTE_SCRIPT = r'''
import csv, datetime as dt, hashlib, json, math, sys, tarfile, tempfile
from pathlib import Path
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
CFG=json.loads(r"""__CONFIG__""")
robot=CFG["robot"]; run_id=CFG["run_id"]
artifact=Path(CFG["artifact_path"]); bag=artifact/"raw/rosbag"
start_s=float(CFG["start_s"])
diag_path=artifact/"runtime_diagnostics.jsonl"
wanted={f"/{robot}/map",f"/{robot}/shared_map",f"/{robot}/odom",f"/{robot}/cmd_vel",
 f"/{robot}/active_follow_path",f"/{robot}/frontier_candidates",
 f"/{robot}/distributed_event",f"/{robot}/distributed_status",
 "/tf","/tf_static"}

def ts(header,fallback):
 try:
  n=int(header.stamp.sec)*1000000000+int(header.stamp.nanosec)
  return n if n>0 else int(fallback)
 except Exception:return int(fallback)
def elapsed(n):return max(0.0,n/1e9-start_s)
def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def write_jsonl(p,rows):
 p.parent.mkdir(parents=True,exist_ok=True)
 with p.open("w",encoding="utf-8") as f:
  for r in rows:f.write(json.dumps(r,separators=(",",":"),allow_nan=False)+"\n")
def write_csv(p,fields,rows):
 p.parent.mkdir(parents=True,exist_ok=True)
 with p.open("w",newline="",encoding="utf-8") as f:
  w=csv.DictWriter(f,fieldnames=fields,extrasaction="ignore");w.writeheader();w.writerows(rows)
def candidate(c):
 return {"frontier_id":str(c.frontier_id),
  "physical_signature":str(c.physical_frontier_id or c.frontier_id),
  "centroid":[float(c.centroid.x),float(c.centroid.y)],
  "bounds":[float(c.bounding_box_min.x),float(c.bounding_box_min.y),
            float(c.bounding_box_max.x),float(c.bounding_box_max.y)],
  "approach":[float(c.approach_pose.pose.position.x),float(c.approach_pose.pose.position.y)],
  "goal_yaw":yaw(c.approach_pose.pose.orientation),
  "score":float(c.score),"visible_reveal_gain":float(c.information_gain),
  "path_length_m":float(c.path_length_m),"local_path_length_m":float(c.local_path_length_m),
  "path_heading_cost_rad":float(c.heading_change_rad),
  "path_samples":[[float(p.x),float(p.y)] for p in c.local_path_samples]}
def main():
 observer=Path(tempfile.mkdtemp(prefix="rpair_bag_"))/"observer"/run_id
 (observer/"forensic/maps").mkdir(parents=True,exist_ok=True)
 maps=[];map_receipts=[];tf_rows=[];odoms=[];cmds=[];statuses=[];events=[];batches=[];paths=[]
 base_tf_poses=[];odom_source="topic";counts={}
 reader=rosbag2_py.SequentialReader()
 reader.open(rosbag2_py.StorageOptions(uri=str(bag),storage_id="sqlite3"),
  rosbag2_py.ConverterOptions(input_serialization_format="cdr",output_serialization_format="cdr"))
 type_map={x.name:x.type for x in reader.get_all_topics_and_types()}
 selected=sorted(wanted.intersection(type_map))
 map_topics={f"/{robot}/map",f"/{robot}/shared_map"}
 if "/tf" not in selected:
  raise RuntimeError("rosbag lacks /tf")
 if not map_topics.intersection(selected):
  raise RuntimeError(f"rosbag lacks {robot}/map and {robot}/shared_map")
 reader.set_filter(rosbag2_py.StorageFilter(topics=selected))
 classes={n:get_message(type_map[n]) for n in selected}
 last_digest_by_frame={};last_map=None;seq=0
 while reader.has_next():
  topic,raw,bag_ns=reader.read_next();m=deserialize_message(raw,classes[topic]);counts[topic]=counts.get(topic,0)+1
  if topic in map_topics:
   n=ts(m.header,bag_ns);e=elapsed(n);g=np.asarray(m.data,dtype=np.int8).reshape((m.info.height,m.info.width))
   geom=(m.info.width,m.info.height,m.info.resolution,m.info.origin.position.x,m.info.origin.position.y,m.info.origin.orientation.z,m.info.origin.orientation.w)
   frame_key=str(m.header.frame_id or topic)
   digest=hashlib.blake2b(g.tobytes()+repr(geom).encode()+frame_key.encode(),digest_size=12).hexdigest()
   known=int(np.count_nonzero(g>=0));occupied=int(np.count_nonzero(g>=65))
   map_receipts.append({"event_type":"MAP_RECEIVED","robot_id":robot,
    "map_key":"shared_map" if topic==f"/{robot}/shared_map" else "map",
    "elapsed_s":e,"wall_elapsed_s":max(0.0,bag_ns/1e9-start_s),
    "header_stamp_s":n/1e9,"received_ros_time_s":bag_ns/1e9,
    "received_wall_elapsed_s":max(0.0,bag_ns/1e9-start_s),
    "width":m.info.width,"height":m.info.height,
    "resolution":m.info.resolution,"known_cells":known,"occupied_cells":occupied,
    "frame_id":m.header.frame_id,"source":"rosbag","topic":topic,
    "data_sha256":hashlib.sha256(g.tobytes()).hexdigest()})
   if digest!=last_digest_by_frame.get((topic,frame_key)):
    meta={"robot_id":robot,"frame_id":m.header.frame_id,"source_topic":topic,"header_stamp_s":n/1e9,
     "received_ros_time_s":n/1e9,"received_wall_elapsed_s":e,"snapshot_kind":"snapshot",
     "resolution":float(m.info.resolution),"width":int(m.info.width),"height":int(m.info.height),
     "origin":{"position":{"x":float(m.info.origin.position.x),"y":float(m.info.origin.position.y),
        "z":float(m.info.origin.position.z)},
       "orientation":{"x":float(m.info.origin.orientation.x),"y":float(m.info.origin.orientation.y),
        "z":float(m.info.origin.orientation.z),"w":float(m.info.origin.orientation.w)}}}
    p=observer/"forensic/maps"/f"{robot}_{len(maps):05d}_map.npz"
    np.savez_compressed(p,occupancy=g,metadata_json=np.asarray(json.dumps(meta,separators=(",",":"))))
    maps.append((n,p,g.copy(),meta));last_digest_by_frame[(topic,frame_key)]=digest
   last_map=(n,g.copy(),meta)
  elif topic==f"/{robot}/odom":
   n=ts(m.header,bag_ns);odoms.append({"n":n,"bag":bag_ns,"x":float(m.pose.pose.position.x),
    "y":float(m.pose.pose.position.y),"yaw":yaw(m.pose.pose.orientation),
    "vx":float(m.twist.twist.linear.x),"vy":float(m.twist.twist.linear.y),
    "wz":float(m.twist.twist.angular.z),"frame":m.header.frame_id,"child":m.child_frame_id})
  elif topic==f"/{robot}/cmd_vel":
   n=ts(m.header,bag_ns);cmds.append({"n":n,"vx":float(m.twist.linear.x),
    "vy":float(m.twist.linear.y),"wz":float(m.twist.angular.z)})
  elif topic in ("/tf","/tf_static"):
   for t in m.transforms:
    n=ts(t.header,bag_ns);parent=t.header.frame_id.lstrip("/");child=t.child_frame_id.lstrip("/")
    if (parent,child) not in ((f"{robot}/map",f"{robot}/odom"),
                               ("shared_map",f"{robot}/odom"),
                               (f"{robot}/odom",f"{robot}/base_link")):continue
    tf_rows.append({"n":n,"target":parent,"source":child,"x":float(t.transform.translation.x),
      "y":float(t.transform.translation.y),"z":float(t.transform.translation.z),
      "qx":float(t.transform.rotation.x),"qy":float(t.transform.rotation.y),
      "qz":float(t.transform.rotation.z),"qw":float(t.transform.rotation.w)})
    if parent==f"{robot}/odom" and child==f"{robot}/base_link":
     base_tf_poses.append({"n":n,"x":float(t.transform.translation.x),
      "y":float(t.transform.translation.y),"yaw":yaw(t.transform.rotation),
      "frame":parent,"child":child})
  elif topic==f"/{robot}/distributed_status":
   n=ts(m.header,bag_ns);e=elapsed(n)
   names={0:"WAITING_FOR_INPUTS",1:"BIDDING",2:"WAITING_FOR_MATCHING_DECISION",
    3:"NAVIGATING",4:"DEGRADED_SOLO",5:"COMPLETE",6:"BLOCKED",7:"WAITING_FOR_TRAFFIC"}
   r={"event_type":"DISTRIBUTED_STATUS","robot_id":m.source_robot_id or robot,
    "source":topic,"elapsed_s":e,"wall_elapsed_s":max(0.0,bag_ns/1e9-start_s),
    "ros_time_sec":n//1000000000,"ros_time_nanosec":n%1000000000,
    "state":int(m.state),"state_name":names.get(int(m.state),"UNKNOWN"),
    "reason":m.reason,"message":m.reason,"terminal":bool(m.terminal),
    "terminal_reason":m.terminal_reason,"active_canonical_task_id":m.active_canonical_task_id,
    "active_goal_pose_valid":bool(m.active_goal_pose_valid),"active_goal_x":float(m.active_goal_x),
    "active_goal_y":float(m.active_goal_y),"local_nav_goal_active":bool(m.local_nav_goal_active),
    "remaining_frontier_count":int(m.remaining_frontier_count),
    "remaining_unreachable_count":int(m.remaining_unreachable_count),
    "actionable_reachable_count":int(m.actionable_reachable_count),
    "feasible_work_available":bool(m.feasible_work_available),
    "work_availability_reason":m.work_availability_reason}
   statuses.append((n,r));seq+=1;r["event_sequence"]=seq;events.append(r)
  elif topic==f"/{robot}/distributed_event":
   n=ts(m.header,bag_ns);e=elapsed(n)
   r={"event_type":m.event_type,"robot_id":m.source_robot_id or robot,
    "source":topic,"elapsed_s":e,"wall_elapsed_s":max(0.0,bag_ns/1e9-start_s),
    "ros_time_sec":n//1000000000,"ros_time_nanosec":n%1000000000,
    "canonical_task_id":m.canonical_task_id,"physical_task_signature":m.physical_task_signature,
    "previous_state":m.previous_state,"next_state":m.next_state,"reason":m.reason,
    "message":m.reason,"result":m.result,"path_length_m":float(m.path_length_m),
    "travelled_distance_m":float(m.travelled_distance_m),
    "navigation_duration_s":float(m.navigation_duration_s),
    "nav2_error_code":int(m.nav2_error_code),"nav2_error_message":m.nav2_error_message,
    "nav2_error_name":m.nav2_error_name,"recoveries":int(m.recoveries)}
   seq+=1;r["event_sequence"]=seq;events.append(r)
  elif topic==f"/{robot}/frontier_candidates":
   n=ts(m.header,bag_ns);e=elapsed(n);cs=[candidate(c) for c in m.candidates]
   r={"event_type":"CANDIDATE_BATCH_RECEIVED","robot_id":robot,"source":topic,
    "frame_id":m.header.frame_id,
    "elapsed_s":e,"wall_elapsed_s":max(0.0,bag_ns/1e9-start_s),
    "ros_time_sec":n//1000000000,"ros_time_nanosec":n%1000000000,
    "candidate_generation_id":int(m.candidate_generation_id),
    "candidate_count":len(cs),"candidates":cs,"map_revision":int(m.map_revision),
    "costmap_revision":int(m.costmap_revision)}
   seq+=1;r["event_sequence"]=seq;events.append(r);batches.append(r)
   task_rows=[{"local_frontier_id":c["frontier_id"],"physical_signature":c["physical_signature"],
       "centroid":c["centroid"],"bounds":c["bounds"],"approach":c["approach"]} for c in cs]
   seq+=1;events.append({"event_type":"DISTRIBUTED_TASK_SNAPSHOT","robot_id":robot,
       "source":topic,"elapsed_s":e,"event_sequence":seq,"tasks":task_rows})
   bid_rows=[{"canonical_task_id":c["frontier_id"],"path_samples":c["path_samples"]}
       for c in cs if len(c["path_samples"])>=2]
   if bid_rows:
    seq+=1;events.append({"event_type":"DISTRIBUTED_BID_ARRAY","robot_id":robot,
       "source":topic,"elapsed_s":e,"event_sequence":seq,"bids":bid_rows})
   diag=None
   for text in (m.diagnostic_regions_json,m.terminal_frontier_regions_json):
    try:
     d=json.loads(text) if text else {}
     if d.get("regions"):diag=d;break
    except (ValueError,TypeError):pass
   if diag:
    region={"schema":2,"capture_robot":robot,"capture_elapsed_s":e,
      "capture_stamp":[n//1000000000,n%1000000000],
      "resolution":float(diag.get("resolution",0.02)),
      "origin":diag.get("origin",[0,0,0]),"regions":diag["regions"]}
    # Append one timestamped frontier snapshot for each candidate batch.
    with (observer/"frontier_regions.jsonl").open("a",encoding="utf-8") as out:
     out.write(json.dumps(region,separators=(",",":"),allow_nan=False)+"\n")
  elif topic==f"/{robot}/active_follow_path":
   n=ts(m.header,bag_ns)
   if len(m.poses)>=2:
    active=[(t,r) for t,r in statuses if t<=n and r.get("active_canonical_task_id")]
    if active:
     task=active[-1][1]["active_canonical_task_id"]
     samples=[[float(p.pose.position.x),float(p.pose.position.y)] for p in m.poses]
     seq+=1;events.append({"event_type":"DISTRIBUTED_BID_ARRAY","robot_id":robot,
      "source":topic,"frame_id":m.header.frame_id,
      "elapsed_s":elapsed(n),"event_sequence":seq,
      "bids":[{"canonical_task_id":str(task),"path_samples":samples}]})

 # Some legacy solo-run bags omit /robot/odom while retaining its
 # odom->base_link transform in /tf. Derive pose and finite-difference
 # velocity only for that case, and record the source in the export manifest.
 if not odoms and len(base_tf_poses)>=2:
  base_tf_poses.sort(key=lambda x:x["n"])
  for previous,current in zip(base_tf_poses,base_tf_poses[1:]):
   delta=(current["n"]-previous["n"])/1e9
   if delta<=0.0 or delta>1.0:continue
   dx=current["x"]-previous["x"];dy=current["y"]-previous["y"]
   dyaw=math.atan2(math.sin(current["yaw"]-previous["yaw"]),
                   math.cos(current["yaw"]-previous["yaw"]))
   midyaw=previous["yaw"]+0.5*dyaw
   odoms.append({"n":current["n"],"bag":current["n"],"x":current["x"],"y":current["y"],
    "yaw":current["yaw"],"vx":(dx*math.cos(midyaw)+dy*math.sin(midyaw))/delta,
    "vy":(-dx*math.sin(midyaw)+dy*math.cos(midyaw))/delta,"wz":dyaw/delta,
    "frame":current["frame"],"child":current["child"]})
  if odoms:odom_source="tf_derived"
 if not maps:raise RuntimeError(f"rosbag has no messages on {robot}/map or {robot}/shared_map")
 if not odoms:raise RuntimeError(f"rosbag has no {robot}/odom messages or usable {robot}/odom->base_link TF")
 # Final map is the last decoded occupancy grid.
 if last_map:
  n,g,meta=last_map;meta=dict(meta);meta["snapshot_kind"]="final"
  np.savez_compressed(observer/"forensic/maps"/f"{robot}_map_final.npz",
      occupancy=g,metadata_json=np.asarray(json.dumps(meta,separators=(",",":"))))
 # All transform rows needed by the physical renderer and report.
 tf_fields=["target_frame","source_frame","available","query_ros_time_s",
  "query_wall_elapsed_s","translation_x","translation_y","translation_z",
  "rotation_x","rotation_y","rotation_z","rotation_w"]
 tf_out=[{"target_frame":x["target"],"source_frame":x["source"],"available":"True",
  "query_ros_time_s":f"{x['n']/1e9:.9f}","query_wall_elapsed_s":f"{elapsed(x['n']):.9f}",
  "translation_x":x["x"],"translation_y":x["y"],"translation_z":x["z"],
  "rotation_x":x["qx"],"rotation_y":x["qy"],"rotation_z":x["qz"],"rotation_w":x["qw"]}
  for x in sorted(tf_rows,key=lambda x:x["n"])]
 write_csv(observer/"forensic/transforms.csv",tf_fields,tf_out)
 # Reconstruct time series from odometry, carrying the latest command, status,
 # candidate count, and map coverage sample without inventing missing values.
 odoms.sort(key=lambda x:x["n"]);cmds.sort(key=lambda x:x["n"])
 statuses.sort(key=lambda x:x[0]);batches.sort(key=lambda x:float(x["elapsed_s"]))
 rows=[];distance=0.0;prev=None;ci=si=bi=mi=0
 curcmd=None;curstatus=None;curbatch=None;curmap=None
 for od in odoms:
  n=od["n"];e=elapsed(n)
  if prev:distance+=math.hypot(od["x"]-prev["x"],od["y"]-prev["y"])
  prev=od
  while ci<len(cmds) and cmds[ci]["n"]<=n:curcmd=cmds[ci];ci+=1
  while si<len(statuses) and statuses[si][0]<=n:curstatus=statuses[si][1];si+=1
  while bi<len(batches) and float(batches[bi]["elapsed_s"])<=e:curbatch=batches[bi];bi+=1
  while mi<len(map_receipts) and float(map_receipts[mi]["header_stamp_s"])<=n/1e9:curmap=map_receipts[mi];mi+=1
  active=bool(curstatus and (curstatus.get("state")==3 or curstatus.get("local_nav_goal_active")))
  cmd_age=(n-curcmd["n"])/1e9 if curcmd else ""
  r={"run_id":run_id,"wall_time_utc":dt.datetime.fromtimestamp(n/1e9,dt.timezone.utc).isoformat().replace("+00:00","Z"),
   "ros_time_sec":n//1000000000,"ros_time_nanosec":n%1000000000,"elapsed_s":f"{e:.9f}",
   "wall_elapsed_s":f"{max(0.0,od['bag']/1e9-start_s):.9f}",
   "event_sequence":len(rows)+1,"robot_id":robot,"pose_x":od["x"],"pose_y":od["y"],
   "pose_yaw":od["yaw"],"linear_speed_mps":math.hypot(od["vx"],od["vy"]),
   "angular_speed_radps":od["wz"],"twist_linear_x":od["vx"],"twist_linear_y":od["vy"],
   "twist_angular_z":od["wz"],"commanded_linear_mps":curcmd["vx"] if curcmd else "",
   "commanded_angular_radps":curcmd["wz"] if curcmd else "","cmd_vel_received":bool(curcmd),
   "cmd_vel_age_s":cmd_age,"cmd_vel_source":"rosbag /cmd_vel" if curcmd else "",
   "distance_travelled_m":distance,"claim_state":curstatus.get("state_name","") if curstatus else "",
   "claim_id":curstatus.get("active_canonical_task_id","") if curstatus else "",
   "frontier_id":curstatus.get("active_canonical_task_id","") if curstatus else "",
   "goal_x":curstatus.get("active_goal_x","") if curstatus and curstatus.get("active_goal_pose_valid") else "",
   "goal_y":curstatus.get("active_goal_y","") if curstatus and curstatus.get("active_goal_pose_valid") else "",
   "goal_yaw":"","navigation_active":active,"distance_remaining_m":"",
   "recoveries":"","candidate_count":len(curbatch.get("candidates",[])) if curbatch else "",
   "local_known_cells":curmap.get("known_cells","") if curmap else "",
   "shared_known_cells":"","local_costmap_obstacles":"",
   "global_costmap_known":curmap.get("known_cells","") if curmap else "",
   "global_costmap_obstacles":curmap.get("occupied_cells","") if curmap else "",
   "odom_age_s":0.0,"scan_age_s":"","map_age_s":(n/1e9-curmap["header_stamp_s"]) if curmap else "",
   "shared_map_age_s":"","claim_age_s":"","feedback_age_s":""}
  rows.append(r)
 time_fields=["run_id","wall_time_utc","ros_time_sec","ros_time_nanosec","elapsed_s","wall_elapsed_s",
  "event_sequence","robot_id","pose_x","pose_y","pose_yaw","linear_speed_mps","angular_speed_radps",
  "twist_linear_x","twist_linear_y","twist_angular_z","commanded_linear_mps","commanded_angular_radps",
  "cmd_vel_received","cmd_vel_age_s","cmd_vel_source","distance_travelled_m","claim_state","claim_id",
  "frontier_id","goal_x","goal_y","goal_yaw","navigation_active","distance_remaining_m","recoveries",
  "candidate_count","local_known_cells","shared_known_cells","local_costmap_obstacles",
  "global_costmap_known","global_costmap_obstacles","odom_age_s","scan_age_s","map_age_s",
  "shared_map_age_s","claim_age_s","feedback_age_s"]
 write_csv(observer/f"{robot}_timeseries.csv",time_fields,rows)
 odom_fields=["elapsed_s","header_stamp","pose_x","pose_y","pose_yaw","twist_linear_x","twist_linear_y","twist_angular_z"]
 write_csv(observer/"forensic"/f"{robot}_odom.csv",odom_fields,
  [{"elapsed_s":f"{elapsed(x['n']):.9f}","header_stamp":f"{x['n']/1e9:.9f}",
    "pose_x":x["x"],"pose_y":x["y"],"pose_yaw":x["yaw"],
    "twist_linear_x":x["vx"],"twist_linear_y":x["vy"],"twist_angular_z":x["wz"]} for x in odoms])
 events.sort(key=lambda x:(float(x.get("elapsed_s",0)),int(x.get("event_sequence",0))))
 write_jsonl(observer/"events.jsonl",events)
 write_jsonl(observer/"map_receipts.jsonl",map_receipts)
 last_status=statuses[-1][1] if statuses else {}
 terminal=None;mission="UNRESOLVED"
 if last_status.get("terminal") or last_status.get("state")==5:
  mission="COMPLETE";terminal=float(last_status["elapsed_s"])
 elif last_status.get("state")==6 or "mission incomplete" in str(last_status.get("reason","")).lower():
  mission="INCOMPLETE";terminal=float(last_status["elapsed_s"])
 end=max([0.0]+[float(x["elapsed_s"]) for x in rows]+[float(x.get("elapsed_s",0)) for x in events])
 manifest={"run_id":run_id,"hostname":robot,"utc_start_time":dt.datetime.fromtimestamp(start_s,dt.timezone.utc).isoformat().replace("+00:00","Z"),
  "elapsed_duration_s":end,"experiment_condition":"physical_solo_v2","world_profile":"physical_robot_solo",
  "launch_file":f"{robot}_custom_frontier_solo_v2_launch.py","clean_shutdown":True,
  "source_artifact":str(artifact),"data_source":"rosbag2_conversion",
  "odometry_source":odom_source}
 (observer/"run_manifest.json").write_text(json.dumps(manifest,indent=2))
 (observer/"summary.json").write_text(json.dumps({"run":{"run_id":run_id,"end_s":end},
  "coordination":{},"conversion":{"source":"rosbag2","observer_reconstructed":True}},indent=2))
 (observer/"mission_result.json").write_text(json.dumps({"mission_status":mission,
  "terminal_reason":last_status.get("terminal_reason") or last_status.get("reason") or "no terminal status recorded",
  "terminal_time_s":terminal,"simulated_duration_s":end},indent=2))
 (observer/"artifact_finalization.json").write_text(json.dumps({"complete":True,"status":"COMPLETE",
  "source_artifacts_finalized":True,"observer_data_reconstructed_from_rosbag":True},indent=2))
 write_csv(observer/"topic_health.csv",["topic","message_count"],[{"topic":k,"message_count":v} for k,v in sorted(counts.items())])
 outroot=observer.parent.parent
 (outroot/"fast_trial_summary.json").write_text(json.dumps({"run_id":run_id,
  "simulation_start_time_s":0.0,"simulation_end_time_s":end,"simulation_horizon_s":end,
  "world_profile":"physical_robot_solo","termination_reason":mission},indent=2))
 try:
  (outroot/"runtime_diagnostics.jsonl").write_bytes(diag_path.read_bytes())
  (outroot/"configs").mkdir(parents=True,exist_ok=True)
  (outroot/"configs/provenance.txt").write_text((artifact/"configs/provenance.txt").read_text(errors="replace"))
  front=observer.parent/"frontend";front.mkdir(parents=True,exist_ok=True)
  for p in (artifact/"unknown_pose_diagnostics").glob("*.json"):
   (front/p.name).write_bytes(p.read_bytes())
  relative_pose=artifact/"initial_relative_pose.json"
  if relative_pose.is_file():
   (front/f"{robot}_initial_relative_pose.json").write_bytes(relative_pose.read_bytes())
 except OSError:pass
 with tarfile.open(fileobj=sys.stdout.buffer,mode="w|gz",compresslevel=1) as tf:
  tf.add(observer.parent,arcname="observer")
  for name in ("fast_trial_summary.json","runtime_diagnostics.jsonl","configs"):
   p=outroot/name
   if p.exists():tf.add(p,arcname=name)
 print(json.dumps({"robot":robot,"run_id":run_id,"maps":len(maps),"odometry":len(odoms),
  "tf":len(tf_rows),"events":len(events),"batches":len(batches),"mission":mission,
  "odometry_source":odom_source}),file=sys.stderr)
main()
'''

def export_remote_rosbag(robot: str, run_id: str, artifact_path: str,
                        start_s: float, campaign: Path, ssh_options=None,
                        setup_bash: str = "", timeout: int = 1800):
    """Decode the finalized bag on the Pi and stream only the compact export."""
    ssh_options=list(ssh_options or SSH_OPTIONS)
    if not setup_bash:
        raise RuntimeError("remote ROS interface setup path is missing from artifact provenance")
    config={"robot":robot,"run_id":run_id,"artifact_path":artifact_path,
        "start_s":float(start_s)}
    script=REMOTE_SCRIPT.replace("__CONFIG__",json.dumps(config))
    shell_script=("source /opt/ros/jazzy/setup.bash && "
        f"source {shlex.quote(setup_bash)} && exec python3 -")
    remote_command=f"bash -lc {shlex.quote(shell_script)}"
    command=["ssh",*ssh_options,robot,remote_command]
    try:
        result=subprocess.run(command,input=script.encode("utf-8"),
            capture_output=True,timeout=timeout,check=False)
    except (OSError,subprocess.TimeoutExpired) as exc:
        raise RuntimeError(f"remote rosbag conversion failed: {exc}") from exc
    if result.returncode:
        raise RuntimeError("remote rosbag conversion failed: "+
            result.stderr.decode("utf-8","replace")[-4000:])
    if not result.stdout:
        raise RuntimeError("remote rosbag conversion returned an empty export")
    campaign.mkdir(parents=True,exist_ok=True)
    try:
        with tarfile.open(fileobj=io.BytesIO(result.stdout),mode="r:gz") as archive:
            for member in archive.getmembers():
                parts=Path(member.name).parts
                if Path(member.name).is_absolute() or ".." in parts:
                    raise RuntimeError("unsafe path in rosbag conversion export")
                dest=campaign.joinpath(*parts)
                if member.isdir():
                    dest.mkdir(parents=True,exist_ok=True)
                elif member.isfile():
                    dest.parent.mkdir(parents=True,exist_ok=True)
                    src=archive.extractfile(member)
                    if src is not None:
                        with src,dest.open("wb") as out:out.write(src.read())
    except tarfile.TarError as exc:
        raise RuntimeError(f"invalid remote rosbag export: {exc}") from exc
    observer=campaign/"observer"/run_id
    if not (observer/f"{robot}_timeseries.csv").is_file():
        raise RuntimeError("remote rosbag conversion omitted renderer time-series")
    return {"robot":robot,"campaign":campaign,"observer":observer,"run_id":run_id,
        "manifest":json.loads((observer/"run_manifest.json").read_text(encoding="utf-8")),
        "record":{"artifact_path":artifact_path},"source_mode":"remote_rosbag_converted"}
