#!/usr/bin/env python3
"""Scan ID3 while ID4=785, ID5=620; audit local D435i; return home."""
import argparse, base64, json, os, subprocess, sys, time
from pathlib import Path
D=Path(__file__).resolve().parent
sys.path.insert(0,str(D))
from command_config import ARM_SSH_PASSWORD, ROBOT_SSH_TARGET
HOME={6:500,5:600,4:825,3:110,2:500,1:300}
BASE={6:500,5:620,4:785,3:110,2:500,1:300}

def remote_code(target, expected):
    return f'''import time
import rclpy
from servo_controller_msgs.msg import ServoPosition,ServosPosition,ServoStateList
rclpy.init(); n=rclpy.create_node("d435i_combo_view_scan"); pub=n.create_publisher(ServosPosition,"/servo_controller",1); st={{}}
def cb(m):
 for s in m.servo_state: st[int(s.id)]=int(s.position)
n.create_subscription(ServoStateList,"/controller_manager/servo_states",cb,10)
try:
 for _ in range(50): rclpy.spin_once(n,timeout_sec=.2)
 actual={{i:st.get(i) for i in range(1,7)}}; expected={expected!r}; print("before",actual,flush=True)
 for sid,v in expected.items():
  if actual.get(sid) is None or abs(actual[sid]-v)>8: raise RuntimeError(f"state mismatch {{actual}} expected {{expected}}")
 while pub.get_subscription_count()<1: rclpy.spin_once(n,timeout_sec=.2)
 msg=ServosPosition(); msg.duration=6.; msg.position_unit="pulse"; target={target!r}
 for sid in (6,5,4,3,2):
  x=ServoPosition(); x.id=sid; x.position=float(target[sid]); msg.position.append(x)
 pub.publish(msg); print("sent",target,flush=True); time.sleep(7)
 for _ in range(30): rclpy.spin_once(n,timeout_sec=.2)
 after={{i:st.get(i) for i in range(1,7)}}; print("after",after,flush=True)
 for sid,v in target.items():
  if after.get(sid) is None or abs(after[sid]-v)>8: raise RuntimeError(f"feedback mismatch {{after}} target={{target}}")
finally:
 n.destroy_node(); rclpy.shutdown()
'''

def move(target, expected):
    payload=base64.b64encode(remote_code(target,expected).encode()).decode()
    remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "+repr(
      "export ROS_DOMAIN_ID=100; source /opt/ros/humble/setup.zsh; source /home/ubuntu/ros2_ws/install/setup.zsh; "+
      f"printf %s {payload} | base64 -d > /tmp/d435i_combo_view_scan.py; python3 /tmp/d435i_combo_view_scan.py"))
    env=dict(os.environ,SSHPASS=ARM_SSH_PASSWORD)
    r=subprocess.run(["sshpass","-e","ssh","-T","-o","StrictHostKeyChecking=no","-o","ConnectTimeout=10",ROBOT_SSH_TARGET,remote],env=env,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=50)
    print(r.stdout,end="")
    if r.returncode: raise RuntimeError(f"move failed rc={r.returncode}")

def audit(id3,out,roi):
    cmd=[sys.executable,str(D/"d435i_depth_audit.py"),"--frames","8","--timeout","40","--output-dir",str(out),"--support-roi",*(str(x) for x in roi)]
    r=subprocess.run(cmd,stdout=subprocess.DEVNULL,timeout=75)
    if r.returncode: raise RuntimeError(f"audit failed ID3={id3}")
    q=json.loads((out/"report.json").read_text());s=q["samples"]
    summary={"id3":id3,"frames":len(s),"errors":q["errors"],"bbox_first":s[0]["red_bbox_xyxy_px"],"red_valid_min":min(x["depth_valid_red_fraction"] for x in s),"red_valid_median":sorted(x["depth_valid_red_fraction"] for x in s)[len(s)//2],"above5_min":min(x["red_points_above_support_5mm"] for x in s),"above5_max":max(x["red_points_above_support_5mm"] for x in s),"support_rms_median":sorted(x["support_plane_rms_mm"] for x in s)[len(s)//2],"sync":all(x["header_stamps_equal"] for x in s)}
    (out/"scan_summary.json").write_text(json.dumps(summary,indent=2)+"\n"); print(json.dumps(summary,indent=2)); return summary

def main():
    ap=argparse.ArgumentParser(); ap.add_argument("--id3",nargs="+",type=int,default=[90,100,120]); ap.add_argument("--support-roi",nargs=4,type=int,default=[100,300,350,430]); ap.add_argument("--output-root",type=Path,required=True); a=ap.parse_args(); a.output_root.mkdir(parents=True,exist_ok=True); results=[]; current=BASE.copy()
    try:
        print("=== home -> BASE ID4=785 ID5=620 ===",flush=True); move(BASE,HOME)
        for v in a.id3:
            target=BASE.copy(); target[3]=v
            print(f"=== ID3={v} ===",flush=True); move(target,current); current=target
            results.append(audit(v,a.output_root/f"id3_{v}",a.support_roi))
    finally:
        print("=== return home ===",flush=True)
        try: move(HOME,current)
        except Exception as exc: print(f"home return failed: {exc}",file=sys.stderr)
    (a.output_root/"scan_summary.json").write_text(json.dumps(results,indent=2)+"\n")
if __name__=="__main__": main()
