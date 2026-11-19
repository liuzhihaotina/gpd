#!/usr/bin/env python3
"""Supervised ID5 camera-view scan with ID4 fixed at 785."""
import argparse,base64,json,os,subprocess,sys,time
from pathlib import Path
D=Path(__file__).resolve().parent;sys.path.insert(0,str(D))
from command_config import ARM_SSH_PASSWORD,ROBOT_SSH_TARGET
HOME={6:500,5:600,4:825,3:110,2:500,1:300}
BASE={6:500,5:600,4:785,3:110,2:500,1:300}

def script(target,expected):
 return f'''import time
import rclpy
from servo_controller_msgs.msg import ServoPosition,ServosPosition,ServoStateList
rclpy.init();n=rclpy.create_node("d435i_id5_view_scan");pub=n.create_publisher(ServosPosition,"/servo_controller",1);st={{}}
def cb(m):
 for s in m.servo_state:st[int(s.id)]=int(s.position)
n.create_subscription(ServoStateList,"/controller_manager/servo_states",cb,10)
try:
 for _ in range(50):rclpy.spin_once(n,timeout_sec=.2)
 actual={{i:st.get(i) for i in range(1,7)}};print("before",actual,flush=True);expected={expected!r}
 for sid,v in expected.items():
  if actual.get(sid) is None or abs(actual[sid]-v)>8:raise RuntimeError(f"unexpected state {{actual}} expected {{expected}}")
 while pub.get_subscription_count()<1:rclpy.spin_once(n,timeout_sec=.2)
 msg=ServosPosition();msg.duration=5.;msg.position_unit="pulse";target={target}
 for sid in (6,5,4,3,2):
  x=ServoPosition();x.id=sid;x.position=float(target[sid]);msg.position.append(x)
 pub.publish(msg);print("sent",target,flush=True);time.sleep(6)
 for _ in range(30):rclpy.spin_once(n,timeout_sec=.2)
 after={{i:st.get(i) for i in range(1,7)}};print("after",after,flush=True)
 if after.get(5) is None or abs(after[5]-{target[5]})>8:raise RuntimeError(f"ID5 feedback mismatch {{after}}")
finally:n.destroy_node();rclpy.shutdown()
'''

def move(v,prev,expected_state=BASE):
 target=dict(BASE);target[5]=v;expected=dict(expected_state);expected[5]=prev
 p=base64.b64encode(script(target,expected).encode()).decode();remote=("docker exec -i -u ubuntu -w /home/ubuntu ArmPiUltra /bin/zsh -lc "+repr("export ROS_DOMAIN_ID=100;source /opt/ros/humble/setup.zsh;source /home/ubuntu/ros2_ws/install/setup.zsh;"+f"printf %s {p}|base64 -d >/tmp/d435i_id5_view_scan.py;python3 /tmp/d435i_id5_view_scan.py"));env=dict(os.environ,SSHPASS=ARM_SSH_PASSWORD);r=subprocess.run(["sshpass","-e","ssh","-T","-o","StrictHostKeyChecking=no","-o","ConnectTimeout=10",ROBOT_SSH_TARGET,remote],env=env,text=True,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,timeout=45);print(r.stdout,end="");
 if r.returncode:raise RuntimeError(f"ID5={v} failed")

def audit(v,out,roi):
 cmd=[sys.executable,str(D/"d435i_depth_audit.py"),"--frames","8","--timeout","40","--output-dir",str(out),"--support-roi",*(str(x) for x in roi)];r=subprocess.run(cmd,timeout=75)
 if r.returncode:raise RuntimeError(f"audit failed ID5={v}")
 q=json.loads((out/"report.json").read_text());s=q["samples"];summary={"id5":v,"frames":len(s),"errors":q["errors"],"red_valid_fraction_min":min(x["depth_valid_red_fraction"] for x in s),"red_valid_fraction_median":sorted(x["depth_valid_red_fraction"] for x in s)[len(s)//2],"red_points_above_support_5mm_min":min(x["red_points_above_support_5mm"] for x in s),"red_points_above_support_5mm_max":max(x["red_points_above_support_5mm"] for x in s),"bbox_first":s[0]["red_bbox_xyxy_px"],"support_plane_rms_mm_median":sorted(x["support_plane_rms_mm"] for x in s)[len(s)//2],"header_stamps_all_equal":all(x["header_stamps_equal"] for x in s)};(out/"scan_summary.json").write_text(json.dumps(summary,indent=2)+"\n");print(json.dumps(summary,indent=2));return summary

def main():
 ap=argparse.ArgumentParser();ap.add_argument("--id5",nargs="+",type=int,default=[580,620]);ap.add_argument("--support-roi",nargs=4,type=int,default=[100,300,350,430]);ap.add_argument("--output-root",type=Path,required=True);a=ap.parse_args();a.output_root.mkdir(parents=True,exist_ok=True);outcomes=[];prev=600
 try:
  print("=== move home -> base ID4=785 ===",flush=True)
  move(600,600,HOME)
  prev=600
  for v in a.id5:print(f"=== ID5={v}: move ===",flush=True);move(v,prev);out=a.output_root/f"id5_{v}";print(f"=== ID5={v}: audit ===",flush=True);outcomes.append(audit(v,out,a.support_roi));prev=v
 finally:
  print("=== return home ===",flush=True)
  # Return through BASE target, then home is sent by dedicated recovery script.
  move(600,prev,BASE)
  subprocess.run([sys.executable,str(D/"return_home_force_checked.py")],check=True)
 (a.output_root/"scan_summary.json").write_text(json.dumps(outcomes,indent=2)+"\n")
if __name__=="__main__":main()
