#!/bin/bash
set -euo pipefail
for unit in xdzs-debug-console xdzs-mqtt-agent; do
    systemctl is-active --quiet "$unit"
    test "$(systemctl show "$unit" -p Restart --value)" = always
done
docker exec -i -e "SWITCH_MODE=${1:---check}" -w /home/ws/services/mqtt_agent/src robot_ros_humble bash -c 'source /home/ws/scripts/overlay.bash && ROS_DOMAIN_ID=20 python3 -B -' <<'PY'
import os,signal,time,json,pathlib,rclpy
from plan_snapshot import is_active,load_plan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from action_msgs.msg import GoalStatusArray
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
rclpy.init()
n=rclpy.create_node('check_idle_before_agent_restart')
samples=[]
def check(t):
 if not all(abs(i)<0.001 for v in (t.linear,t.angular) for i in (v.x,v.y,v.z)):raise RuntimeError('motion')
def odom(m):
 check(m.twist.twist)
 samples.append(time.monotonic())
def status(m):
 if any(s.status in (1,2,3) for s in m.status_list):raise RuntimeError('active goal')
n.create_subscription(Odometry,'/odom',odom,qos_profile_sensor_data)
for t in ['/cmd_vel','/cmd_vel_nav']:n.create_subscription(Twist,t,check,qos_profile_sensor_data)
for name in 'navigate_to_pose navigate_through_poses follow_waypoints follow_path spin backup drive_on_heading'.split():
 n.create_subscription(GoalStatusArray,'/'+name+'/_action/status',status,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
end=time.monotonic()+8
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
assert len(samples)>10 and samples[-1]-samples[0]>3 and time.monotonic()-samples[-1]<0.6
assert not is_active(load_plan())
m=json.load(open('/tmp/xdzs_onboard_state.json'))['mission']
assert m['busy']==False and m['phase']=='idle'
targets=[]
for entry in ['debug_console/server.py','mqtt_agent/agent.py']:
 old=('/home/ws/'+entry).encode()
 new=('/home/ws/services/'+entry).encode()
 matches=[]
 for p in pathlib.Path('/proc').glob('[0-9]*/cmdline'):
  try:argv=p.read_bytes().split(b'\0')
  except FileNotFoundError:continue
  if old in argv or new in argv:matches.append((p,old in argv))
 assert len(matches)==1,entry
 p,legacy=matches[0]
 if legacy or os.environ["SWITCH_MODE"]=="--refresh":targets.append((p,old if legacy else new))
print('Stationary samples:',len(samples),'processes to refresh:',len(targets))
if os.environ["SWITCH_MODE"] in ("--apply","--refresh"):
 for p,old in targets:
  if old in p.read_bytes().split(b'\0'):
   os.kill(int(p.parent.name),signal.SIGTERM)
PY
