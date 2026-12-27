#!/usr/bin/python3
"""Read-only fixed-executor audit; never sends vehicle or detector commands."""
import argparse,json,math,statistics,struct,time
from collections import Counter
from pathlib import Path
from check_mid360_input_health import receive_sockets

def distribution(values):
    data=sorted(values)
    if not data:return dict(count=0)
    return dict(count=len(data),median=statistics.median(data),p95=data[min(len(data)-1,math.ceil(.95*len(data))-1)],maximum=data[-1])

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--seconds',type=float,default=60);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if not 1<=a.seconds<=3600:p.error('seconds must be 1..3600')
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
    from livox_ros_driver2.msg import CustomMsg
    from sensor_msgs.msg import PointCloud2
    from std_msgs.msg import String
    from mid360_obstacle_avoidance.msg import VehiclePoseInput,DynamicRoiState,SecondBoxDetectionState
    rclpy.init();n=rclpy.create_node('dynamic_pipeline_readonly_audit');ex=SingleThreadedExecutor();ex.add_node(n)
    live=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT);latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    rows={k:[] for k in ('raw143','raw110','visual')};stamps={k:{} for k in rows};poses=[];dynamic=[];applied=[];events=[];errors=[]
    def raw(data,name):
        at=time.monotonic()
        try:
            sec,ns=struct.unpack_from('<iI' if data[1]==1 else '>iI',data,4);key=(sec,ns)
            rows[name].append(at);stamps[name][key]=at
        except (IndexError,struct.error) as e:errors.append(str(e))
    for name,topic,typ in [('raw143','/livox/lidar',CustomMsg),('raw110','/livox/lidar_192_168_1_110',CustomMsg),('visual','/mid360_obstacle_avoidance/pointcloud',PointCloud2)]:
        n.create_subscription(typ,topic,lambda data,k=name:raw(data,k),live,raw=True)
    def pose(m):poses.append(dict(at=time.monotonic(),valid=m.valid,reason=m.reason,sequence=m.sequence,source=m.source_id,acquisition=m.acquisition_seconds))
    def state(m):dynamic.append(dict(at=time.monotonic(),session=m.session_id,sequence=m.effective_sequence,x=m.effective_max_x,hold=m.holding_pose,pose_age=m.pose_age))
    def detection(m):applied.append(dict(at=time.monotonic(),stamp=(m.header.stamp.sec,m.header.stamp.nanosec)))
    def event(m):
        try:events.append(json.loads(m.data))
        except ValueError as e:errors.append(str(e))
    prefix='/mid360_obstacle_avoidance/'
    n.create_subscription(VehiclePoseInput,prefix+'vehicle_pose',pose,live)
    n.create_subscription(DynamicRoiState,prefix+'dynamic_roi_state',state,latched)
    n.create_subscription(SecondBoxDetectionState,prefix+'second_box_detection_state',detection,latched)
    for topic in ('/mid360_dynamic_input/timing',prefix+'timing','/mid360_web_editor/timing'):
        n.create_subscription(String,topic,event,live)
    before=receive_sockets();start=time.monotonic();next_progress=start+30
    try:
        while time.monotonic()-start<a.seconds:
            ex.spin_once(timeout_sec=.05)
            if time.monotonic()>=next_progress:
                print(json.dumps(dict(elapsed_s=round(time.monotonic()-start,1),raw_frames=len(rows['raw143']),pose_messages=len(poses))),flush=True)
                next_progress+=30
        after=receive_sockets()
    finally:ex.shutdown();n.destroy_node();rclpy.shutdown()
    old={v['inode']:v for v in before};report=dict(seconds=time.monotonic()-start,clock='monotonic, milliseconds for distributions',errors=errors,streams={},socket_drop_deltas=[dict(v,delta=v['drops']-old[v['inode']]['drops']) for v in after if v['inode'] in old])
    for name,ats in rows.items():
        gaps=[(b-a)*1000 for a,b in zip(ats,ats[1:])];report['streams'][name]=dict(frames=len(ats),gap_ms=distribution(gaps),over_200ms=sum(v>200 for v in gaps),gap_events=[dict(at=b,elapsed_s=b-start,gap_ms=(b-a)*1000) for a,b in zip(ats,ats[1:]) if b-a>.2])
    raw143=stamps['raw143'];report['raw_to_visual_ms']=distribution([(at-raw143[key])*1000 for key,at in stamps['visual'].items() if key in raw143])
    unique={}
    for v in applied:unique.setdefault(v['stamp'],v['at'])
    report['raw_to_detection_snapshot_ms']=distribution([(at-raw143[key])*1000 for key,at in unique.items() if key in raw143])
    report['pose']=dict(messages=len(poses),valid=sum(v['valid'] for v in poses),invalid_reasons=dict(Counter(v['reason'] for v in poses if not v['valid'])),gap_ms=distribution([(b['at']-a['at'])*1000 for a,b in zip(poses,poses[1:])]),acquisition_ms=distribution([v['acquisition']*1000 for v in poses if v['valid']]))
    report['dynamic']=dict(messages=len(dynamic),changed=sum(a['sequence']!=b['sequence'] for a,b in zip(dynamic,dynamic[1:])),holding=sum(v['hold'] for v in dynamic));report['stages']={}
    for stage in sorted({e.get('stage','unknown') for e in events}):
        es=[v for v in events if v.get('stage')==stage];report['stages'][stage]=dict(events=len(es),duration_ms=distribution([(v['at']-v['started'])*1000 for v in es if 'at' in v and 'started' in v]),received_to_stage_ms=distribution([(v['at']-v['received'])*1000 for v in es if 'at' in v and 'received' in v]))
    published={v['sequence']:v['published'] for v in events if v.get('stage')=='pose_input'}
    report['pose_publish_to_apply_ms']=distribution([(v['at']-published[v['sequence']])*1000 for v in events if v.get('stage')=='pose_applied' and v['sequence'] in published])
    report['pose_gap_events']=[dict(at=b['at'],elapsed_s=b['at']-start,gap_ms=(b['at']-a['at'])*1000,reason=b['reason'],valid=b['valid']) for a,b in zip(poses,poses[1:]) if b['at']-a['at']>.2]
    a.output.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n');print(json.dumps(report,ensure_ascii=False),flush=True)
if __name__=='__main__':main()
