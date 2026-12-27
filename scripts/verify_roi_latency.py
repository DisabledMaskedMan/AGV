#!/usr/bin/python3
"""Replay identical isolated direct-pose streams against old/new detector binaries."""
import argparse,json,math,os,statistics,subprocess,tempfile,time,threading
from pathlib import Path

def stats(xs):
    xs=sorted(xs)
    return dict(count=len(xs),median=statistics.median(xs),p95=xs[min(len(xs)-1,math.ceil(.95*len(xs))-1)],maximum=max(xs)) if xs else dict(count=0)

def replay(binary,domain,directory):
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
    from mid360_obstacle_avoidance.msg import LoadingRoiContext,VehiclePoseInput,DynamicRoiState,SecondBoxDetectionState
    from mid360_obstacle_avoidance.srv import SetDynamicRoiMode
    from livox_ros_driver2.msg import CustomMsg,CustomPoint
    context=Context();rclpy.init(context=context,domain_id=domain);node=rclpy.create_node('roi_latency_replay',context=context);ex=SingleThreadedExecutor(context=context);ex.add_node(node)
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL);prefix='/mid360_obstacle_avoidance/';seen=[];applied=[];sent={};pose_delays=[];cloud_sent={};cloud_delays=[];results=[]
    def dynamic(m):
        at=time.monotonic();seen.append(m)
        key=round(m.effective_max_x,9)
        if m.mode=='dynamic' and key in sent:
            pose_delays.append((at-sent.pop(key))*1000)
    def detection(m):
        applied.append(m);key=(m.header.stamp.sec,m.header.stamp.nanosec)
        if key in cloud_sent:
            results.append(m.max_x);cloud_delays.append((time.monotonic()-cloud_sent.pop(key))*1000)
    node.create_subscription(DynamicRoiState,prefix+'dynamic_roi_state',dynamic,qos);node.create_subscription(SecondBoxDetectionState,prefix+'second_box_detection_state',detection,qos)
    cp=node.create_publisher(LoadingRoiContext,prefix+'loading_context',1);pp=node.create_publisher(VehiclePoseInput,prefix+'vehicle_pose',1);cloud=node.create_publisher(CustomMsg,'/roi_latency/cloud',qos_profile_sensor_data);mode=node.create_client(SetDynamicRoiMode,prefix+'set_dynamic_roi_mode')
    log=(directory/f'node-{domain}.log').open('w');proc=subprocess.Popen([str(binary),'--ros-args','-r','__node:=mid360_obstacle_avoidance','-p','input_topic:=/roi_latency/cloud','-p','detection_enabled_on_start:=true','-p','enable_roi_editor:=false','-p','enable_web_editor:=false','-p','dynamic_roi_geometry_verified:=true','-p','dynamic_roi_pose_semantics_verified:=true','-p','roi_max_x:=2.205'],env=dict(os.environ,ROS_DOMAIN_ID=str(domain)),stdout=log,stderr=subprocess.STDOUT)
    running=threading.Event();running.set()
    def execute():
        while running.is_set():ex.spin_once(timeout_sec=.01)
    thread=threading.Thread(target=execute,daemon=True);thread.start()
    def spin(seconds):time.sleep(seconds)
    def wait(predicate):
        until=time.monotonic()+8
        while time.monotonic()<until:
            time.sleep(.001)
            if predicate():return
            if proc.poll() is not None:raise RuntimeError((directory/f'node-{domain}.log').read_text())
        raise RuntimeError('Isolated replay timed out')
    ctx=LoadingRoiContext(session_id='latency-replay',target_version=1,box_index=2,direct_pose=True,phase='loading',valid=True,map_id='map',reference_point='controller_table_0x100',point18=[0.,0.,0.],point20=[1.,0.,0.]);ctx.header.frame_id='controller_map'
    pose=VehiclePoseInput(source_id='replay',map_id='map',reference_point=ctx.reference_point,x=.8,y=0.,yaw=0.,valid=True,localization_state=6);pose.header.frame_id='controller_map'
    try:
        wait(lambda:seen and mode.service_is_ready() and cp.get_subscription_count() and pp.get_subscription_count() and cloud.get_subscription_count())
        for _ in range(4):ctx.sequence+=1;cp.publish(ctx);pose.sequence+=1;pp.publish(pose);spin(.05)
        f=mode.call_async(SetDynamicRoiMode.Request(enabled=True,expected_revision=seen[-1].config_revision));wait(f.done);assert f.result().success
        warm=CustomMsg();warm.header.frame_id='livox_frame';warm.header.stamp=node.get_clock().now().to_msg();warm.points=[CustomPoint(x=4.,y=.1,z=.1)];warm.point_num=1;cloud.publish(warm);spin(.1)
        workload=CustomMsg();workload.header.frame_id='livox_frame'
        workload.points=[CustomPoint(x=4.+j*.00001,y=.1,z=.1) for j in range(6000)];workload.point_num=len(workload.points)
        for rate in (24,50):
            rate_pose_start=len(pose_delays);rate_cloud_start=len(cloud_delays)
            for i in range(rate*2):
                ctx.sequence+=1;cp.publish(ctx)
                x=.82+(.1*i/(rate*2));expected=1.52+1.-x
                pose.x=x;pose.sequence+=1;sent[round(expected,9)]=time.monotonic();pp.publish(pose)
                wait(lambda:round(expected,9) not in sent)
                spin(1/rate)
                msg=workload;msg.header.stamp=node.get_clock().now().to_msg();msg.timebase=msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
                key=(msg.header.stamp.sec,msg.header.stamp.nanosec);cloud_sent[key]=time.monotonic();cloud.publish(msg)
                wait(lambda:key not in cloud_sent)
                assert abs(results[-1]-expected)<1e-8,(results[-1],expected)
            print(json.dumps(dict(binary=str(binary),rate=rate,pose_ms=stats(pose_delays[rate_pose_start:]),cloud_ms=stats(cloud_delays[rate_cloud_start:]))),flush=True)
        return dict(pose_ms=stats(pose_delays),cloud_ms=stats(cloud_delays),results=results)
    finally:
        proc.terminate()
        try:proc.wait(timeout=5)
        except subprocess.TimeoutExpired:proc.kill();proc.wait()
        log.close();running.clear();thread.join(timeout=2);ex.shutdown();node.destroy_node();context.shutdown()

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--before',type=Path,required=True);p.add_argument('--after',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--runs',type=int,default=2);a=p.parse_args();reports=[]
    with tempfile.TemporaryDirectory(prefix='roi-latency-') as d:
        for i,binary in enumerate((a.before,a.after)*a.runs):reports.append(replay(binary,204+i,Path(d)))
    assert all(r['results']==reports[0]['results'] for r in reports)
    a.output.write_text(json.dumps(dict(identical_results=True,runs=reports),indent=2)+'\n')
if __name__=='__main__':main()
