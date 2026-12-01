"""Read-only floor-plane estimate. Never changes TF/config or publishes motion."""
import json,time
import numpy as np
from .depth_filter import xyz_samples,image_xyz_samples


def fit_floor(points,height_hint=.15):
    p=np.asarray(points,dtype=float).reshape((-1,3))
    p=p[np.isfinite(p).all(axis=1)&(p[:,2]>.25)&(np.linalg.norm(p,axis=1)<2.5)]
    if len(p)<100:raise ValueError("有效点太少")
    if len(p)>6000:p=p[::int(np.ceil(len(p)/6000))]
    rng=np.random.default_rng(7);best=None;best_count=0
    for _ in range(180):
        a,b,c=p[rng.choice(len(p),3,replace=False)]
        n=np.cross(b-a,c-a);length=np.linalg.norm(n)
        if length<1e-8:continue
        n=n/length
        if n[1]>0:n=-n
        d=-np.dot(n,a)
        if -n[1]<np.cos(np.deg2rad(55)) or not abs(d-height_hint)<.045:continue
        mask=np.abs(p@n+d)<.012;count=int(mask.sum())
        if count>best_count:best=mask;best_count=count
    if best is None or best_count<max(80,.15*len(p)):raise ValueError("未找到符合实测高度的可靠地面，不能用墙面或桌面代替")
    q=p[best];center=q.mean(axis=0);_,_,v=np.linalg.svd(q-center,full_matrices=False);n=v[-1]
    if n[1]>0:n=-n
    d=float(-np.dot(n,center));error=float(np.median(np.abs(q@n+d)))
    if abs(d-height_hint)>.035 or error>.012:raise ValueError("地面拟合与实测尺寸不一致")
    return {'normal_optical':n.tolist(),'camera_height_m':d,'pitch_down_deg':float(np.rad2deg(np.arctan2(-n[2],-n[1]))),'roll_indicator_deg':float(np.rad2deg(np.arctan2(n[0],-n[1]))),'inlier_ratio':best_count/len(p),'median_residual_m':error,'calibration_verified':False}


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2,Image,CameraInfo
    rclpy.init(args=args);node=Node('robocup_depth_calibration_probe')
    height=float(node.declare_parameter('measured_height',.15).value);results=[];last=[0.];errors=[]
    def callback(msg,projected=None):
        if time.monotonic()-last[0]<.8:return
        last[0]=time.monotonic()
        try:
            stamp=msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
            if stamp<=0 or abs((node.get_clock().now().nanoseconds-stamp)/1e9)>.5:raise ValueError('深度帧过期')
            if msg.header.frame_id!='camera_depth_optical_frame':raise ValueError('需先确认实际点云光学坐标系')
            points=xyz_samples(msg.data,msg.width,msg.height,msg.point_step,msg.row_step,msg.fields,msg.is_bigendian,4) if projected is None else projected
            results.append(fit_floor(points,height))
        except Exception as error:errors.append(str(error))
    camera_info=[None]
    def image_callback(msg):
        if time.monotonic()-last[0]<.8:return
        try:
            info=camera_info[0]
            if info is None or info.header.frame_id!=msg.header.frame_id or (info.width,info.height)!=(msg.width,msg.height) or any(abs(x)>1e-6 for x in info.d):return
            delta=info.header.stamp.sec-msg.header.stamp.sec+(info.header.stamp.nanosec-msg.header.stamp.nanosec)/1e9
            if abs(delta)>.15:return
            callback(msg,image_xyz_samples(msg.data,msg.width,msg.height,msg.step,msg.encoding,msg.is_bigendian,info.k,4))
        except Exception as error:errors.append(str(error))
    node.create_subscription(CameraInfo,'/camera/depth/camera_info',lambda msg:camera_info.__setitem__(0,msg),qos_profile_sensor_data)
    node.create_subscription(Image,'/camera/depth/image_raw',image_callback,qos_profile_sensor_data)
    node.create_subscription(PointCloud2,'/camera/depth/points',callback,qos_profile_sensor_data)
    deadline=time.monotonic()+22
    try:
        while len(results)<4 and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.1)
        if len(results)<4:raise RuntimeError('采集不足：'+str(errors[-3:]))
        pitches=np.array([r['pitch_down_deg'] for r in results]);heights=np.array([r['camera_height_m'] for r in results])
        stable=bool(np.std(pitches)<2. and np.std(heights)<.012)
        print('FLOOR_CALIBRATION '+json.dumps({'stable':stable,'pitch_down_deg':float(np.median(pitches)),'camera_height_m':float(np.median(heights)),'samples':results,'note':'仅提供安装标定建议，未修改TF或放行运动'},ensure_ascii=False),flush=True)
        if not stable:raise RuntimeError('多帧地面拟合不稳定，请调整观察区域')
    finally:node.destroy_node();rclpy.shutdown()
