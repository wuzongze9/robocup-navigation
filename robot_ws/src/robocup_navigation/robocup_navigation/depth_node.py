"""Opt-in depth perception. It never publishes velocity commands."""
import json,time,copy
from .depth_filter import xyz_samples,image_xyz_samples,reduce_points


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.duration import Duration
    from rclpy.time import Time
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2,PointField,Image,CameraInfo
    from geometry_msgs.msg import TransformStamped
    from std_msgs.msg import String
    from tf2_ros import Buffer,TransformListener,StaticTransformBroadcaster
    class DepthNode(Node):
        def __init__(self):
            super().__init__('robocup_depth_filter')
            defaults={'input_type':'depth_image','input_topic':'/camera/depth/image_raw','camera_info_topic':'/camera/depth/camera_info','base_frame':'base_footprint','process_hz':8.0,'stride':4,'min_range':.25,'max_range':2.5,'clear_max_range':4.0,'min_height':.03,'max_height':.6,'leaf':.04,'max_points':6000,'max_age':.5,'calibration_verified':False,'use_calibrated_mount':False,'mount_x':.107,'mount_y':0.,'mount_z':.15,'mount_quaternion':[0.,0.,0.,1.]}
            self.cfg={k:self.declare_parameter(k,v).value for k,v in defaults.items()}
            if not 1<=self.cfg['process_hz']<=20 or self.cfg['stride']<1 or not 0<self.cfg['max_age']<=1:raise ValueError('Invalid depth timing parameters')
            self.tf=Buffer();self.listener=TransformListener(self.tf,self)
            self.mount=None
            if self.cfg['use_calibrated_mount']:
                self.mount=StaticTransformBroadcaster(self)
                transform=TransformStamped();transform.header.frame_id=self.cfg['base_frame'];transform.child_frame_id='robocup_depth_optical_frame'
                transform.header.stamp=self.get_clock().now().to_msg()
                transform.transform.translation.x=self.cfg['mount_x'];transform.transform.translation.y=self.cfg['mount_y'];transform.transform.translation.z=self.cfg['mount_z']
                q=self.cfg['mount_quaternion']
                if len(q)!=4:raise ValueError('Mount quaternion requires four values')
                transform.transform.rotation.x=q[0];transform.transform.rotation.y=q[1];transform.transform.rotation.z=q[2];transform.transform.rotation.w=q[3]
                self.mount.sendTransform(transform)
            self.mark=self.create_publisher(PointCloud2,'/robocup/depth/obstacle_points',qos_profile_sensor_data)
            self.clear=self.create_publisher(PointCloud2,'/robocup/depth/clearing_points',qos_profile_sensor_data)
            self.status=self.create_publisher(String,'/robocup/depth/status',10)
            self.last_received=None;self.last_stamp=None;self.last_start=0.;self.reason='等待深度点云';self.count=0
            self.camera_info=None
            if self.cfg['input_type']=='depth_image':
                self.create_subscription(CameraInfo,self.cfg['camera_info_topic'],lambda msg:setattr(self,'camera_info',msg),qos_profile_sensor_data)
                self.create_subscription(Image,self.cfg['input_topic'],self.image,qos_profile_sensor_data)
            elif self.cfg['input_type']=='pointcloud':self.create_subscription(PointCloud2,self.cfg['input_topic'],self.cloud,qos_profile_sensor_data)
            else:raise ValueError('Unsupported depth input type')
            self.create_timer(.1,self.report)
        def publish_cloud(self,publisher,points,header):
            msg=PointCloud2();msg.header=header;msg.height=1;msg.width=len(points)
            msg.fields=[PointField(name=n,offset=i*4,datatype=7,count=1) for i,n in enumerate(('x','y','z'))]
            msg.is_bigendian=False;msg.point_step=12;msg.row_step=12*len(points);msg.is_dense=True
            msg.data=points.astype('<f4',copy=False).tobytes();publisher.publish(msg)
        def cloud(self,msg):
            self.process(msg.header,lambda:xyz_samples(msg.data,msg.width,msg.height,msg.point_step,msg.row_step,msg.fields,msg.is_bigendian,self.cfg['stride']))
        def image(self,msg):
            def points():
                info=self.camera_info
                if info is None or info.header.frame_id!=msg.header.frame_id or info.width!=msg.width or info.height!=msg.height:raise ValueError('等待匹配的深度相机内参')
                delta=(info.header.stamp.sec-msg.header.stamp.sec)+(info.header.stamp.nanosec-msg.header.stamp.nanosec)/1e9
                if abs(delta)>.15 or any(abs(v)>1e-6 for v in info.d):raise ValueError('深度内参过期或存在尚未处理的畸变')
                return image_xyz_samples(msg.data,msg.width,msg.height,msg.step,msg.encoding,msg.is_bigendian,info.k,self.cfg['stride'])
            self.process(msg.header,points)
        def process(self,input_header,extract):
            now=time.monotonic()
            if now-self.last_start<1./self.cfg['process_hz']:return
            self.last_start=now
            try:
                stamp=input_header.stamp.sec*1000000000+input_header.stamp.nanosec
                age=(self.get_clock().now().nanoseconds-stamp)/1e9
                if stamp<=0 or not -.05<=age<=self.cfg['max_age'] or not input_header.frame_id:raise ValueError('深度帧时间戳无效或过期')
                header=copy.deepcopy(input_header)
                if self.cfg['use_calibrated_mount']:
                    if header.frame_id!='camera_depth_optical_frame':raise ValueError('标定只适用于当前Gemini光学坐标系')
                    # Same raw sensor coordinates, paired with measured extrinsics.
                    header.frame_id='robocup_depth_optical_frame'
                tf=self.tf.lookup_transform(self.cfg['base_frame'],header.frame_id,Time.from_msg(input_header.stamp),timeout=Duration(seconds=.03))
                t=tf.transform.translation;q=tf.transform.rotation
                points=extract()
                marking,clearing=reduce_points(points,(t.x,t.y,t.z),(q.x,q.y,q.z,q.w),**{k:self.cfg[k] for k in ('min_range','max_range','min_height','max_height','leaf','max_points','clear_max_range')})
                # No valid returns means unknown space, never permission to move.
                if not len(clearing):raise ValueError('深度帧没有可靠的有效观测')
                if (self.get_clock().now().nanoseconds-stamp)/1e9>self.cfg['max_age']:raise ValueError('深度处理延迟过大')
                self.publish_cloud(self.mark,marking,header);self.publish_cloud(self.clear,clearing,header)
                self.last_received=time.monotonic();self.last_stamp=stamp;self.count=len(marking);self.reason=''
            except Exception as error:
                self.last_received=None;self.reason=str(error)
        def report(self):
            age=None if self.last_received is None else max(time.monotonic()-self.last_received,(self.get_clock().now().nanoseconds-self.last_stamp)/1e9)
            fresh=age is not None and 0<=age<=self.cfg['max_age']
            ready=bool(fresh and self.cfg['calibration_verified'])
            reason=self.reason or ('' if ready else '深度安装TF及高度范围尚未确认' if fresh else '深度数据已过期')
            msg=String();msg.data=json.dumps({'protocol':1,'ready':ready,'fresh':fresh,'age':age,'points':self.count,'calibration_verified':bool(self.cfg['calibration_verified']),'reason':reason},allow_nan=False)
            self.status.publish(msg)
    rclpy.init(args=args);node=None
    try:node=DepthNode();rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if node:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
