"""Single RGB-D acquisition subscriber and read-only BPU inference adapter.

The Astra process owns both sensors. This node never opens a camera device.
"""
import copy
import base64
import json
import math
import queue
import sys
import threading
import time
import urllib.request
from collections import deque
from pathlib import Path

import numpy as np

from .depth_filter import image_xyz_samples
from .semantic import locate_boxes


def bgr_image(message):
    channels = {"bgr8":3,"rgb8":3,"bgra8":4,"rgba8":4,"mono8":1}
    count = channels.get(message.encoding)
    if count is None or message.step < message.width*count or len(message.data)<message.step*message.height:
        raise ValueError("不支持的RGB格式或图像长度")
    image = np.ndarray((message.height,message.width,count),dtype=np.uint8,
                       buffer=message.data,strides=(message.step,count,1)).copy()
    if message.encoding == "mono8":
        return np.repeat(image,3,axis=2)
    if message.encoding in ("rgb8","rgba8"):
        return image[:,:,[2,1,0]].copy()
    return image[:,:,:3].copy()


def capture_geometry(lookup, depth_stamp_ns, localized):
    """Use latest factory RGB-D extrinsics, exact-time robot/map transforms.

    The two optical frames belong to one rigid camera. Astra republishes their
    fixed calibration on /tf, which can arrive after the corresponding image.
    Time zero is restricted to this internal calibration lookup. It must never
    replace the capture timestamp for the moving robot's map transform.
    """
    color_tf=lookup("camera_color_optical_frame","camera_depth_optical_frame",0)
    base_tf=lookup("base_footprint","robocup_depth_optical_frame",depth_stamp_ns)
    map_tf=(lookup("map","robocup_depth_optical_frame",depth_stamp_ns)
            if localized else None)
    return color_tf,base_tf,map_tf


def load_detector(root):
    # Dependencies and model are read-only, including their Python directories.
    sys.dont_write_bytecode = True
    from types import ModuleType
    root = Path(root)
    sys.path.insert(0,str(root))
    sys.path.insert(0,str(root/"samples/vision/ultralytics_yolo/runtime/python"))
    from run_yolo11_legacy import LegacyRuntime
    runtime = ModuleType("hbm_runtime")
    runtime.HB_HBMRuntime = LegacyRuntime
    runtime.QuantParams = type("QuantParams",(),{})
    sys.modules["hbm_runtime"] = runtime
    from ultralytics_yolo_det import UltralyticsYOLODetect,UltralyticsYOLODetectConfig
    labels = (root/"model/labels_8cls.names").read_text().split()
    detector = UltralyticsYOLODetect(UltralyticsYOLODetectConfig(
        model_path=str(root/"model/yolo11n_8cls_v4_bayese.bin"),
        classes_num=len(labels),score_thres=.6,nms_thres=.7,
        reg=16,resize_type=1,strides=[8,16,32]))
    return detector, labels


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.duration import Duration
    from rclpy.time import Time
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image,CameraInfo
    from std_msgs.msg import String
    from tf2_ros import Buffer,TransformListener

    class SearchVision(Node):
        def __init__(self):
            super().__init__("robocup_search_vision")
            self.detected_labels = []
            self.positioned_count = 0
            self.root = self.declare_parameter("yolo_root","/home/wheeltec/rdk_yolo_demo").value
            self.tf = Buffer(cache_time=Duration(seconds=15))
            self.listener = TransformListener(self.tf,self)
            self.data_lock = threading.Lock()
            self.depths = deque(maxlen=45)
            self.rgb = None
            self.color_info = self.depth_info = None
            self.scene_context = None
            self.scene_context_at = 0.
            self.depth_status = {}
            self.depth_status_at = 0.
            self.model_ready = False
            self.error = "正在加载YOLO模型"
            self.last_result = 0.
            self.inference_seconds = None
            self.closing = threading.Event()
            self.speech_queue = queue.Queue(maxsize=128)
            self.speech_ids = deque(maxlen=512)
            self.speech_wait_until = 0.
            self.detections = self.create_publisher(String,"/robocup/search/detections",5)
            self.status = self.create_publisher(String,"/robocup/search/vision_status",5)
            self.tts = self.create_publisher(String,"/tts_text",10)
            self.create_subscription(Image,"/camera/color/image_raw",self.on_rgb,qos_profile_sensor_data)
            self.create_subscription(Image,"/camera/depth/image_raw",self.on_depth,qos_profile_sensor_data)
            self.create_subscription(CameraInfo,"/camera/color/camera_info",lambda m:setattr(self,"color_info",m),qos_profile_sensor_data)
            self.create_subscription(CameraInfo,"/camera/depth/camera_info",lambda m:setattr(self,"depth_info",m),qos_profile_sensor_data)
            self.create_subscription(String,"/robocup/depth/status",self.on_depth_status,5)
            self.create_subscription(String,"/robocup/search/speech",self.on_speech,10)
            self.create_timer(.2,self.report)
            self.create_timer(.1,self.speak)
            threading.Thread(target=self.poll_context,daemon=True).start()
            threading.Thread(target=self.infer,daemon=True).start()

        @staticmethod
        def stamp(message):
            return message.header.stamp.sec*1_000_000_000+message.header.stamp.nanosec

        def poll_context(self):
            while not self.closing.is_set():
                try:
                    with urllib.request.urlopen("http://127.0.0.1:8766/api/state",timeout=2) as response:
                        state = json.load(response)
                    context = {"map_id":state.get("active_map_id"),"epoch":state.get("scan_epoch"),
                               "run_id":(state.get("search") or {}).get("run_id"),
                               "state":(state.get("search") or {}).get("state"),
                               "localized":(state.get("health") or {}).get("localization_ready")}
                    with self.data_lock:
                        self.scene_context, self.scene_context_at = context,time.monotonic()
                except Exception:
                    pass
                self.closing.wait(.4)

        def on_rgb(self, message):
            with self.data_lock:
                context = copy.deepcopy(self.scene_context)
                if time.monotonic()-self.scene_context_at>1.5:
                    context = None
                self.rgb = (message,context)

        def on_depth(self, message):
            with self.data_lock:
                self.depths.append(message)

        def on_depth_status(self,message):
            try:
                self.depth_status=json.loads(message.data)
                self.depth_status_at=time.monotonic()
            except (ValueError,TypeError):
                pass

        def transform(self,target,source,stamp):
            tf=self.tf.lookup_transform(target,source,Time(nanoseconds=stamp),
                                        timeout=Duration(seconds=.05)).transform
            p,q=tf.translation,tf.rotation
            return (p.x,p.y,p.z),(q.x,q.y,q.z,q.w)

        def infer(self):
            try:
                detector,labels=load_detector(self.root)
                self.model_ready=True
            except Exception as error:
                self.error="模型加载失败："+str(error)
                return
            last_stamp=0
            while not self.closing.is_set():
                with self.data_lock:
                    item=self.rgb
                    depths=list(self.depths)
                    color_info,depth_info=self.color_info,self.depth_info
                if item is None or self.stamp(item[0])<=last_stamp:
                    self.closing.wait(.03)
                    continue
                image,context=item
                stamp=self.stamp(image)
                last_stamp=stamp
                try:
                    if not depths or color_info is None or depth_info is None:
                        raise ValueError("等待RGB、深度及相机内参")
                    depth=min(depths,key=lambda d:abs(self.stamp(d)-stamp))
                    depth_stamp=self.stamp(depth)
                    if abs(depth_stamp-stamp)>80_000_000:
                        raise ValueError("RGB与深度时间未对齐")
                    if ((color_info.width,color_info.height)!=(image.width,image.height)
                            or (depth_info.width,depth_info.height)!=(depth.width,depth.height)
                            or color_info.header.frame_id!=image.header.frame_id
                            or depth_info.header.frame_id!=depth.header.frame_id):
                        raise ValueError("图像与相机内参不匹配")
                    if (depth.header.frame_id!="camera_depth_optical_frame"
                            or image.header.frame_id!="camera_color_optical_frame"
                            or any(abs(v)>1e-6 for v in depth_info.d)):
                        raise ValueError("当前深度坐标系或畸变尚未支持")
                    if not -.05<=(self.get_clock().now().nanoseconds-stamp)/1e9<=.5:
                        raise ValueError("采集的RGB帧已过期")
                    started=time.monotonic()
                    # Geometry is captured before inference, using original sensor stamps.
                    points=image_xyz_samples(depth.data,depth.width,depth.height,depth.step,
                        depth.encoding,depth.is_bigendian,depth_info.k,stride=2)
                    color_tf,base_tf,map_tf=capture_geometry(
                        self.transform,depth_stamp,bool(context and context.get("localized")))
                    bgr=bgr_image(image)
                    boxes,scores,ids=detector.predict(bgr)
                    self.inference_seconds=time.monotonic()-started
                    positions=([None]*len(boxes) if map_tf is None else
                        locate_boxes(points,boxes,color_info.k,color_info.d,color_tf,base_tf,map_tf))
                    batch=dict(context or {})
                    batch.update(protocol=1,stamp_ns=stamp,depth_stamp_ns=depth_stamp,detections=[])
                    for box,score,index,position in zip(boxes,scores,ids,positions):
                        batch["detections"].append({"label":labels[int(index)],"score":float(score),
                            "bbox":[float(v) for v in box],"position":position})
                    self.detected_labels=sorted({d["label"] for d in batch["detections"]})
                    self.positioned_count=sum(d["position"] is not None for d in batch["detections"])
                    batch["image"]=self.preview(bgr,batch)
                    self.detections.publish(String(data=json.dumps(batch,allow_nan=False)))
                    self.last_result=time.monotonic()
                    self.error=""
                    self.closing.wait(max(0.,1./3.-(time.monotonic()-started)))
                except Exception as error:
                    self.error=str(error)
                    self.closing.wait(.1)

        def preview(self, image, batch):
            # One bounded in-memory frame. The HTTP route requires console access.
            try:
                import cv2
                frame=image.copy()
                for item in batch["detections"]:
                    x1,y1,x2,y2=map(int,item["bbox"])
                    cv2.rectangle(frame,(x1,y1),(x2,y2),(60,190,80),2)
                    cv2.putText(frame,item["label"],(x1,max(15,y1-5)),
                                cv2.FONT_HERSHEY_SIMPLEX,.5,(60,190,80),1)
                ok,data=cv2.imencode(".jpg",frame,[cv2.IMWRITE_JPEG_QUALITY,65])
                if ok and len(data)<100_000:
                    return "data:image/jpeg;base64,"+base64.b64encode(data).decode("ascii")
            except (ValueError,AttributeError):
                pass
            return None

        def on_speech(self,message):
            try:
                item=json.loads(message.data)
                with self.data_lock:
                    context=copy.deepcopy(self.scene_context)
                if (not context or item.get("run_id")!=context.get("run_id")
                        or item.get("id") in self.speech_ids
                        or not isinstance(item.get("text"),str) or not 1<=len(item["text"])<=200):
                    return
                self.speech_queue.put_nowait(item)
                self.speech_ids.append(item["id"])
            except (ValueError,TypeError,queue.Full):
                pass

        def speak(self):
            if time.monotonic()<self.speech_wait_until or not self.tts.get_subscription_count():
                return
            try:
                item=self.speech_queue.get_nowait()
            except queue.Empty:
                return
            with self.data_lock:
                context=copy.deepcopy(self.scene_context)
            if not context or item.get("run_id")!=context.get("run_id") or context.get("state") not in ("running","succeeded","partial"):
                return
            # Text was frozen at confirmation. Playback latency cannot relabel it.
            self.tts.publish(String(data=item["text"]))
            self.speech_wait_until=time.monotonic()+max(4.,2.+len(item["text"])/3.)

        def report(self):
            now=time.monotonic()
            camera_ok=bool(self.depth_status.get("ready") is True and
                           now-self.depth_status_at<.5)
            ready=bool(self.model_ready and now-self.last_result<6. and camera_ok
                       and self.tts.get_subscription_count()>0)
            reason=self.error or ("" if ready else "等待有效RGB-D结果、深度避障及语音订阅")
            fov=None
            if self.color_info is not None and self.color_info.k[0]>0:
                fov=math.degrees(2*math.atan(self.color_info.width/(2*self.color_info.k[0])))
            self.status.publish(String(data=json.dumps({"protocol":1,"ready":ready,
                "horizontal_fov_degrees":fov,
                "model_ready":self.model_ready,"result_age":now-self.last_result if self.last_result else None,
                "inference_seconds":self.inference_seconds,"detected_labels":self.detected_labels,
                "positioned_count":self.positioned_count,"speech_subscribers":self.tts.get_subscription_count(),
                "reason":reason},allow_nan=False)))

    rclpy.init(args=args)
    node=None
    try:
        node=SearchVision()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            node.closing.set()
            node.destroy_node()
        rclpy.try_shutdown()
