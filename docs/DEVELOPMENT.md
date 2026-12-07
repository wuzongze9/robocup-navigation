# 开发入口与模块

- `robocup_navigation/server.py`：HTTP API、操作台状态和任务健康监测。
- `robocup_navigation/ros_backend.py`：ROS 2 订阅、TF、Nav2 action、手动控制桥接。
- `robocup_navigation/core.py`：单目标序列、取消、暂停和继续状态机。
- `search.py`：目标数量、到点观察、时间窗口、重复检测与发现结果。
- `semantic.py`：房间多边形、RGB-D几何和物品坐标归属。
- `search_vision.py`：共享相机订阅、BPU推理及语音串行队列。
- `robocup_navigation/guard.py`：互斥控制、速度限幅、心跳/速度过期归零、深度数据就绪检查。
- `robocup_navigation/depth_filter.py`、`depth_node.py`、`depth_calibrate.py`：深度图投影、三维过滤、标定与状态发布。
- `web/app.js`、`keyboard.js`、`speed.js`、`scan.js`：网页、按住式遥控、九宫格键盘、手动调速和激光预览。
- `launch` 和 `config`：厂家依赖接入、深度独立代价地图与过滤参数。

## 当前控制语义

运动许可与任务状态分开。`启用运动` 本身不应让车走；开始任务或持有有效遥控租约才发指令。任务运行时健康检查失败会请求取消并保持暂停，恢复健康不会自动重发目标。普通 Nav2 避障等待与操作台保护暂停是两回事。

地图回调发布新 grid，地图快照在锁内只取引用，在锁外复制 data 列表和 origin。不要重新在共用状态锁内逐格 deep-copy 大地图，否则可能阻塞守护/传感器状态更新。

网页“遥控调速”只改变手动指令，不能代替 Nav2 自主速度配置。深度状态检查确认数据是否可用，不按障碍距离独立紧急刹停。

## 无 ROS 环境

可以运行 demo 和离线检查。导入 ROS 适配器不会初始化硬件；启动 ROS 模式仍须在已 source 的小车 Ubuntu 中进行。Windows、虚拟机、小车是不同环境。


## 寻物接口与开发边界

| 接口 | 类型 | 内容 |
| --- | --- | --- |
| /camera/color/image_raw、/camera/depth/image_raw | sensor_msgs/Image | 同一个Astra进程采集，识别节点不得再次打开相机设备 |
| /camera/color/camera_info、/camera/depth/camera_info | sensor_msgs/CameraInfo | 原始RGB和深度各自内参 |
| /robocup/search/detections | std_msgs/String JSON | protocol、map_id、epoch、run_id、原始stamp_ns和depth_stamp_ns，以及类别/分数/框/物品地图位置 |
| /robocup/search/vision_status | std_msgs/String JSON | 模型、更新年龄、推理耗时、相机视野、语音订阅及错误原因 |
| /robocup/search/speech | std_msgs/String JSON | run_id、id、已确认的固定播报文字 |
| /tts_text | std_msgs/String | 复用已有hobot_tts消费者 |
| POST /api/search/prepare | HTTP JSON | 自动准备RGB-D与深度导航，首次准备清除定位确认 |
| POST /api/search/start | HTTP JSON | map_id、waypoint_ids、targets类别到数量的映射 |
| POST /api/rooms | HTTP JSON | map_id、rooms，房间含name与vertices地图坐标 |

检测中的position可为空，此时不能把机器人当前房间或最近航点作为物品房间。几何使用原始深度时间对应的map变换；只有相机内部固定RGB-D外参允许使用TF最新公共时间。推理和播报延迟不能改变发现记录的位置和房间。

只有属于当前地图、epoch和任务、位于当前观察窗口的检测才参与确认；至少三帧、400毫秒以上的一致观测才确认。房间边界和重叠区域保持未归属，目标同类多件按地图位置匹配，不能直接累加每帧框数。

预览是有大小上限的一帧内存数据，后端在检测队列中剥离图像，/api/search/frame走既有访问认证。地图、房间、相机帧、标定确认和模型不进入Git。依赖相机或外部模型的实车验证与离线回归分开记录。
