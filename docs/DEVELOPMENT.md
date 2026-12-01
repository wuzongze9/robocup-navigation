# 开发入口与模块

- `robocup_navigation/server.py`：HTTP API、操作台状态和任务健康监测。
- `robocup_navigation/ros_backend.py`：ROS 2 订阅、TF、Nav2 action、手动控制桥接。
- `robocup_navigation/core.py`：单目标序列、取消、暂停和继续状态机。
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
