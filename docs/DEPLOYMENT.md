# 小车 Ubuntu 部署

适用 ROS 2 Humble 与已安装厂家功能包的 WHEELTEC 小车。先核对车型、帧名、传感器、足迹与相机安装；本仓库不是整车系统镜像。

## 构建

将仓库中的两个源码包放入独立工作空间的 src：

```bash
mkdir -p /home/wheeltec/robocup_ws/src
cp -r /path/to/robocup-navigation/robot_ws/src/robocup_navigation /home/wheeltec/robocup_ws/src/
cp -r /path/to/robocup-navigation/robot_ws/src/lslidar_driver /home/wheeltec/robocup_ws/src/
source /opt/ros/humble/setup.bash
source /home/wheeltec/wheeltec_ros2/install/setup.bash
cd /home/wheeltec/robocup_ws
colcon build --symlink-install --packages-select lslidar_driver robocup_navigation --allow-overriding lslidar_driver
source install/setup.bash
ros2 pkg prefix lslidar_driver
```

激光覆盖包前缀应位于独立工作空间，厂家原工作空间保留。不直接复制 Windows build/install/log。

## 仅本机启动

```bash
source /opt/ros/humble/setup.bash
source /home/wheeltec/wheeltec_ros2/install/setup.bash
source /home/wheeltec/robocup_ws/install/setup.bash
ros2 run robocup_navigation navigation_console --mode ros --allow-local-access --bind 127.0.0.1 --port 8766 --data-dir /home/wheeltec/robocup_ws/.runtime/navigation
```

打开 <http://127.0.0.1:8766>。启动默认禁运动。选择建图/导航才创建本包管理的驱动进程；不要同时用厂家命令重复启动同一套驱动。

## 桌面入口与局域网访问

`deployment/console_launcher` 是已有小车桌面按需启动的模板。脚本使用 `/home/wheeltec/robocup_ws` 和 `/home/wheeltec/.config/robocup-navigation/console.env`，换用户名或路径时先调整模板。

访问口令由安装器在小车本机生成并保存在私有配置中，不写入仓库。手机/电脑访问时使用小车当前 IP，不能用自己设备的 127.0.0.1。桌面服务是按需启动，不要求开机或登录自启动。

## 深度标定

通用配置 `config/depth_filter.yaml` 保持 `calibration_verified=false`。需核对相机原始深度与内参、安装位置/俯角、地面过滤及障碍标记/清除。安装管理员确认后，本车私有 `depth_calibration.json` 按配置文件 SHA256 绑定确认记录；修改配置后记录失效。不要复制其他车辆的确认记录。

## 更新运行中的小车

先停止任务、关闭运动并保存需要保留的地图，再选择合适时机重启服务、更新与构建。当前 SLAM 会话与保存下来的栅格地图不等价。合并 Git 代码不会自动部署到小车。

## 0.4.2 初始定位确认

在导航准备阶段提交初始位姿后，后端会在需要时自动请求 AMCL 静止刷新；最多3次、总期限4秒。服务返回不等于定位成功，仍需收到当前地图的新有效 AMCL 数据。无须为触发确认先遥控移动车体。

网页显示定位就绪后，仍需核对激光点与地图墙线；路线检查只调用规划器，不驱动车辆。本次修复不改变任务中途故障暂停和人工继续的策略。

## 0.4.3 比赛建图入口

建图使用本包config/mapping_competition.yaml和mapping_scan_gate入口。N10_P驱动输出720个固定角度格，最后角度为719×角度间隔；原始每圈点数变化不再改变传感器几何。未命中的格保持无效，不用补零或截断去伪造测距。

/scan保留原始实时输入给遥控守护和网页；/robocup/mapping_scan专供SLAM。采样在扫描时间对应的odom_combined位姿上按平移0.12米或转向0.08弧度触发，最大5Hz，静止每2秒刷新。少量启动扫描用于越过SLAM Toolbox2.6.10的前端启动门槛；内部minimum_travel_distance=0依赖这个外部采样入口，不应删除入口后直接运行。

栅格每1秒发布，分辨率仍0.05米；20米范围覆盖约9×13.33米场地的对角线，但不固定地图外框或填补真实墙壁。网页建图速度上限为前后0.25米/秒、侧向0.10米/秒、转向0.35弧度/秒；默认转向0.30。此限制减轻滚动扫描畸变，不代表已实现逐束去畸变。

改变扫描几何后应保存原图并启动全新的建图会话。旧位姿图包含旧传感器几何，不能直接继续序列化会话。厂家SLAM参数与工作空间保留；回滚需配套恢复本包和独立激光覆盖包后重新启动建图。


## 0.4.4 时间戳与遥控状态

建图入口是 map→odom_combined 的单一发布者。mapping.launch.py 强制关闭 SLAM Toolbox 原 TF 广播，入口与 SLAM 同用 use_sim_time。SLAM 位姿只和已转发扫描的精确时间戳里程计配对，校正保持期间以20Hz刷新TF，源扫描超过5秒停止发布。

地图回调将 ROS int8 数组转换和校验移到字节处理，地图身份摘要保持兼容。ROS 适配器使用单线程执行器。守护状态过期阈值为0.5秒，非零手动速度租约为0.3秒。遥控拒绝原因会进入最近运行记录。

安装包升级完成后刷新浏览器，进入建图，再由车旁操作员启用运动测试。已完成静止网页负载检查和45秒实车遥控状态采样，持续长时间绕场仍待验收。车端升级备份位于 /home/wheeltec/robocup_ws/.deploy/console_upgrade_20261203T045154Z/backup，版本0.4.4，激光覆盖包1.2.2。


## 0.4.5 普通与深度导航参数

普通导航入口默认采用本包config/nav2_competition.yaml，基于当日车端厂家参数，包含显式behavior_server坐标系配置。深度导航继续使用config/nav2_depth.yaml。两者统一500ms动作应答超时、10Hz控制周期、0.1s预测步长、28步和1000条候选轨迹，预测速度范围与速度守护的导航上限一致。

安装后检查/controller_server的controller_frequency与FollowPath.model_dt、/bt_navigator的default_server_timeout、/behavior_server的global_frame。重新进入导航并设置初始位姿，再由车旁人员启动多点任务验证。安装动作本身不发送导航目标。


## 0.4.6 导航速度

导航前后速度上限为0.20m/s，两种Nav2配置与共享底盘速度守护配置同步。运行时可在/robocup/guard_status的mode_limits.nav.x与/controller_server的FollowPath.vx_max核对。实际速度随路径、转向和障碍物变化。


## 0.5.0 寻物操作

本车依赖已安装的Astra驱动、hobot_dnn Python推理库、/opt/tros/humble的hobot_tts及现有/home/wheeltec/rdk_yolo_demo。模型和标签文件不随源码包分发，具体读取路径见search_vision.py的load_detector。旧voice_announce.py会直接打开RGB设备，准备寻物前应结束其采集；本包检测设备占用，不强行终止外部程序。

1. 从桌面启动操作台，选择已保存地图，进入“寻物任务”并点击“准备寻物”。等待相机、深度避障、模型和语音通道就绪。首次准备会重启导航并清除初始定位确认。
2. 在地图圈出房间，使用真实房间名称保存。入口、走廊等公共区域也应按实际场地另行标注；不在任何区域内的物品不会被猜作附近房间。
3. 重新确认初始定位，核对激光与地图墙线。选择目标物品和数量、观察航点，确认现场可运动，再启用运动并开始搜索。
4. 小车依次前往观察点，在各朝向停车观察。发现记录显示物品所在房间和地图坐标，语音按发现时冻结的信息串行播报。全部找到则提前结束，路线走完未找齐则报告缺失。
5. 故障暂停时查看深度、视觉和导航状态。USB插拔可能使旧Astra驱动退出，连接线恢复后在任务停止、运动关闭的状态重新“准备寻物”，再确认初始定位。健康状态下重复准备不重启导航。

所选航点决定可见区域，本版不自动探索未知空间。相机水平视野分方向覆盖不保证遮挡背后和近场盲区可见。重试或新增观察点应由操作员检查现场后安排。默认普通导航也启用深度避障，故障不会自动降级为仅激光。

搜索结果存于/home/wheeltec/robocup_ws/.runtime/navigation/search_runs，房间多边形与地图数据配套保存。部署更新只替换本包源码及本包构建产物，车辆标定和私有配置保留。移植到另一辆车时必须重新核对RGB/深度帧、相机参数及安装标定。


## 0.5.1 相机内部外参

相机固定RGB与深度光学帧外参使用最新公共时间，避免Astra动态TF晚于图像到达产生误拒帧。该例外仅适用于同一刚性相机内部标定；map到相机的变换仍必须与采集时间一致，禁止将此处理扩展到运动中的车体位姿。
