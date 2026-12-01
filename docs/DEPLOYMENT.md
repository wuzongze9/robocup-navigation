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
