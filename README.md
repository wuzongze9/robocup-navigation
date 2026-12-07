# RoboCup 导航操作台

基于 WHEELTEC RDK X5、ROS 2 Humble 的比赛导航集成项目。复用厂家底盘、SLAM Toolbox、AMCL 和 Nav2，提供中文网页建图、键盘/手机遥控、航点与路线管理，以及深度相机辅助避障和多目标寻物。

当前基线：`robocup_navigation 0.5.1`、`lslidar_driver 1.2.2`。源码包含软件检查和部分实车验证；完整比赛场景、移动人群与悬空障碍仍需现场验收。具体范围见 [当前验证状态](docs/CURRENT_STATE.md)。

## 目录

| 路径 | 用途 |
| --- | --- |
| `robot_ws/src/robocup_navigation` | 网页、HTTP/ROS 接口、任务状态机、速度守护、深度处理 |
| `robot_ws/src/lslidar_driver` | 独立激光驱动修复覆盖包，保留原作者和许可证 |
| `tests` | Python、Node 和 C++ 检查 |
| `deployment/console_launcher` | 小车桌面按需启动入口和服务模板 |
| `docs` | 协作开发、部署与实测范围 |

## 本机离线演示

Python 3.10 或更新版本，在仓库根目录执行：

```bash
python -m pip install -r requirements-dev.txt
python .tools/run_navigation_console.py --mode demo --bind 127.0.0.1 --port 8765 --data-dir .runtime/navigation-demo
```

打开 <http://127.0.0.1:8765>。Windows 也可以双击 `start_navigation_demo.cmd`。演示模式不连接小车，地图、位姿和运动均为模拟。

## 小车部署

使用独立 `/home/wheeltec/robocup_ws`，把厂家 `/home/wheeltec/wheeltec_ros2` 作为依赖，按 [部署说明](docs/DEPLOYMENT.md) 构建。不要把 Windows 的构建产物复制到 ARM 小车。

## 队友协作

从 `main` 创建 `feature/...` 或 `fix/...` 分支，提交后通过 Pull Request 合并，避免互相覆盖。具体命令见 [CONTRIBUTING.md](CONTRIBUTING.md)。

```bash
python -m unittest discover -s tests -p "test_navigation*.py"
node --test tests/test_navigation_keyboard.cjs tests/test_navigation_speed.cjs tests/test_navigation_scan.cjs
g++ -std=c++14 -I robot_ws/src/lslidar_driver/include tests/lidar_scan_index.cpp -o /tmp/lidar_scan_index_test
/tmp/lidar_scan_index_test
```

GitHub Actions 自动执行离线检查，不替代 ROS 联调和实车验证。

## 运行边界

- 操作台启动默认关闭运动；网页停止是软件请求，不等同于实体急停。
- 手动遥控没有近场自动防撞；深度辅助避障通过 Nav2 局部代价地图工作。
- 相机安装参数需按车辆重新标定，通用源码默认未确认。车辆标定记录、口令、地图和点位不进入版本库。
- 代码及部署版本不自动同步到小车；合并后仍需明确构建、部署与验证。

许可证见 [LICENSING.md](LICENSING.md)。
