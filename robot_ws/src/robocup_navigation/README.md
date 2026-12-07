# robocup_navigation 0.5.1

WHEELTEC ROS 2 Humble 导航操作台：中文网页、SLAM/AMCL/Nav2接入、带朝向航点、有限目标序列、键盘/按住遥控、速度守护和深度辅助避障。

0.5.1新增多目标寻物、房间区域、RGB-D物品地图定位与延迟语音报告，寻物自动启用深度避障。运动默认关闭，demo不连接实车。手动遥控没有近场自动防撞，深度功能仍需按车辆标定和实测。

在仓库根目录查看：

- [快速开始](../../../README.md)
- [开发与模块](../../../docs/DEVELOPMENT.md)
- [小车部署](../../../docs/DEPLOYMENT.md)
- [当前验证范围](../../../docs/CURRENT_STATE.md)
- [协作流程](../../../CONTRIBUTING.md)

厂家底盘/SLAM/Nav2功能包作为车端依赖使用；本仓库不能替代厂家系统或整车备份。源码许可证声明为Apache-2.0；独立激光覆盖包保留其原GPL许可，参见仓库LICENSING.md。
