# 协作开发

## 第一次克隆

先安装 Git、Python 3.10+、Node.js 20+。小车相关功能还需要 ROS 2 Humble 与厂家工作空间。

```bash
git clone https://github.com/wuzongze9/robocup-navigation.git
cd robocup-navigation
python -m pip install -r requirements-dev.txt
```

## 每次修改

```bash
git switch main
git pull --ff-only
git switch -c feature/your-change
# 修改源码并运行相关检查
git add robot_ws/src/robocup_navigation tests
git diff --cached
git commit -m "说明具体改动"
git push -u origin feature/your-change
```

到 GitHub 创建 Pull Request，说明问题、改动、离线检查、ROS/实车验证结果和未验证项。另一名队友查看后再合并。下一次开始工作前先更新 main。

## 改动约定

- 保留现有地图、导航参数和模型版本；修改控制、TF、限速、过滤阈值时写明原因与恢复方法。
- ROS 2 代码在 `robot_ws/src`；不要手改或提交 `build/install/log`。
- 不把离线测试、话题发布率或任务成功状态单独当作实车无碰撞验收。
- 不提交 SSH 密码、访问令牌、`console.env`、本车标定文件、运行日志、比赛场地地图或整车备份。
- 仓库 `.gitignore` 使用允许清单；新增必要文件时同步添加规则，不能用 `git add -f` 绕过私有文件排除。
- 修改版本后同步 package.xml、setup.py、Python `__version__` 与 HTTP server_version。
- Git 推送只更新代码仓库，不自动操控或重启机器人。

## 检查

仓库根目录执行 README 中的 Python、Node 和 C++ 检查。涉及底盘、守护、取消目标、定位、深度状态的修改还需要在禁运动下先做 ROS 联调，再由现场操作者验证。

厂家激光修复包保留 GPL 许可；不要为提交方便删除署名或把整个仓库改成单一许可证。
