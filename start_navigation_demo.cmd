@echo off
chcp 65001 >nul
setlocal
cd /d "%~dp0"
echo RoboCup 导航操作台：离线演示，不连接小车。
echo 服务启动后，在浏览器打开 http://127.0.0.1:8765
echo 在本窗口按 Ctrl+C 结束。地图和运动均为模拟。
python ".tools\run_navigation_console.py" --mode demo --bind 127.0.0.1 --port 8765 --data-dir "%~dp0.runtime\navigation-demo"
pause
