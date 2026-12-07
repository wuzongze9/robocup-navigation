"""Own only the console's launch groups; never stop unrelated ROS processes."""

from __future__ import annotations

from datetime import datetime, timezone
import os
from pathlib import Path
import shutil
import signal
import subprocess
import threading
import time


def package_root() -> Path:
    source = Path(__file__).resolve().parent.parent
    if (source / "web").is_dir() and (source / "launch").is_dir():
        return source
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory("robocup_navigation"))
    except (ImportError, LookupError) as exc:
        raise RuntimeError("找不到操作台资源，请安装robocup_navigation功能包") from exc


class ProcessManager:
    def __init__(self, data_dir: Path, demo: bool = False):
        self.depth_enabled = False
        self.search_enabled = False
        self.demo = demo
        self.directory = Path(data_dir) / "logs" / "launch"
        self.directory.mkdir(parents=True, exist_ok=True)
        self.lock = threading.RLock()
        self.processes = {}
        self.log_streams = {}
        self.birth_times = {}

    @staticmethod
    def _start_time(pid):
        try:
            fields = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
            return fields[19]
        except (OSError, IndexError):
            return None

    def _group_alive(self, name, pgid):
        expected = self.birth_times.get(name)
        actual = self._start_time(pgid)
        if expected is not None and actual is not None and expected != actual:
            # The former launch group is gone and its PID was reused.
            return False
        proc = Path("/proc")
        if proc.is_dir():
            for path in proc.iterdir():
                if not path.name.isdigit():
                    continue
                try:
                    fields = (path / "stat").read_text().rsplit(")", 1)[1].split()
                    if int(fields[2]) == pgid and fields[0] != "Z":
                        return True
                except (OSError, ValueError, IndexError):
                    continue
            return False
        try:
            os.killpg(pgid, 0)
            return True
        except ProcessLookupError:
            return False

    def _start(self, name: str, filename: str, arguments: list[str] | None = None):
        if name in self.processes and self.processes[name].poll() is None:
            return
        if name in self.processes:
            self._stop(name)
        if os.name != "posix" or not shutil.which("ros2"):
            raise RuntimeError("真车启动需要已加载ROS 2环境的小车Ubuntu终端")
        launch_file = package_root() / "launch" / filename
        if not launch_file.is_file():
            raise RuntimeError("缺少启动文件：" + launch_file.name)
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S")
        stream = (self.directory / f"{stamp}_{name}.log").open("ab", buffering=0)
        try:
            process = subprocess.Popen(
                ["ros2", "launch", str(launch_file), *(arguments or [])],
                stdin=subprocess.DEVNULL, stdout=stream, stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        except Exception:
            stream.close()
            raise
        self.processes[name] = process
        self.birth_times[name] = self._start_time(process.pid)
        old = self.log_streams.pop(name, None)
        if old:
            old.close()
        self.log_streams[name] = stream
        time.sleep(0.3)
        if process.poll() is not None:
            raise RuntimeError(f"{name}启动失败，请查看logs/launch中的日志")

    def _stop(self, name: str):
        process = self.processes.get(name)
        if process is not None:
            # The session/group was created by this manager and contains only
            # this launch tree.  No global pkill or killall is used.
            for sig, timeout in [(signal.SIGINT, 5), (signal.SIGTERM, 3), (signal.SIGKILL, 2)]:
                if not self._group_alive(name, process.pid):
                    break
                try:
                    os.killpg(process.pid, sig)
                except ProcessLookupError:
                    break
                deadline = time.monotonic() + timeout
                while time.monotonic() < deadline:
                    process.poll()
                    if not self._group_alive(name, process.pid):
                        break
                    time.sleep(0.05)
            if self._group_alive(name, process.pid):
                raise RuntimeError(f"{name}仍有未退出的子进程，已阻止继续切换")
            try:
                process.wait(timeout=0.2)
            except subprocess.TimeoutExpired:
                pass
        self.processes.pop(name, None)
        self.birth_times.pop(name, None)
        stream = self.log_streams.pop(name, None)
        if stream:
            stream.close()

    def switch(self, mode: str, map_yaml: Path | None = None):
        with self.lock:
            if self.demo:
                return
            self._stop("search")
            self._stop("mapping")
            self._stop("navigation")
            self._stop("depth")
            if mode == "idle":
                return
            if self.search_enabled:
                device="/dev/Astra_Gemini"
                if shutil.which("fuser") and subprocess.run(["fuser",device],capture_output=True).returncode==0:
                    raise RuntimeError("RGB相机被其他进程占用，请先结束旧识别采集再准备寻物")
            self._start("base", "base.launch.py")
            if mode == "mapping":
                self._start("mapping", "mapping.launch.py")
            elif mode == "navigation":
                if map_yaml is None:
                    raise ValueError("请先选择已保存地图")
                arguments = ["map:=" + str(map_yaml)]
                if self.depth_enabled:
                    self._start("depth", "depth_perception.launch.py",
                                ["search_rgb:=" + str(self.search_enabled).lower()])
                    arguments.append("params:=" + str(package_root() / "config" / "nav2_depth.yaml"))
                self._start("navigation", "navigation.launch.py", arguments)
                if self.search_enabled:
                    self._start("search", "search_vision.launch.py")
            else:
                raise ValueError("未知模式")

    def snapshot(self) -> list[dict]:
        with self.lock:
            return [
                {"name": name, "pid": proc.pid, "running": proc.poll() is None,
                 "exit_code": proc.poll()}
                for name, proc in self.processes.items()
            ]

    def close(self):
        with self.lock:
            errors = []
            for name in ("search", "mapping", "navigation", "depth", "base"):
                try:
                    self._stop(name)
                except Exception as exc:
                    errors.append(str(exc))
            if errors:
                raise RuntimeError("; ".join(errors))
