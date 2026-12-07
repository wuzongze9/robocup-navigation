"""YOLO subscriber and optional local speech process, owned by robocup_ws."""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import ExecuteProcess,OpaqueFunction,RegisterEventHandler,EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node


def _speech(context):
    # Reuse an existing speech consumer without editing its service or workspace.
    for path in Path("/proc").glob("[0-9]*/cmdline"):
        try:
            args=path.read_bytes().split(b"\0")
            if any(arg.endswith(b"/lib/hobot_tts/hobot_tts") for arg in args):
                return []
        except (OSError,PermissionError):
            continue
    model=Path("/opt/tros/humble/lib/hobot_tts/tts_model")
    if not model.is_dir():
        raise RuntimeError("找不到已安装的hobot_tts语音模型")
    return [ExecuteProcess(cmd=["bash","-c",
        "source /opt/tros/humble/setup.bash && exec ros2 run hobot_tts hobot_tts --ros-args -p playback_device:=pulse"],
        cwd=str(model),output="screen")]


def generate_launch_description():
    vision=Node(package="robocup_navigation",executable="search_vision",
                name="robocup_search_vision",output="screen",
                additional_env={"PYTHONDONTWRITEBYTECODE":"1","OPENBLAS_NUM_THREADS":"1","OMP_NUM_THREADS":"1"})
    return LaunchDescription([
        OpaqueFunction(function=_speech),
        RegisterEventHandler(OnProcessExit(target_action=vision,
            on_exit=[EmitEvent(event=Shutdown(reason="Search vision exited"))])),
        vision])
