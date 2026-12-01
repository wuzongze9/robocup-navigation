"""Start the source-tree terminal client without requiring a ROS install."""
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'robot_ws/src/robocup_navigation'))
from robocup_navigation.terminal_teleop import main
raise SystemExit(main())
