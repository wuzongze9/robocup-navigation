"""Run the source checkout without installing it into the host Python."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "robot_ws" / "src" / "robocup_navigation"))
from robocup_navigation.server import main

if __name__ == "__main__":
    main()
