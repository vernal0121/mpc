"""Make source-layout tests independent of the installed ROS workspace."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
