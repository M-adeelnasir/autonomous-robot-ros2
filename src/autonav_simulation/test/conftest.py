# Lets the tests import the algorithm files directly. They need neither ROS nor Webots.

import sys
from pathlib import Path

PACKAGE = Path(__file__).resolve().parents[1]
for folder in ("estimation", "localization", "mapping"):
    sys.path.insert(0, str(PACKAGE / folder))
