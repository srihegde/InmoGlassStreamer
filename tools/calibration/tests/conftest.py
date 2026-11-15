import sys
from pathlib import Path

# The tools are plain scripts, not an installed package: calibrate.py's folder and tools/replay's
# (streamwire.py, calibration_json.py, h264.py).
TOOLS = Path(__file__).resolve().parents[2]
for folder in (TOOLS / "replay", TOOLS / "calibration", Path(__file__).resolve().parent):
    sys.path.insert(0, str(folder))
