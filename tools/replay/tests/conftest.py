import sys
from pathlib import Path

# The tools are plain scripts in tools/replay, not an installed package.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
