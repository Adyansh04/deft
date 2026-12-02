"""The Piper's checks of the simulator's helpers on its own files: sim/ on sys.path."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[5] / 'sim'))
