"""`py -B tools/touch_trace ...` (a directory run) or `py -B -m touch_trace ...`
from tools/: both land here. A directory run has no package context, so the
parent directory goes on sys.path first."""
import sys
from pathlib import Path

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
    from touch_trace.cli import main
else:
    from .cli import main

sys.exit(main())
