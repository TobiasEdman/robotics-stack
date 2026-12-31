# Let the tests run on a laptop without colcon: find ugv_theremin next to this package.
import sys
from pathlib import Path

try:
    import ugv_theremin  # noqa: F401  (installed, for example by colcon)
except ImportError:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "ugv_theremin"))
