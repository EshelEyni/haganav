"""Put tools/ on sys.path so tests can `import mapgen`."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
