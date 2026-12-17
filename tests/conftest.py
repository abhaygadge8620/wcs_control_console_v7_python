import sys
from pathlib import Path

# Allow `import wcs_hmi...` when pytest is invoked from repo root or elsewhere.
REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))
