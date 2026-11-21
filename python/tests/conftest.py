import sys
from pathlib import Path

# Make `import vtvl` work when pytest is run from the python/ directory.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
