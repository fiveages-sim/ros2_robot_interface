#!/usr/bin/env python3
"""Render/check ``API_INDEX.generated.md`` from the package AST.

Usage:
    python scripts/gen_api_index.py           # write the file
    python scripts/gen_api_index.py --check   # fail if stale (used by tests)
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ros2_robot_interface.api_index import main  # noqa: E402

if __name__ == "__main__":
    raise SystemExit(main())
