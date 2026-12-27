"""Resolve existing libraries without installing or modifying their packages."""
import sys
from pathlib import Path

SOURCE = Path(__file__).resolve().parents[2]
ROOT = SOURCE

def legacy_path():
    sys.dont_write_bytecode = True
    # No experiments directory or second source checkout is added to sys.path.

