#!/usr/bin/env python3
"""LEAP Hand visualization and control-test entry point."""
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src/analysis"))
from leap_hand import main
if __name__ == "__main__":
    main()
