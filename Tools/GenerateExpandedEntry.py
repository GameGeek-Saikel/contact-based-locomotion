#!/usr/bin/env python3
"""Regenerate Demo/Assets/AiExpandedAssets/UAL_Expanded.glb and its _RM variant."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from expanded_entry.export import main

if __name__ == '__main__':
    main()
