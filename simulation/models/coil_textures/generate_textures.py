#!/usr/bin/env python3
"""Convenience wrapper — delegates to scripts/generate_coil_textures.py."""

import subprocess
import sys
from pathlib import Path

scripts_dir = Path(__file__).resolve().parent.parent.parent.parent / "scripts"
sys.exit(subprocess.call([sys.executable, str(scripts_dir / "generate_coil_textures.py")] + sys.argv[1:]))
