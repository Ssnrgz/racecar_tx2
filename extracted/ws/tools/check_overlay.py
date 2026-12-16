#!/usr/bin/env python3
"""Report package prefixes without launching hardware or communicating with sensors."""
import sys
from pathlib import Path
from racecar_bringup.package_sources import verify_workspace

if __name__ == '__main__':
    verify_workspace(Path(sys.argv[1]), verbose=True)
