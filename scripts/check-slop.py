#!/usr/bin/env python3
"""Run the code quality checks of the pcb-viewer-rust checkout beside this one on this checkout."""

import runpy
import stat
import sys
from pathlib import Path

HERE = Path(__file__).absolute()
for part in reversed((HERE, *HERE.parents)):
    entry = part.lstat()
    if stat.S_ISLNK(entry.st_mode) or getattr(entry, "st_file_attributes", 0) & stat.FILE_ATTRIBUTE_REPARSE_POINT:
        sys.exit(f"Redirected workspace at {part}.")
ROOT = HERE.resolve(strict=True).parents[1]
SCRIPT = ROOT.parent / "pcb-viewer-rust" / "scripts" / "check-slop.py"
if not SCRIPT.is_file():
    sys.exit(f"{SCRIPT} is missing. Clone pcb-viewer-rust next to {ROOT.name}.")
if SCRIPT.resolve(strict=True) != SCRIPT:
    sys.exit(f"Redirected workspace or viewer runner at {HERE} or {SCRIPT}.")
runpy.run_path(str(SCRIPT), init_globals={"WORKSPACE": ROOT}, run_name="__main__")
