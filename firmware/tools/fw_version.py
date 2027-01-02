# SPDX-License-Identifier: MIT
"""Write the USB console version header, preserving its timestamp on no-op builds."""
from pathlib import Path
import re
import subprocess
import sys


def version():
    root = Path(__file__).resolve().parents[2]
    if not (root / ".git").exists():
        return "unknown"

    def git(*args):
        return subprocess.check_output(["git", *args], cwd=root, text=True).strip()

    try:
        dirty = bool(git("status", "--porcelain", "--untracked-files=no"))
        if not dirty:
            for tag in git("tag", "--points-at", "HEAD", "--sort=-version:refname").splitlines():
                if re.fullmatch(r"[0-9]+[.][0-9]+[.][0-9]+", tag) and len(tag) <= 32:
                    return tag
        # Use the committer's date so rebuilding a commit keeps the same ID.
        date, commit = git("log", "-1", "--format=%cs %h", "--abbrev=7").split()
        return date.replace("-", "") + "-" + commit + ("-dirty" if dirty else "")
    except (OSError, subprocess.CalledProcessError, ValueError):
        return "unknown"


if __name__ == "__main__":
    output = Path(sys.argv[1])
    header = f'#define RF2040_FW_VERSION "{version()}"\n'
    if not output.exists() or output.read_text() != header:
        output.write_text(header)
