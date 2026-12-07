# PlatformIO post-script: stamps FW_SHA / FW_DATE into the project sources only
# (projenv), so the framework is not rebuilt when they change.
# FW_SHA  = git short SHA (+ "-dirty" with uncommitted tracked changes), or "unknown".
# FW_DATE = the commit date (UTC), so a commit always rebuilds to the same image.
# ponytail: commit date, not wall-clock build time; a dirty build carries its
# base commit's date. Use wall-clock if per-build stamps ever matter.
import os
import subprocess

Import("env", "projenv")


def git(*args):
    try:
        return subprocess.check_output(["git", *args], cwd=env["PROJECT_DIR"], text=True,
                                       stderr=subprocess.DEVNULL,
                                       env=dict(os.environ, TZ="UTC")).strip()
    except Exception:
        return ""


sha = git("rev-parse", "--short=7", "HEAD") or "unknown"
date = git("log", "-1", "--date=format-local:%Y-%m-%dT%H:%M:%SZ", "--format=%cd") or "unknown"
if sha != "unknown" and git("status", "--porcelain", "--untracked-files=no"):
    sha += "-dirty"

projenv.Append(CPPDEFINES=[("FW_SHA", env.StringifyMacro(sha)),
                           ("FW_DATE", env.StringifyMacro(date))])
