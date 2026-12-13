"""当前桌面程序的版本号和提交号。"""

from __future__ import annotations

import subprocess
import sys
from pathlib import Path


def is_frozen() -> bool:
    return bool(getattr(sys, "frozen", False))


def git_short_sha() -> str | None:
    try:
        output = subprocess.check_output(
            ["git", "rev-parse", "--short", "HEAD"],
            cwd=Path(__file__).resolve().parent,
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=2,
        )
    except (OSError, subprocess.SubprocessError):
        return None
    sha = output.strip()
    return sha or None


def current_release() -> tuple[str, str]:
    """返回 (version, commit)。打包后用构建信息；源码运行时提交号回退到 git，否则是 dev。"""
    version = "dev"
    commit = "dev"
    try:
        from gimbal_hmi._build_info import COMMIT, VERSION

        version = (VERSION or "dev").strip() or "dev"
        commit = (COMMIT or "dev").strip() or "dev"
    except ImportError:
        pass
    if version == "dev" and commit == "dev":
        sha = git_short_sha()
        if sha:
            commit = sha
    return version, commit
