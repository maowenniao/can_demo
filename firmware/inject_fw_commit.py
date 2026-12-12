# 在编译前把当前 git 短 SHA 写进 FW_COMMIT。取不到 git 时用 unknown。
Import("env")

import subprocess

commit = "unknown"
try:
    commit = subprocess.check_output(
        ["git", "rev-parse", "--short", "HEAD"],
        cwd=env["PROJECT_DIR"],
        stderr=subprocess.DEVNULL,
        text=True,
    ).strip() or "unknown"
except (OSError, subprocess.CalledProcessError):
    commit = "unknown"

env.Append(BUILD_FLAGS=[f'-DFW_COMMIT=\\"{commit}\\"'])
