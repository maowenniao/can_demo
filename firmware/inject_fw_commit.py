# 在编译前把当前 git 短 SHA 写进 FW_COMMIT。取不到 git 时用 unknown。
# -DFW_COMMIT="abc" 让宏展开成 C 字符串字面量 abc，值里不能再带引号。
# JSON 两侧的引号由 fw_identity_json() 补上，不要写进这个宏。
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

commit = "".join(ch for ch in commit if ch.isalnum()) or "unknown"
env.Append(BUILD_FLAGS=[f'-DFW_COMMIT=\\"{commit}\\"'])
