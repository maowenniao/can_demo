"""写出 desktop-version.json。GitHub Actions 在编完 exe 之后调用。"""

from __future__ import annotations

import hashlib
import json
import os
from datetime import datetime, timezone
from pathlib import Path


def main() -> None:
    exe = Path(os.environ.get("GIMBAL_EXE", "dist/GimbalHMI.exe"))
    digest = hashlib.sha256(exe.read_bytes()).hexdigest()
    payload = {
        "version": os.environ["GIMBAL_VERSION"],
        "commit": os.environ["GIMBAL_COMMIT"],
        "published_at": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "exe_name": "GimbalHMI.exe",
        "exe_url": "https://github.com/maowenniao/can_demo/releases/download/desktop-latest/GimbalHMI.exe",
        "sha256": digest,
        "notes": "Windows 桌面程序。双击 GimbalHMI.exe 即可使用。",
    }
    out = Path(os.environ.get("GIMBAL_VERSION_JSON", "dist/desktop-version.json"))
    out.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    Path(os.environ.get("GIMBAL_SHA_TXT", "dist/SHA256.txt")).write_text(
        digest + "  GimbalHMI.exe\n", encoding="utf-8"
    )


if __name__ == "__main__":
    main()
