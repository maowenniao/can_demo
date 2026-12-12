#pragma once

// 给人看的固件版本。提交号由编译时注入；宿主测试或取不到 git 时用 unknown。
#ifndef FW_VERSION
#define FW_VERSION "2026.12.12"
#endif

#ifndef FW_COMMIT
#define FW_COMMIT "unknown"
#endif
