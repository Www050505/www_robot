"""把构建临时目录从 /tmp 改到工程内的大容量目录。

问题现象
--------
编译到生成 firmware.bin 时，esptool 报：

    [PYI-...:ERROR] Failed to extract libpython3.13.so.1.0:
    decompression resulted in return code -1!
    *** [.pio/build/.../firmware.bin] Error 255

同时伴随：

    ENOSPC: no space left on device

根因
----
本机 `/tmp` 是大小只有 10 MB 的 tmpfs，而 esptool 5.4.0 是 PyInstaller
打包的单文件程序，启动时需要把约 30 MB 的 libpython 解压到临时目录。
工程盘和系统盘实际还有充足空间，清工程缓存没有意义。

修复
----
在构建开始前创建 `.pio/tmp`，并把 TMPDIR/TMP/TEMP 指向它；esptool 等
子进程会继承这些环境变量。必须是 `pre:` 阶段执行，保证在链接和
firmware.bin 生成之前生效。
"""

Import("env")  # noqa: F821  (SCons 注入)

import os
import tempfile
from pathlib import Path

try:
    project_dir = Path(env.subst("$PROJECT_DIR"))
except Exception:
    project_dir = Path.cwd()

tmp_dir = project_dir / ".pio" / "tmp"
tmp_dir.mkdir(parents=True, exist_ok=True)

tmp_path = str(tmp_dir)
for key in ("TMPDIR", "TMP", "TEMP"):
    os.environ[key] = tmp_path

# 当前 PlatformIO 进程里若已导入 tempfile，也同步更新缓存值。
tempfile.tempdir = tmp_path
