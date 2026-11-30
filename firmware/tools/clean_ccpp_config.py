"""清理 PlatformIO 生成的 .vscode/c_cpp_properties.json。

前提：**先**跑过一次 `pio project init --ide vscode` 或 `pio run`，
让 PlatformIO 自己把 libdeps（micro-ROS / Esp32McpwmMotor）写进配置。

本脚本只做 PlatformIO 没做好的两件事：
  1. 删掉磁盘上已不存在的 includePath 条目（ESP-IDF 3.3.12 升级后遗留，
     以及末尾那个空字符串）。这些会让 VS Code 的 Problems 面板刷
     "无法找到: ..." 告警。
  2. 统一格式、去掉空字符串。

用法（工程根目录）：
    python3 tools/clean_ccpp_config.py

注意：PlatformIO 会在 `pio run` / `pio project init` 时重新生成该文件，
所以每次它重新生成后重跑本脚本即可（脚本可重复执行）。
"""

import json
import os
import sys

PROJECT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG = os.path.join(PROJECT_DIR, ".vscode", "c_cpp_properties.json")


def main():
    if not os.path.isfile(CONFIG):
        sys.exit("找不到 %s，请先运行 `pio project init --ide vscode`" % CONFIG)

    with open(CONFIG, encoding="utf-8") as handle:
        raw = handle.read()

    # PlatformIO 会在 JSON 前写一段 // 注释头，得先跳过
    doc = json.loads(raw[raw.index("{"):])

    total_removed = 0
    for config in doc.get("configurations", []):
        cleaned, seen = [], set()
        for path in config.get("includePath", []):
            if not path or not isinstance(path, str):
                total_removed += 1
                continue
            path = path.rstrip("/") or "/"
            if path in seen:
                total_removed += 1
                continue
            if not os.path.isdir(path):
                print("移除不存在的目录: %s" % path)
                total_removed += 1
                continue
            seen.add(path)
            cleaned.append(path)
        config["includePath"] = cleaned

        browse = config.get("browse")
        if isinstance(browse, dict) and "path" in browse:
            browse["path"] = [p for p in browse["path"] if p in seen]

    with open(CONFIG, "w", encoding="utf-8") as handle:
        json.dump(doc, handle, indent=4, ensure_ascii=False)
        handle.write("\n")

    kept = len(doc["configurations"][0]["includePath"])
    print("已清理 %d 条，保留 %d 条 include 路径：%s" % (total_removed, kept, CONFIG))


if __name__ == "__main__":
    main()
