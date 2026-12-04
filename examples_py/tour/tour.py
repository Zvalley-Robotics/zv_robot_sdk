#!/usr/bin/env python3
"""从 Python 启动 SDK 导览。"""

from pathlib import Path
import sys

SDK_ROOT = Path(__file__).resolve().parents[2]


def main() -> int:
    sys.path.append(str(SDK_ROOT / "libs/python"))

    import zv_robot_sdk_python as sdk

    return sdk._run_tour_example(sys.argv[1:], str(SDK_ROOT / "examples/config"))


if __name__ == "__main__":
    raise SystemExit(main())
