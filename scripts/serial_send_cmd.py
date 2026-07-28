#!/usr/bin/env python3
"""向调试 UART 发送一条或多条 ASCII 命令。"""

import argparse
import time

import serial


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="COM19")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("command", nargs="+")
    args = parser.parse_args()

    with serial.Serial(args.port, args.baud, timeout=0.2, write_timeout=1.0) as ser:
        for command in args.command:
            ser.write((command + "\r\n").encode("ascii"))
            ser.flush()
            print(f">>> {command}")
            time.sleep(0.1)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
