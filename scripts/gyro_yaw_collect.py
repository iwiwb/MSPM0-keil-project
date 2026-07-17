#!/usr/bin/env python3
"""采集 ICM20602 调试遥测并汇总量程、dt、I2C 与多圈闭合数据。"""

from __future__ import annotations

import argparse
import datetime as dt
import re
import sys
import time
from pathlib import Path

import serial
from serial.tools import list_ports

IMU_PREFIX = "IMU "
MOTION_COMMANDS = {"YAW", "YAW10", "BASE", "WHEEL"}


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--list", action="store_true", help="列出串口后退出")
    parser.add_argument("--port", help="串口，例如 COM6")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--duration", type=float, default=30.0, help="采集时长，秒")
    parser.add_argument(
        "--mode", type=int, choices=(0, 1, 2),
        help="0=legacy，1=no_z_accel，2=direct_z_yaw",
    )
    parser.add_argument("--no-reset", action="store_true", help="不清零诊断累计值")
    parser.add_argument("--command", action="append", default=[], help="采集前发送命令，可重复")
    parser.add_argument("--allow-motion", action="store_true", help="明确允许发送运动命令")
    parser.add_argument("--output", type=Path, help="原始日志输出路径")
    return parser.parse_args()


def list_serial_ports() -> None:
    ports = list(list_ports.comports())
    if not ports:
        print("未发现串口")
        return
    for port in ports:
        print(f"{port.device}\t{port.description}\t{port.hwid}")


def parse_telemetry(line: str) -> dict[str, int] | None:
    if not line.startswith(IMU_PREFIX):
        return None
    fields: dict[str, int] = {}
    for key, value, _denominator in re.findall(
        r"([a-z0-9]+)=(-?\d+)(?:/(-?\d+))?", line
    ):
        # 含斜杠的复合字段在下方单独处理。
        fields[key] = int(value)
    dt_match = re.search(r"\bdt=(-?\d+)/(-?\d+)", line)
    if dt_match:
        fields["dt_measured"] = int(dt_match.group(1))
        fields["dt_used"] = int(dt_match.group(2))
    i2c_match = re.search(r"\bi2c=(\d+)/(\d+)/(\d+)/(\d+)", line)
    if i2c_match:
        fields["i2c_complete"] = int(i2c_match.group(1))
        fields["i2c_reject"] = int(i2c_match.group(2))
        fields["i2c_error"] = int(i2c_match.group(3))
        fields["i2c_short"] = int(i2c_match.group(4))
    return fields


def send_command(port: serial.Serial, command: str) -> None:
    payload = command.strip().upper()
    if not payload:
        return
    port.write((payload + "\r\n").encode("ascii"))
    port.flush()
    print(f"> {payload}")
    time.sleep(0.15)


def command_can_move(command: str) -> bool:
    parts = command.strip().upper().split()
    if not parts or parts[0] not in MOTION_COMMANDS:
        return False
    if parts[0] == "BASE" and len(parts) >= 2:
        try:
            return int(parts[1]) != 0
        except ValueError:
            return True
    return True


def summarize(frames: list[dict[str, int]], elapsed: float, output: Path) -> None:
    if not frames:
        print(f"未收到 IMU 遥测，原始日志：{output}")
        return

    first = frames[0]
    last = frames[-1]
    max_raw = max(abs(frame.get("rawz", 0)) for frame in frames)
    max_gz = max(abs(frame.get("gz", 0)) for frame in frames)
    dt_values = [frame["dt_measured"] for frame in frames if "dt_measured" in frame]

    print("\n=== 采集摘要 ===")
    print(f"帧数={len(frames)} 采集时长={elapsed:.2f}s 日志={output}")
    print(f"mode={last.get('mode')} fs=±{last.get('fs')}°/s still={last.get('still')}")
    print(
        f"rawz峰值={max_raw} 设备累计峰值={last.get('maxz')} "
        f"饱和计数增量={last.get('clip', 0) - first.get('clip', 0)}"
    )
    print(f"校正后角速度峰值={max_gz / 1000.0:.3f}°/s")
    if dt_values:
        print(
            f"dt(us) min/avg/max={min(dt_values)}/"
            f"{sum(dt_values) / len(dt_values):.1f}/{max(dt_values)} "
            f"回退增量={last.get('bad', 0) - first.get('bad', 0)}"
        )
    print(
        "I2C complete/reject/error/short="
        f"{last.get('i2c_complete')}/{last.get('i2c_reject')}/"
        f"{last.get('i2c_error')}/{last.get('i2c_short')}"
    )
    print(
        f"累计角 deg: gyro={last.get('ga', 0) / 10.0:.1f} "
        f"mahony={last.get('ma', 0) / 10.0:.1f} "
        f"sensor={last.get('sy', 0) / 10.0:.1f} "
        f"app={last.get('ay', 0) / 10.0:.1f}"
    )

    if last.get("clip", 0) > first.get("clip", 0) or max_raw >= 32000:
        print("结论提示：检测到接近满量程的样本，当前量程峰值余量不足。")


def main() -> int:
    args = parse_args()
    if args.list:
        list_serial_ports()
        return 0
    if not args.port:
        print("错误：需要 --port，或使用 --list", file=sys.stderr)
        return 2
    if args.duration <= 0:
        print("错误：--duration 必须大于 0", file=sys.stderr)
        return 2

    motion_requested = any(command_can_move(command) for command in args.command)
    if motion_requested and not args.allow_motion:
        print("拒绝发送运动命令：确认车辆安全后显式添加 --allow-motion", file=sys.stderr)
        return 2

    timestamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    output = args.output or Path("logs") / f"gyro_yaw_{timestamp}.log"
    output.parent.mkdir(parents=True, exist_ok=True)

    frames: list[dict[str, int]] = []
    start = time.monotonic()
    port: serial.Serial | None = None
    try:
        port = serial.Serial(args.port, args.baud, timeout=0.2, write_timeout=1.0)
        time.sleep(0.3)
        port.reset_input_buffer()
        send_command(port, "TEL 1")
        if args.mode is not None:
            send_command(port, f"MODE {args.mode}")
        if not args.no_reset:
            send_command(port, "RESET")
        for command in args.command:
            send_command(port, command)

        start = time.monotonic()
        with output.open("w", encoding="utf-8", newline="\n") as log_file:
            while time.monotonic() - start < args.duration:
                raw = port.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="replace").strip()
                wall_time = dt.datetime.now().isoformat(timespec="milliseconds")
                log_file.write(f"{wall_time} {line}\n")
                parsed = parse_telemetry(line)
                if parsed is not None:
                    frames.append(parsed)
                    print(line)
    except KeyboardInterrupt:
        print("\n用户中断采集")
    except serial.SerialException as exc:
        print(f"串口错误：{exc}", file=sys.stderr)
        return 1
    finally:
        if motion_requested:
            try:
                if port is None:
                    port = serial.Serial(args.port, args.baud, timeout=0.2,
                                         write_timeout=0.5)
                elif not port.is_open:
                    port.open()
                send_command(port, "ESTOP")
            except serial.SerialException:
                print("警告：ESTOP 发送失败，请立即断开电机电源", file=sys.stderr)
        if port is not None and port.is_open:
            port.close()

    summarize(frames, time.monotonic() - start, output)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
