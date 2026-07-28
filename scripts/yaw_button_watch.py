#!/usr/bin/env python3
"""加载候选参数，监听物理按键触发的 yaw 阶跃并自动分析。"""

from __future__ import annotations

import argparse
import datetime as dt
import sys
import time
from pathlib import Path

import serial

from yaw_step_autotune import PROFILES, SegmentResult, analyze, collect, save_csv, send, wait_attitude


def split_button_segments(profile: str, records: list[dict[str, int]]) -> list[SegmentResult]:
    results: list[SegmentResult] = []
    segment: list[dict[str, int]] = []
    current_target: int | None = None

    for record in records:
        if record.get("en", 0) == 0 or record.get("att", 0) == 0:
            continue
        target = record.get("tgt", 0)
        if current_target is None:
            current_target = target
        elif target != current_target:
            if segment:
                results.append(analyze(profile, current_target, segment))
            current_target = target
            segment = []
        segment.append(record)

    if current_target is not None and segment:
        results.append(analyze(profile, current_target, segment))
    return results


def main() -> int:
    parser = argparse.ArgumentParser(description="监听物理按键 yaw 阶跃")
    parser.add_argument("--port", default="COM19")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--profile", default="smooth-damped", choices=sorted(PROFILES))
    parser.add_argument("--duration", type=float, default=30.0)
    parser.add_argument("--ready-timeout", type=float, default=15.0)
    parser.add_argument("--trace", action="store_true")
    parser.add_argument("--output-dir", default="artifacts/yaw_tuning")
    args = parser.parse_args()

    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = output_dir / f"yaw_button_{stamp}.csv"

    try:
        with serial.Serial(args.port, args.baud, timeout=0.15, write_timeout=1.0) as ser:
            time.sleep(0.3)
            ser.reset_input_buffer()
            send(ser, "TEL 1")
            send(ser, "CLR")
            wait_attitude(ser, args.ready_timeout)
            for command in PROFILES[args.profile]:
                send(ser, command, verbose=False)
                collect(ser, 0.08)
            send(ser, "CLR")
            collect(ser, 0.3)

            print(
                f"已加载 {args.profile}。请在 {args.duration:.0f} 秒内按物理按键，"
                "建议每次到位后再按下一次。",
                flush=True,
            )
            records = collect(ser, args.duration, trace=args.trace)
            send(ser, "STOP")
            collect(ser, 0.3)
    except (KeyboardInterrupt, Exception) as exc:
        try:
            with serial.Serial(args.port, args.baud, timeout=0.2,
                               write_timeout=1.0) as stop_ser:
                send(stop_ser, "ESTOP")
                time.sleep(0.1)
        except Exception:
            pass
        print(f"监听终止: {exc}", file=sys.stderr)
        return 130 if isinstance(exc, KeyboardInterrupt) else 1

    results = split_button_segments(args.profile, records)
    if not results:
        print("未检测到按键触发的有效 yaw 阶跃。")
        return 2

    save_csv(csv_path, results)
    print(f"CSV: {csv_path}")
    for index, result in enumerate(results, 1):
        metrics = " ".join(f"{key}={value}" for key, value in result.metrics.items())
        print(f"BUTTON_STEP {index} target={result.target} {metrics}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
