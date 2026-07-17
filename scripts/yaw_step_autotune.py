#!/usr/bin/env python3
"""通过 UART 自动比较 yaw 阶跃配置，并输出分段指标与 CSV。"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import re
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from statistics import mean

import serial

PAIR_RE = re.compile(r"(\w+)=(-?\d+)")


PROFILES: dict[str, list[str]] = {
    # 不下发调参命令，用于验证固化后的编译期默认值。
    "defaults": [],
    # 当前工作区参数，用于复现“硬制动 + 小碎步”。
    "baseline": [
        "PIDY 120 2 300", "OUTY 200", "MINY 8", "DBY 5", "REY 10 2",
        "IZONEY 120", "ILIMY 80", "ZONEY 180", "RECY 15", "RAMPY 150",
        "CAPY 18 14", "ABY 1 120 2", "FFS 30",
    ],
    # 只关闭接近区硬清零，用于验证分段回正是否由 ABY 引起。
    "no-brake": [
        "PIDY 120 2 300", "OUTY 200", "MINY 8", "DBY 5", "REY 10 2",
        "IZONEY 120", "ILIMY 80", "ZONEY 180", "RECY 15", "RAMPY 150",
        "CAPY 18 14", "ABY 0 120 2", "FFS 30",
    ],
    # 保守候选：关闭硬制动、减小斜坡和前馈、关闭积分残留。
    "smooth": [
        "PIDY 120 0 180", "OUTY 160", "MINY 10", "DBY 12", "REY 25 2",
        "IZONEY 120", "ILIMY 0", "ZONEY 180", "RECY 16", "RAMPY 80",
        "CAPY 12 20", "ABY 0 120 2", "FFS 16",
    ],
    "smooth-fast": [
        "PIDY 130 0 200", "OUTY 180", "MINY 10", "DBY 12", "REY 25 2",
        "IZONEY 120", "ILIMY 0", "ZONEY 180", "RECY 18", "RAMPY 100",
        "CAPY 14 18", "ABY 0 120 2", "FFS 18",
    ],
    "smooth-damped": [
        "PIDY 120 0 240", "OUTY 180", "MINY 10", "DBY 12", "REY 25 2",
        "IZONEY 120", "ILIMY 0", "ZONEY 180", "RECY 16", "RAMPY 100",
        "CAPY 14 18", "ABY 0 120 2", "FFS 16",
    ],
    "damped-ff20": [
        "PIDY 120 0 240", "OUTY 180", "MINY 10", "DBY 12", "REY 25 2",
        "IZONEY 120", "ILIMY 0", "ZONEY 180", "RECY 16", "RAMPY 100",
        "CAPY 14 18", "ABY 0 120 2", "FFS 20",
    ],
    "damped-ff24": [
        "PIDY 120 0 240", "OUTY 180", "MINY 10", "DBY 12", "REY 25 2",
        "IZONEY 120", "ILIMY 0", "ZONEY 180", "RECY 16", "RAMPY 100",
        "CAPY 14 18", "ABY 0 120 2", "FFS 24",
    ],
    "damped-cap-mid": [
        "PIDY 120 0 240", "OUTY 180", "MINY 10", "DBY 12", "REY 25 2",
        "IZONEY 120", "ILIMY 0", "ZONEY 180", "RECY 16", "RAMPY 100",
        "CAPY 16 16", "ABY 0 120 2", "FFS 16",
    ],
    "damped-cap-fast": [
        "PIDY 120 0 240", "OUTY 180", "MINY 10", "DBY 12", "REY 25 2",
        "IZONEY 120", "ILIMY 0", "ZONEY 180", "RECY 16", "RAMPY 100",
        "CAPY 18 14", "ABY 0 120 2", "FFS 16",
    ],
    "cap-mid-ramp130": [
        "PIDY 120 0 240", "OUTY 180", "MINY 10", "DBY 12", "REY 25 2",
        "IZONEY 120", "ILIMY 0", "ZONEY 180", "RECY 16", "RAMPY 130",
        "CAPY 16 16", "ABY 0 120 2", "FFS 16",
    ],
    "cap-mid-ramp160": [
        "PIDY 120 0 240", "OUTY 180", "MINY 10", "DBY 12", "REY 25 2",
        "IZONEY 120", "ILIMY 0", "ZONEY 180", "RECY 16", "RAMPY 160",
        "CAPY 16 16", "ABY 0 120 2", "FFS 16",
    ],
}


@dataclass
class SegmentResult:
    profile: str
    target: int
    samples: list[dict[str, int]]
    metrics: dict[str, float | int | None]


_COMPACT_FIELDS = [
    "seq", "t", "estop", "en", "att", "tgt", "ct", "yaw", "err", "ce",
    "derr", "boost", "abrk", "st", "cap", "turn", "wl", "wr", "ls", "rs",
    "l", "r", "lp", "rp", "ff", "seq2",
]
_PENDING_FRAMES: dict[int, dict[str, int]] = {}
_FIELD_ALIASES = {
    "q": "seq", "es": "estop", "at": "att", "tg": "tgt", "y": "yaw",
    "e": "err", "u": "turn", "de": "derr", "bo": "boost",
    "ab": "abrk", "cp": "cap",
}


def parse_tel(line: str) -> dict[str, int] | None:
    """解析紧凑单行 T；同时兼容早期 TEL/DBG 双行格式。"""
    if line.startswith("T,"):
        parts = line.split(",")
        if len(parts) != len(_COMPACT_FIELDS) + 1:
            return None
        try:
            record = {key: int(value) for key, value in zip(_COMPACT_FIELDS, parts[1:])}
        except ValueError:
            return None
        if record["seq"] != record.pop("seq2"):
            return None
        return record

    if not (line.startswith("TEL ") or line.startswith("DBG ")):
        return None

    raw = {key: int(value) for key, value in PAIR_RE.findall(line)}
    values = {_FIELD_ALIASES.get(key, key): value for key, value in raw.items()}
    seq = values.get("seq")
    if seq is None:
        return None

    frame = _PENDING_FRAMES.setdefault(seq, {})
    frame.update(values)
    required = {
        "seq", "t", "estop", "att", "tgt", "ct", "yaw", "err", "ce",
        "derr", "boost", "abrk", "turn", "wl", "wr", "ls", "rs", "l",
        "r", "lp", "rp", "ff",
    }
    if required.issubset(frame):
        complete = dict(frame)
        _PENDING_FRAMES.pop(seq, None)
        return complete

    if len(_PENDING_FRAMES) > 24:
        for old_seq in sorted(_PENDING_FRAMES)[:-12]:
            _PENDING_FRAMES.pop(old_seq, None)
    return None


def send(ser: serial.Serial, command: str, verbose: bool = True) -> None:
    ser.write((command + "\r\n").encode("ascii"))
    ser.flush()
    if verbose:
        print(f">>> {command}", flush=True)


def collect(
    ser: serial.Serial,
    duration: float,
    trace: bool = False,
    abort_on_estop: bool = True,
) -> list[dict[str, int]]:
    records: list[dict[str, int]] = []
    deadline = time.monotonic() + duration
    while time.monotonic() < deadline:
        raw = ser.readline()
        if not raw:
            continue
        line = raw.decode("ascii", errors="replace").strip()
        tel = parse_tel(line)
        if tel is None:
            if trace and line:
                print(line, flush=True)
            continue
        records.append(tel)
        if trace:
            print(
                "TRACE "
                f"t={tel.get('t')} tgt={tel.get('tgt')} yaw={tel.get('yaw')} "
                f"err={tel.get('err')} ce={tel.get('ce')} derr={tel.get('derr')} "
                f"abrk={tel.get('abrk')} boost={tel.get('boost')} turn={tel.get('turn')} "
                f"wl={tel.get('wl')} wr={tel.get('wr')} l={tel.get('l')} r={tel.get('r')} "
                f"lp={tel.get('lp')} rp={tel.get('rp')}",
                flush=True,
            )
        if abort_on_estop and tel.get("estop", 0):
            raise RuntimeError("检测到 ESTOP，终止自动测试")
    return records


def wait_attitude(ser: serial.Serial, timeout: float) -> None:
    print("等待姿态有效 att=1...", flush=True)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        records = collect(ser, 0.5, abort_on_estop=False)
        if any(item.get("att") == 1 and item.get("estop") == 0
               for item in records):
            print("姿态已就绪。", flush=True)
            return
    raise TimeoutError(f"{timeout:.0f}s 内未看到 att=1")


def count_fragmented(records: list[dict[str, int]], err_threshold: int = 12) -> int:
    """统计目标外仍出现“有输出→零输出→再有输出”的次数。"""
    active = [abs(item.get("err", 0)) > err_threshold for item in records]
    moving = [item.get("turn", 0) != 0 for item in records]
    count = 0
    saw_output = False
    zero_gap = False
    for is_active, has_output in zip(active, moving):
        if not is_active:
            continue
        if has_output:
            if saw_output and zero_gap:
                count += 1
            saw_output = True
            zero_gap = False
        elif saw_output:
            zero_gap = True
    return count


def analyze(profile: str, target: int, records: list[dict[str, int]]) -> SegmentResult:
    valid = [item for item in records if item.get("att") == 1 and item.get("tgt") == target]
    start_index = next(
        (index for index, item in enumerate(valid)
         if abs(item.get("ce", 0)) > 10 or item.get("turn", 0) != 0),
        0,
    )
    valid = valid[start_index:]
    if len(valid) < 3:
        metrics = {"n": len(valid), "score": 1e9}
        return SegmentResult(profile, target, valid, metrics)

    t0 = valid[0]["t"]
    initial_err = abs(valid[0].get("err", 0))
    tail_count = min(5, max(3, len(valid) // 3))
    tail = valid[-tail_count:]
    final_error = abs(mean(item.get("err", 0) for item in tail))
    first_300 = [item for item in valid if item["t"] - t0 <= 300]
    peak_turn_300 = max((abs(item.get("turn", 0)) for item in first_300), default=0)
    hard_brakes = sum(item.get("abrk", 0) != 0 for item in valid)
    fragmented = count_fragmented(valid)

    overshoot = 0
    if valid[0].get("err", 0) != 0:
        initial_sign = 1 if valid[0]["err"] > 0 else -1
        overshoot = max(
            (abs(item["err"]) for item in valid if item.get("err", 0) * initial_sign < 0),
            default=0,
        )

    t90 = next(
        (
            item["t"] - t0
            for item in valid
            if initial_err == 0 or abs(item.get("err", 0)) <= max(10, initial_err // 10)
        ),
        None,
    )
    settle = None
    for index in range(max(0, len(valid) - 2)):
        window = valid[index:index + 3]
        if all(abs(item.get("err", 0)) <= 25 for item in window):
            settle = window[0]["t"] - t0
            break

    pwm_steps = []
    for previous, current in zip(valid, valid[1:]):
        pwm_steps.append(abs(current.get("lp", 0) - previous.get("lp", 0)))
        pwm_steps.append(abs(current.get("rp", 0) - previous.get("rp", 0)))
    max_pwm_step = max(pwm_steps, default=0)

    settle_penalty = (settle if settle is not None else 8000) / 100.0
    score = (
        final_error * 2.0
        + overshoot
        + settle_penalty
        + fragmented * 25.0
        + hard_brakes * 4.0
        + max_pwm_step * 0.5
    )
    metrics = {
        "n": len(valid),
        "final_error_deg10": round(final_error, 1),
        "overshoot_deg10": overshoot,
        "t90_ms": t90,
        "settle_ms": settle,
        "peak_turn_300_rpm": peak_turn_300,
        "hard_brake_samples": hard_brakes,
        "fragmented_count": fragmented,
        "max_pwm_step": max_pwm_step,
        "score": round(score, 1),
    }
    return SegmentResult(profile, target, valid, metrics)


def save_csv(path: Path, results: list[SegmentResult]) -> None:
    fields: set[str] = set()
    for result in results:
        for record in result.samples:
            fields.update(record)
    ordered = ["profile", "segment_target"] + sorted(fields)
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=ordered)
        writer.writeheader()
        for result in results:
            for record in result.samples:
                writer.writerow({"profile": result.profile, "segment_target": result.target, **record})


def parse_targets(text: str) -> list[int]:
    return [int(item.strip()) for item in text.split(",") if item.strip()]


def main() -> int:
    parser = argparse.ArgumentParser(description="MSPM0 yaw 阶跃自动调参")
    parser.add_argument("--port", default="COM19")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--profiles", default="baseline,no-brake,smooth")
    parser.add_argument("--targets", default="0,450,900,0")
    parser.add_argument("--hold", type=float, default=4.0)
    parser.add_argument("--ready-timeout", type=float, default=60.0)
    parser.add_argument("--trace", action="store_true")
    parser.add_argument("--output-dir", default="artifacts/yaw_tuning")
    args = parser.parse_args()

    profile_names = [item.strip() for item in args.profiles.split(",") if item.strip()]
    unknown = [item for item in profile_names if item not in PROFILES]
    if unknown:
        parser.error(f"未知 profile: {', '.join(unknown)}")
    targets = parse_targets(args.targets)
    if not targets:
        parser.error("--targets 不能为空")

    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = output_dir / f"yaw_step_{stamp}.csv"
    results: list[SegmentResult] = []

    try:
        with serial.Serial(args.port, args.baud, timeout=0.15, write_timeout=1.0) as ser:
            print(f"打开 {args.port} @ {args.baud}", flush=True)
            time.sleep(0.4)
            ser.reset_input_buffer()
            send(ser, "TEL 1")
            send(ser, "CLR")
            wait_attitude(ser, args.ready_timeout)

            for profile_name in profile_names:
                print(f"\n=== PROFILE {profile_name} ===", flush=True)
                send(ser, "CLR")
                collect(ser, 0.2)
                for command in PROFILES[profile_name]:
                    send(ser, command, verbose=False)
                    collect(ser, 0.08)
                send(ser, "BASE 0")
                send(ser, f"YAW10 {targets[0]}")
                collect(ser, min(2.0, args.hold), trace=args.trace)

                for target in targets[1:]:
                    print(f"STEP -> {target / 10:.1f} deg", flush=True)
                    send(ser, f"YAW10 {target}")
                    records = collect(ser, args.hold, trace=args.trace)
                    result = analyze(profile_name, target, records)
                    results.append(result)
                    print("METRIC " + " ".join(f"{k}={v}" for k, v in result.metrics.items()))

                send(ser, "STOP")
                collect(ser, 0.4)

            send(ser, "STOP")
    except (KeyboardInterrupt, Exception) as exc:
        # with 块会先关闭原串口；重新打开一次发送锁存急停。
        try:
            if "ser" in locals() and ser.is_open:
                send(ser, "ESTOP")
            else:
                with serial.Serial(args.port, args.baud, timeout=0.2,
                                   write_timeout=1.0) as stop_ser:
                    send(stop_ser, "ESTOP")
                    time.sleep(0.1)
        except Exception:
            pass
        print(f"测试终止: {exc}", file=sys.stderr)
        if isinstance(exc, KeyboardInterrupt):
            return 130
        return 1

    save_csv(csv_path, results)
    profile_scores: dict[str, list[float]] = {}
    for result in results:
        profile_scores.setdefault(result.profile, []).append(float(result.metrics.get("score", 1e9)))
    ranking = sorted((mean(scores), name) for name, scores in profile_scores.items())

    print(f"\nCSV: {csv_path}")
    print("PROFILE RANKING（仅作参考，最终以肉眼连续性为准）")
    for score, name in ranking:
        print(f"  {name}: mean_score={score:.1f}")
    if ranking:
        print(f"建议先人工复核: {ranking[0][1]}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
