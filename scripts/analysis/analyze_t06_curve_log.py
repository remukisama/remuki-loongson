#!/usr/bin/env python3
"""Read-only cornering diagnostics for steering logs and board UDP telemetry."""

from __future__ import annotations

import argparse
import math
import re
import socket
import time
from collections import Counter, defaultdict
from contextlib import nullcontext
from dataclasses import dataclass, field
from ipaddress import IPv4Address
from pathlib import Path

# Keep generations separate. Old D0/D and current dRaw/dCmd use different limiters.
MARKER = re.compile(r"\[steer\]|\[T06\](?=\s+Raw:)|\bsteer,")
PAIR = re.compile(r"(?<![\w/])([A-Za-z]\w*)[:=]\s*([^\s,]+)")
MIN_TURNS = 10


@dataclass(frozen=True)
class Sample:
    schema: str
    error: float
    request: float
    command: float
    limit: float
    left_error: float
    right_error: float
    gyro_error: float
    offline: int
    imu: int
    cap: int | None


def parse_line(line: str) -> Sample | None:
    """Ignore unrelated data. Reject incomplete or ambiguous steering records."""
    marker = MARKER.search(line)
    if not marker:
        return None
    fields = {}
    for key, value in PAIR.findall(line[marker.end():]):
        if key in fields:
            raise ValueError("duplicate field")
        fields[key] = value

    def number(key: str) -> float:
        value = float(fields[key])
        if not math.isfinite(value):
            raise ValueError("non-finite field")
        return value

    if marker[0] == "[T06]":
        schema = "T06"
        wheel = re.search(r"\bSE:\s*([^\s/]+)/\s*([^\s|]+)", line)
        if not wheel:
            raise ValueError("missing T06 wheel errors")
        fields["seL"], fields["seR"] = wheel.groups()
        keys = "Raw Filt D0 D Max seL seR GErr OFF IMU Cap"
        number("DB")
    elif marker[0] == "[steer]" and "d0" in fields:
        schema = "legacy"
        keys = "raw filt d0 diff max eL eR ge off imu cap"
        number("curve")
    else:
        schema = "dev"
        keys = "raw err dRaw dCmd dLim seL seR ge off imu"
        # Require the last field of the current sender to detect truncated datagrams.
        number("rP2" if marker[0] == "steer," else "rl")

    raw, filtered, request, cmd, limit, left, right, gyro, off, imu, *flags = map(
        number, keys.split()
    )
    cap = flags[0] if flags else None
    if (not off.is_integer() or off < 0 or imu not in (0, 1)
            or cap not in (None, 0, 1) or limit < 0):
        raise ValueError("invalid status or limit")
    return Sample(schema, max(abs(raw), abs(filtered)), request, cmd, limit,
                  left, right, gyro, int(off), int(imu), int(cap) if cap is not None else None)


@dataclass
class Stats:
    samples: int = 0
    turns: int = 0
    events: Counter = field(default_factory=Counter)
    peak_offline: int = 0

    def add(self, row: Sample, turn_px: float):
        self.samples += 1
        if row.error < turn_px:
            return
        self.turns += 1
        self.peak_offline = max(self.peak_offline, row.offline)
        self.events["IMU 无效"] += not row.imu
        self.events["丢线计数 ≥35"] += row.offline >= 35
        self.events["单轮绝对误差 >0.20"] += max(abs(row.left_error), abs(row.right_error)) > 0.20
        self.events["IMU 有效且角速度误差 >20°/s"] += row.imu and abs(row.gyro_error) > 20
        # Older telemetry is rounded to 0.1. Its explicit cap flag is more reliable.
        if row.cap is not None:
            self.events["原始 Cap 标志"] += row.cap
        else:
            reduced = abs(row.request) - abs(row.command) > 0.08
            at_limit = row.limit > 0 and abs(abs(row.command) - row.limit) <= 0.0011
            self.events["差速缩小且触及动态上限"] += reduced and at_limit
            self.events["差速缩小但未确认触顶"] += reduced and not at_limit
        self.events["差速反向"] += row.request * row.command < 0

    def report(self, schema: str) -> list[str]:
        lines = [f"{schema}  有效 {self.samples}  转弯候选 {self.turns}"]
        if self.turns < MIN_TURNS:
            return lines + [f"转弯候选不足 {MIN_TURNS} 条，暂不判断。"]
        lines.append(f"  最大丢线计数 {self.peak_offline}")
        for label, count in self.events.items():
            lines.append(f"  {label}  {count}/{self.turns} ({count/self.turns:.1%})")
        if self.events["IMU 无效"]:
            lines.append("  检查 IMU 读取状态，无效帧不能用于评估角速度跟踪。")
        if self.events["丢线计数 ≥35"]:
            lines.append("  结合赛道元素核对丢线位置，检查图像有效性。")
        if self.events["差速缩小且触及动态上限"]:
            lines.append("  对照目标速度与 dLim，确认弯道所需差速是否超出当前上限。")
        if self.events["差速缩小但未确认触顶"] or self.events["差速反向"]:
            lines.append("  核对换向、变化率限制、死区及环岛保护，不能单靠差速缩小判断内轮限速。")
        if schema != "dev":
            lines.append("  历史格式按原始单位统计，仅供回放，不能套用当前参数。")
        return lines


class Analyzer:
    def __init__(self, turn_px=5.0):
        self.turn_px = turn_px
        self.stats = defaultdict(Stats)
        self.invalid = 0

    def consume(self, line: str) -> bool:
        try:
            row = parse_line(line)
        except (KeyError, ValueError):
            self.invalid += 1
            return False
        if row is None:
            return False
        self.stats[row.schema].add(row, self.turn_px)
        return True

    def report(self) -> str:
        lines = [f"损坏记录 {self.invalid}  转弯筛选阈值 {self.turn_px:g} px"]
        for schema, stats in sorted(self.stats.items()):
            lines.extend(stats.report(schema))
        if not self.stats:
            lines.append("未收到有效转向数据。请检查日志格式、调试输出开关及 UDP 目标地址。")
        return "\n".join(lines)


def receive(sock, analyzer, seconds, output=None, source=None):
    """Receive only. Use a fixed deadline even under continuous unrelated traffic."""
    end = time.monotonic() + seconds
    next_report = time.monotonic() + 5
    while True:
        now = time.monotonic()
        if now >= end:
            break
        if now >= next_report:
            print(analyzer.report(), flush=True)
            next_report = now + 5
        sock.settimeout(min(next_report, end) - now)
        try:
            data, address = sock.recvfrom(65535)
        except socket.timeout:
            continue
        if source and address[0] != source:
            continue
        for line in data.decode("utf-8", errors="replace").splitlines():
            if not line.startswith("steer,") or not analyzer.consume(line):
                continue
            if output is not None:
                output.write(line + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", type=Path, nargs="*", help="offline log files")
    parser.add_argument("--udp", type=IPv4Address, metavar="LOCAL_IP", help="local IPv4")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--source", type=IPv4Address, help="only accept packets from this board IPv4")
    parser.add_argument("--seconds", type=float, default=30)
    parser.add_argument("--save", type=Path, help="new log for valid UDP records")
    parser.add_argument("--turn-px", type=float, default=5)
    args = parser.parse_args()
    if bool(args.logs) == bool(args.udp):
        parser.error("choose either log files or --udp LOCAL_IP")
    if not args.udp and (args.save or args.source):
        parser.error("--save and --source require --udp")
    if not 1 <= args.port <= 65535 or not all(
        math.isfinite(x) and x > 0 for x in (args.seconds, args.turn_px)
    ):
        parser.error("invalid port, duration or turn threshold")
    analyzer = Analyzer(args.turn_px)
    try:
        if args.udp:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                sock.bind((str(args.udp), args.port))
                print(f"监听 {args.udp}:{args.port}，累计统计 {args.seconds:g} 秒", flush=True)
                with (args.save.open("x", encoding="utf-8") if args.save else nullcontext()) as out:
                    receive(sock, analyzer, args.seconds, out, str(args.source) if args.source else None)
        else:
            for path in args.logs:
                with path.open(encoding="utf-8", errors="replace") as stream:
                    for line in stream:
                        analyzer.consume(line)
    except KeyboardInterrupt:
        pass
    except OSError as exc:
        parser.error(str(exc))
    print(analyzer.report())
    return 0 if analyzer.stats else 1


if __name__ == "__main__":
    raise SystemExit(main())
