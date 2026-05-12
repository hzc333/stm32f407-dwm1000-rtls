#!/usr/bin/env python3
"""
Read UWB distance lines from UART and summarize the bias at a known distance.

Expected firmware line format:
    TAG0:3.25m

The default reference distance is fixed to 0.5 m for your current calibration step.
"""

from __future__ import annotations

import argparse
import csv
import re
import statistics
import sys
import time
from dataclasses import dataclass
from pathlib import Path

try:
    import serial
except ImportError as exc:  # pragma: no cover - runtime dependency check
    raise SystemExit(
        "Missing dependency: pyserial\n"
        "Install with: pip install pyserial"
    ) from exc


DEFAULT_TRUE_DISTANCE_M = 0.5
DISTANCE_LINE_RE = re.compile(r"TAG(?P<tag>\d+):\s*(?P<distance>-?\d+(?:\.\d+)?)m")
DW1000_DTU_SECONDS = 1.0 / (499.2e6 * 128.0)
SPEED_OF_LIGHT_M_S = 299_702_547.0
DW1000_DTU_METERS = DW1000_DTU_SECONDS * SPEED_OF_LIGHT_M_S


@dataclass
class Sample:
    timestamp_s: float
    tag_index: int
    distance_m: float
    raw_line: str


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Capture UWB distance samples from UART and summarize the calibration bias."
    )
    parser.add_argument("--port", required=True, help="Serial port, for example COM5")
    parser.add_argument("--baud", type=int, default=115200, help="UART baud rate")
    parser.add_argument(
        "--true-distance",
        type=float,
        default=DEFAULT_TRUE_DISTANCE_M,
        help="Known ground-truth distance in meters. Default: 0.5",
    )
    parser.add_argument(
        "--samples",
        type=int,
        default=200,
        help="Number of valid distance samples to collect",
    )
    parser.add_argument(
        "--tag",
        type=int,
        default=None,
        help="Only keep one tag index. Example: 0",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=1.0,
        help="Serial read timeout in seconds",
    )
    parser.add_argument(
        "--csv",
        type=Path,
        default=None,
        help="Optional CSV output path. Default: auto-generated under tools/uwb_calibration/captures",
    )
    parser.add_argument(
        "--current-ant-dly",
        type=int,
        default=None,
        help="Current TX_ANT_DLY/RX_ANT_DLY value used in firmware, for recommendation output",
    )
    return parser.parse_args()


def parse_sample(line: str) -> Sample | None:
    match = DISTANCE_LINE_RE.search(line)
    if not match:
        return None

    return Sample(
        timestamp_s=time.time(),
        tag_index=int(match.group("tag")),
        distance_m=float(match.group("distance")),
        raw_line=line.strip(),
    )


def default_csv_path() -> Path:
    captures_dir = Path(__file__).resolve().parent / "captures"
    captures_dir.mkdir(parents=True, exist_ok=True)
    timestamp = time.strftime("%Y%m%d_%H%M%S")
    return captures_dir / f"distance_capture_{timestamp}.csv"


def write_csv(path: Path, samples: list[Sample]) -> None:
    with path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow(["timestamp_s", "tag_index", "distance_m", "raw_line"])
        for sample in samples:
            writer.writerow(
                [
                    f"{sample.timestamp_s:.6f}",
                    sample.tag_index,
                    f"{sample.distance_m:.6f}",
                    sample.raw_line,
                ]
            )


def recommend_ant_dly_adjustment(
    bias_m: float, current_ant_dly: int | None
) -> tuple[str, int | None]:
    # The sign relation can vary with platform and firmware details.
    # Keep the recommendation conservative: suggest two trial directions.
    estimated_counts = round(abs(bias_m) / DW1000_DTU_METERS)

    if estimated_counts <= 0:
        estimated_counts = 1

    if estimated_counts < 8:
        step = 8
    elif estimated_counts < 16:
        step = 16
    elif estimated_counts < 32:
        step = 32
    else:
        step = min(64, estimated_counts)

    if abs(bias_m) < 0.02:
        return (
            "当前偏差已经较小，先不要急着改 ANT_DLY，建议再测 1.0 m 和 2.0 m 做交叉验证。",
            None,
        )

    if current_ant_dly is None:
        return (
            "建议先以 16~32 为步长做双向试探：\n"
            f"- 方案 A：当前 ANT_DLY 增加 {step}\n"
            f"- 方案 B：当前 ANT_DLY 减少 {step}\n"
            "比较哪一组让均值更接近真实距离，再继续细调。",
            None,
        )

    plus_value = current_ant_dly + step
    minus_value = current_ant_dly - step
    return (
        "建议下一轮做双向试探，因为不同板卡和现有时间戳链路下，偏差方向不能只靠理论符号判断：\n"
        f"- 方案 A：TX_ANT_DLY = RX_ANT_DLY = {plus_value}\n"
        f"- 方案 B：TX_ANT_DLY = RX_ANT_DLY = {minus_value}\n"
        "保持其他参数不变，重新烧录后再跑同样的 0.5 m 测试，选择误差更小的一组继续微调。",
        step,
    )


def print_summary(
    samples: list[Sample], true_distance_m: float, current_ant_dly: int | None
) -> None:
    values = [sample.distance_m for sample in samples]
    mean_val = statistics.mean(values)
    median_val = statistics.median(values)
    std_val = statistics.stdev(values) if len(values) > 1 else 0.0
    min_val = min(values)
    max_val = max(values)
    bias = mean_val - true_distance_m
    abs_bias = abs(bias)
    tof_equivalent_counts = bias / DW1000_DTU_METERS
    recommendation, suggested_step = recommend_ant_dly_adjustment(
        bias, current_ant_dly
    )

    print()
    print("Calibration summary")
    print("-------------------")
    print(f"Samples              : {len(samples)}")
    print(f"Ground truth         : {true_distance_m:.4f} m")
    print(f"Mean measured        : {mean_val:.4f} m")
    print(f"Median measured      : {median_val:.4f} m")
    print(f"Std dev              : {std_val:.4f} m")
    print(f"Min / Max            : {min_val:.4f} m / {max_val:.4f} m")
    print(f"Bias                 : {bias:+.4f} m")
    print(f"Absolute bias        : {abs_bias:.4f} m")
    print(f"TOF equiv. shift     : {tof_equivalent_counts:+.1f} DW1000 counts")
    if current_ant_dly is not None:
        print(f"Current ANT_DLY      : {current_ant_dly}")
    if suggested_step is not None:
        print(f"Suggested trial step : {suggested_step}")
    print()
    print("Adjustment suggestion")
    print("---------------------")
    print(recommendation)


def main() -> int:
    args = parse_args()
    csv_path = args.csv if args.csv is not None else default_csv_path()
    samples: list[Sample] = []

    print(f"Opening serial port {args.port} @ {args.baud} baud")
    print(f"Target valid samples: {args.samples}")
    print(f"Ground-truth distance: {args.true_distance:.4f} m")
    if args.tag is not None:
        print(f"Filtering tag index: TAG{args.tag}")
    print("Waiting for UART data...")

    with serial.Serial(args.port, args.baud, timeout=args.timeout) as ser:
        while len(samples) < args.samples:
            raw = ser.readline()
            if not raw:
                continue

            try:
                line = raw.decode("utf-8", errors="ignore").strip()
            except UnicodeDecodeError:
                continue

            sample = parse_sample(line)
            if sample is None:
                continue

            if args.tag is not None and sample.tag_index != args.tag:
                continue

            samples.append(sample)
            print(
                f"[{len(samples):03d}/{args.samples}] "
                f"TAG{sample.tag_index}: {sample.distance_m:.4f} m"
            )

    write_csv(csv_path, samples)
    print_summary(samples, args.true_distance, args.current_ant_dly)
    print(f"Saved CSV: {csv_path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
