import argparse
import math
import queue
import re
import threading
import time

try:
    import serial
except ImportError:  # pragma: no cover
    serial = None

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation


RTLSN_PATTERN = re.compile(r"RTLSN\s+L(?P<local>\d+)\([^)]*\)\s+E\s+(?P<edges>.+)")
EDGE_PATTERN = re.compile(r"(?P<a>\d+)-(?P<b>\d+):(?P<d>-?\d+(?:\.\d+)?)")


class MatrixState:
    def __init__(self, num_nodes: int):
        self.num_nodes = num_nodes
        self.edges = {}
        self.last_line = ""
        self.last_update = 0.0

    def update_from_line(self, line: str) -> bool:
        match = RTLSN_PATTERN.search(line)
        if not match:
            return False

        updated = False
        edges_text = match.group("edges")
        now = time.time()

        for edge_match in EDGE_PATTERN.finditer(edges_text):
            a = int(edge_match.group("a"))
            b = int(edge_match.group("b"))
            distance = float(edge_match.group("d"))
            if a == b:
                continue
            if a < 0 or b < 0 or a >= self.num_nodes or b >= self.num_nodes:
                continue
            key = (min(a, b), max(a, b))
            self.edges[key] = (distance, now)
            updated = True

        if updated:
            self.last_line = line.strip()
            self.last_update = now

        return updated


def parse_args():
    parser = argparse.ArgumentParser(
        description="读取 RTLSN 串口输出并实时显示 Anchor 网络距离矩阵。"
    )
    parser.add_argument("--port", required=True, help="串口号，例如 COM5")
    parser.add_argument("--baud", type=int, default=115200, help="串口波特率，默认 115200")
    parser.add_argument("--num-anchors", type=int, default=4, help="Anchor 数量，默认 4")
    parser.add_argument("--timeout", type=float, default=0.2, help="串口超时秒数，默认 0.2")
    parser.add_argument(
        "--edge-timeout",
        type=float,
        default=10.0,
        help="边在图上保留的秒数，超过视为过期，默认 10 秒",
    )
    parser.add_argument(
        "--layout-radius",
        type=float,
        default=1.0,
        help="圆形布局半径，默认 1.0",
    )
    parser.add_argument(
        "--title",
        default="RTLS Network Visualizer",
        help="窗口标题",
    )
    parser.add_argument(
        "--show-raw",
        action="store_true",
        help="终端同步打印原始串口行",
    )
    return parser.parse_args()


def build_circle_layout(num_nodes: int, radius: float):
    positions = {}
    for i in range(num_nodes):
        angle = (2.0 * math.pi * i) / max(num_nodes, 1)
        positions[i] = (radius * math.cos(angle), radius * math.sin(angle))
    return positions


def serial_reader(port, baud, timeout, output_queue, show_raw):
    ser = serial.Serial(port=port, baudrate=baud, timeout=timeout)
    try:
        while True:
            raw = ser.readline()
            if not raw:
                continue
            try:
                line = raw.decode("utf-8", errors="ignore").strip()
            except Exception:
                continue
            if not line:
                continue
            if show_raw:
                print(line)
            output_queue.put(line)
    finally:
        ser.close()


def main():
    args = parse_args()

    if serial is None:
        raise SystemExit("缺少 pyserial，请先执行: pip install pyserial")

    q = queue.Queue()
    state = MatrixState(args.num_anchors)
    positions = build_circle_layout(args.num_anchors, args.layout_radius)

    reader = threading.Thread(
        target=serial_reader,
        args=(args.port, args.baud, args.timeout, q, args.show_raw),
        daemon=True,
    )
    reader.start()

    fig, ax = plt.subplots(figsize=(8, 8))
    fig.canvas.manager.set_window_title(args.title)

    def draw(_frame_index):
        while True:
            try:
                line = q.get_nowait()
            except queue.Empty:
                break
            state.update_from_line(line)

        ax.clear()
        ax.set_title(args.title)
        ax.set_aspect("equal")
        ax.axis("off")

        now = time.time()

        for idx, (x, y) in positions.items():
            ax.scatter([x], [y], s=500, color="#1f77b4", zorder=3)
            ax.text(x, y, f"A{idx}", ha="center", va="center", color="white", fontsize=12, zorder=4)

        for (a, b), (distance, ts) in sorted(state.edges.items()):
            if now - ts > args.edge_timeout:
                continue

            x1, y1 = positions[a]
            x2, y2 = positions[b]
            age = now - ts
            alpha = max(0.25, 1.0 - age / max(args.edge_timeout, 0.1))

            ax.plot([x1, x2], [y1, y2], color="#444444", linewidth=2, alpha=alpha, zorder=1)

            mx = (x1 + x2) / 2.0
            my = (y1 + y2) / 2.0
            ax.text(
                mx,
                my,
                f"{a}-{b}\n{distance:.3f}m",
                ha="center",
                va="center",
                fontsize=9,
                bbox={"boxstyle": "round,pad=0.25", "facecolor": "white", "alpha": 0.75, "edgecolor": "#bbbbbb"},
                zorder=2,
            )

        status_lines = [
            f"Anchor 数量: {args.num_anchors}",
            f"活跃边: {sum(1 for _, (_, ts) in state.edges.items() if now - ts <= args.edge_timeout)}",
            f"最后更新: {time.strftime('%H:%M:%S', time.localtime(state.last_update)) if state.last_update else '--:--:--'}",
        ]

        if state.last_line:
            status_lines.append(state.last_line[:120])

        ax.text(
            0.02,
            0.02,
            "\n".join(status_lines),
            transform=ax.transAxes,
            fontsize=10,
            va="bottom",
            ha="left",
            bbox={"boxstyle": "round,pad=0.3", "facecolor": "#f5f5f5", "edgecolor": "#cccccc"},
        )

    anim = FuncAnimation(fig, draw, interval=200, cache_frame_data=False)
    fig._rtls_anim = anim
    plt.show()


if __name__ == "__main__":
    main()
