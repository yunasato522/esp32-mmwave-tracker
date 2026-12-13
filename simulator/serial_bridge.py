"""Bridge ESP32 serial output to the browser dashboard over WebSocket."""

import argparse
import asyncio
import json
import re
import time

import serial
from serial.tools import list_ports
from websockets.asyncio.server import serve
from websockets.exceptions import ConnectionClosed


TARGET_PATTERN = re.compile(
    r"Target\s+(?P<id>\d+):\s*"
    r"X=(?P<x>-?\d+)\s+mm,\s*"
    r"Y=(?P<y>-?\d+)\s+mm,\s*"
    r"speed=(?P<speed>-?\d+)\s+cm/s,\s*"
    r"resolution=(?P<resolution>\d+)\s+mm"
)

# Smoothing, target hold, and slot continuity now run on the ESP32 firmware.
# Keep host-side defaults as pass-through to avoid double-smoothing/double-hold;
# override via --smoothing-alpha / --hold-seconds only for legacy firmware.
DEFAULT_HOLD_SECONDS = 0.0
DEFAULT_SMOOTHING_ALPHA = 1.0
SMOOTHED_FIELDS = ("x_mm", "y_mm", "speed_cm_s")


def detect_serial_port():
    """Return the most likely ESP32 serial port."""
    ports = list(list_ports.comports())

    if not ports:
        raise RuntimeError("没有检测到串口，请检查 USB 数据线和 ESP32 连接。")

    preferred_keywords = (
        "USB",
        "CH340",
        "CP210",
        "JTAG",
        "Serial",
        "UART",
    )

    preferred = [
        port
        for port in ports
        if any(
            keyword.lower() in (port.description or "").lower()
            for keyword in preferred_keywords
        )
    ]

    if len(preferred) == 1:
        return preferred[0].device

    if len(ports) == 1:
        return ports[0].device

    port_list = "\n".join(
        f"  {port.device}: {port.description}" for port in ports
    )
    raise RuntimeError(
        "检测到多个串口，请使用 --port 指定 ESP32 的端口：\n"
        f"{port_list}"
    )


def parse_target_line(line):
    """Convert one ESP32 target line into dashboard target data."""
    match = TARGET_PATTERN.fullmatch(line)

    if match is None:
        return None

    values = match.groupdict()
    return {
        "id": int(values["id"]),
        "x_mm": int(values["x"]),
        "y_mm": int(values["y"]),
        "speed_cm_s": int(values["speed"]),
        "resolution_mm": int(values["resolution"]),
    }


class SerialRadarBridge:
    def __init__(
        self,
        smoothing_alpha=DEFAULT_SMOOTHING_ALPHA,
        hold_seconds=DEFAULT_HOLD_SECONDS,
    ):
        self.clients = set()
        self.tracked_targets = {}
        self.smoothing_alpha = smoothing_alpha
        self.hold_seconds = hold_seconds
        self.latest_message = json.dumps(
            {"timestamp_ms": int(time.time() * 1000), "targets": []}
        )

    async def websocket_handler(self, websocket):
        self.clients.add(websocket)
        print(f"网页已连接，当前连接数：{len(self.clients)}")

        try:
            await websocket.send(self.latest_message)
            await websocket.wait_closed()
        finally:
            self.clients.discard(websocket)
            print(f"网页已断开，当前连接数：{len(self.clients)}")

    async def broadcast(self, targets):
        self.latest_message = json.dumps(
            {
                "timestamp_ms": int(time.time() * 1000),
                "targets": targets,
            },
            ensure_ascii=False,
        )

        disconnected = []

        for websocket in tuple(self.clients):
            try:
                await websocket.send(self.latest_message)
            except ConnectionClosed:
                disconnected.append(websocket)

        for websocket in disconnected:
            self.clients.discard(websocket)

    async def publish_targets(self, detected_targets):
        """Smooth detections and briefly retain targets across missed frames."""
        if self.smoothing_alpha >= 1.0 and self.hold_seconds <= 0.0:
            self.tracked_targets.clear()
            visible_targets = sorted(
                detected_targets, key=lambda target: target["id"]
            )
            await self.broadcast(visible_targets)
            return

        # Legacy host-side tracking fallback when --smoothing-alpha / --hold-seconds are set.
        now = time.monotonic()

        detected_target_ids = {target["id"] for target in detected_targets}
        new_target_ids = detected_target_ids - self.tracked_targets.keys()
        missing_target_ids = self.tracked_targets.keys() - detected_target_ids

        if (
            len(detected_targets) == 1
            and len(new_target_ids) == 1
            and len(missing_target_ids) == 1
        ):
            new_target_id = next(iter(new_target_ids))
            missing_target_id = next(iter(missing_target_ids))
            self.tracked_targets[new_target_id] = self.tracked_targets.pop(
                missing_target_id
            )

        for detected_target in detected_targets:
            target_id = detected_target["id"]
            previous_state = self.tracked_targets.get(target_id)
            smoothed_target = detected_target.copy()

            if previous_state is not None:
                previous_target = previous_state["target"]

                for field in SMOOTHED_FIELDS:
                    smoothed_target[field] = round(
                        self.smoothing_alpha * detected_target[field]
                        + (1 - self.smoothing_alpha) * previous_target[field]
                    )

            self.tracked_targets[target_id] = {
                "target": smoothed_target,
                "last_seen": now,
            }

        expired_target_ids = [
            target_id
            for target_id, state in self.tracked_targets.items()
            if now - state["last_seen"] > self.hold_seconds
        ]

        for target_id in expired_target_ids:
            del self.tracked_targets[target_id]

        visible_targets = [
            state["target"]
            for _, state in sorted(self.tracked_targets.items())
        ]
        await self.broadcast(visible_targets)

    async def read_serial(self, serial_port):
        current_targets = []

        while True:
            raw_line = await asyncio.to_thread(serial_port.readline)
            line = raw_line.decode("utf-8", errors="replace").strip()

            if not line:
                if current_targets:
                    await self.publish_targets(current_targets)
                    print(
                        f"收到 {len(current_targets)} 个目标："
                        + ", ".join(
                            f"#{target['id']} "
                            f"({target['x_mm']}, {target['y_mm']}) mm"
                            for target in current_targets
                        )
                    )
                    current_targets = []
                elif self.tracked_targets:
                    await self.publish_targets([])
                continue

            if line == "No target":
                current_targets = []
                await self.publish_targets([])
                continue

            if line.startswith("Sensor offline"):
                current_targets = []
                self.tracked_targets.clear()
                print(f"警告：{line}")
                await self.broadcast([])
                continue

            target = parse_target_line(line)
            if target is not None:
                current_targets.append(target)


def parse_arguments():
    parser = argparse.ArgumentParser(
        description="将 ESP32 雷达串口数据转发到网页雷达图。"
    )
    parser.add_argument(
        "--port",
        help="ESP32 串口，例如 COM15；不填写时自动检测。",
    )
    parser.add_argument(
        "--baud",
        type=int,
        default=115200,
        help="ESP32 调试串口波特率，默认 115200。",
    )
    parser.add_argument(
        "--ws-port",
        type=int,
        default=8765,
        help="网页 WebSocket 端口，默认 8765。",
    )
    parser.add_argument(
        "--smoothing-alpha",
        type=float,
        default=DEFAULT_SMOOTHING_ALPHA,
        help="上位机平滑系数（默认 1.0，由 ESP32 固件端完成平滑）。",
    )
    parser.add_argument(
        "--hold-seconds",
        type=float,
        default=DEFAULT_HOLD_SECONDS,
        help="上位机目标保持秒数（默认 0.0，由 ESP32 固件端完成短时保持）。",
    )
    return parser.parse_args()


async def run(args):
    port = args.port or detect_serial_port()
    bridge = SerialRadarBridge(
        smoothing_alpha=args.smoothing_alpha,
        hold_seconds=args.hold_seconds,
    )

    try:
        serial_port = serial.Serial(
            port=port,
            baudrate=args.baud,
            timeout=1,
        )
    except serial.SerialException as error:
        raise RuntimeError(
            f"无法打开 {port}。请先关闭 PlatformIO 串口监视器。\n{error}"
        ) from error

    print(f"已打开 ESP32 串口：{port} @ {args.baud}")

    try:
        async with serve(
            bridge.websocket_handler,
            "localhost",
            args.ws_port,
        ):
            print(
                "真实雷达 WebSocket 服务已启动："
                f"ws://localhost:{args.ws_port}"
            )
            print("现在打开 dashboard/index.html，按 Ctrl + C 停止。")
            await bridge.read_serial(serial_port)
    finally:
        serial_port.close()


def main():
    args = parse_arguments()

    try:
        asyncio.run(run(args))
    except KeyboardInterrupt:
        print("\n串口桥接服务已停止。")
    except RuntimeError as error:
        print(f"启动失败：{error}")
        raise SystemExit(1) from error


if __name__ == "__main__":
    main()
