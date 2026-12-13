# 系统架构

## 数据链路

```text
HLK-LD2450
  │  UART / 256000 baud / 二进制帧
  ▼
ESP32-C3 Super Mini (FreeRTOS 双任务)
  ├─ Task 1: radar_acquire (优先级 3)
  │    环形缓冲解帧、EMA 平滑、1s 保持、槽位接续、离线诊断
  │    ──► xQueueOverwrite(len=1) 无阻塞传递最新快照
  └─ Task 2: network_srv (优先级 1)
       LittleFS HTTP (:80) + /api/status + WebSocket (:8765)
  ▼
手机 / 电脑浏览器 (index.html)
  Canvas 雷达图、速度标签、历史轨迹、雷达离线状态提示
```

> 兼容保留 USB 串口输出（115200 baud）与 `simulator/serial_bridge.py`，方便开发调试。

## 模块职责

### ESP32 固件

- 从 GPIO4（RX）和 GPIO5（TX）连接 LD2450，并将 `Serial1` RX 缓冲区扩大至 1024 字节防止高波特率溢出。
- `lib/ld2450_parser`：基于 128 字节环形缓冲区执行 `AA FF 03 00` 帧头与 `55 CC` 帧尾同步；尾校验失败时仅滑出 1 字节，避免丢失缓冲区内嵌的下一帧帧头；同时对原码解码结果执行 6 米量程合法性过滤并记录帧统计。
- `lib/target_tracker`：在 MCU 端完成 EMA 坐标/速度平滑（`0.65`）、1 秒短时保持（兼容 `uint32_t` 时间戳回绕）、单目标槽位接续，以及 1 秒无帧离线超时检测。
- `src/main.cpp`：按有效帧驱动输出，写入 USB CDC 前检查 `Serial.availableForWrite()` 避免宿主机未连接时阻塞采集循环。

### Python 串口桥接

- 自动发现串口，也支持 `--port` 手动指定。
- 将 ESP32 输出的文本帧转换成统一 JSON 数据，默认透传固件端已平滑和保持的结果（避免双重平滑；如需兼容旧固件可通过 `--smoothing-alpha` / `--hold-seconds` 开启上位机侧跟踪）。
- 识别固件上报的 `Sensor offline` 状态并及时清空网页目标，避免显示过期数据。
- 通过 WebSocket 向一个或多个浏览器客户端广播最新数据。

### Web 仪表盘

- 使用 HTML5 Canvas 绘制 6 米半圆雷达视图。
- 显示连接状态、目标数量、目标编号和速度。
- 保存最近 40 个坐标点并绘制运动轨迹。
- WebSocket 断开后每 2 秒自动重连。

## 数据格式

```json
{
  "timestamp_ms": 1796040000000,
  "targets": [
    {
      "id": 1,
      "x_mm": 197,
      "y_mm": 263,
      "speed_cm_s": -12,
      "resolution_mm": 320
    }
  ]
}
```

## 设计取舍

- 网页独立于 ESP32 托管，便于快速调试和展示。
- 0.65 的平滑系数用于在抖动抑制与跟手性之间取得平衡。
- 1 秒保留窗口用于容忍短暂漏检，但不会长期显示过期目标。
- LD2450 的目标编号是槽位而非永久身份；当前仅对明确的单目标槽位切换做接续。

## 当前限制

- 网页区域配置当前开放 Zone 1（协议层已支持 LD2450 全部 3 个矩形区域）。
- 暂未实现跨帧的完整多人身份识别。
- 暂未提供数据持久化、回放和告警功能。
