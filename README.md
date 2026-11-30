# ESP32 毫米波雷达目标追踪

基于 **ESP32-C3 Super Mini** 与 **HLK-LD2450** 的实时多人目标追踪与 Web 可视化系统。ESP32 解析雷达串口数据，Python 通过 WebSocket 转发目标坐标，浏览器绘制目标位置、速度和运动轨迹。

![实时雷达仪表盘](docs/images/dashboard-live.png)

## 项目亮点

- 解析 LD2450 二进制数据帧，最多同时显示 3 个目标
- 以 10 Hz 输出目标 X/Y 坐标、速度和距离分辨率
- Python 串口桥接自动识别 ESP32 端口，并实时推送 WebSocket 数据
- Canvas 雷达仪表盘显示目标位置、速度与历史轨迹
- 使用指数移动平均降低坐标抖动，同时兼顾响应速度
- 目标短暂丢失时保留约 1 秒，减少点位闪烁
- 处理 LD2450 重新分配目标槽位导致的单目标重复显示
- 同时提供模拟数据模式，无硬件也能演示网页功能

## 硬件与接线

| LD2450 | ESP32-C3 Super Mini | 说明 |
| --- | --- | --- |
| 5V | 5V | 雷达供电 |
| GND | GND | 必须共地 |
| TX | GPIO4 | ESP32 串口 RX |
| RX | GPIO5 | ESP32 串口 TX |

> 接线前请断电。LD2450 使用 5V 供电；TX/RX 需要交叉连接。

## 系统架构

```mermaid
flowchart LR
    A[LD2450] -->|256000 baud| B[ESP32-C3]
    B -->|USB 串口 115200 baud| C[Python 串口桥接]
    C -->|WebSocket :8765| D[浏览器仪表盘]
```

## 目录结构

```text
esp32-mmwave-tracker/
├─ firmware/               # PlatformIO 固件
│  ├─ platformio.ini
│  └─ src/main.cpp
├─ simulator/
│  ├─ serial_bridge.py     # 真实硬件串口桥接
│  ├─ radar_server.py      # 模拟数据 WebSocket 服务
│  └─ radar_simulator.py   # 模拟目标生成器
├─ dashboard/index.html    # Web 雷达仪表盘
├─ docs/                   # 架构说明与项目图片
└─ requirements.txt
```

## 快速开始

### 1. 安装依赖

需要 Python 3.10+、PlatformIO 和一根支持数据传输的 USB 线。

```powershell
git clone https://github.com/yunasato522/esp32-mmwave-tracker.git
cd esp32-mmwave-tracker
python -m pip install -r requirements.txt
```

### 2. 编译并上传固件

```powershell
cd firmware
pio run --target upload
cd ..
```

### 3. 启动真实雷达串口桥接

```powershell
python .\simulator\serial_bridge.py
```

程序会自动选择最可能的 ESP32 串口。电脑连接多个串口设备时，可手动指定：

```powershell
python .\simulator\serial_bridge.py --port COM15
```

### 4. 打开仪表盘

使用浏览器打开 `dashboard/index.html`。页面显示“已连接”后即可查看实时目标。

> 运行桥接程序时不要同时打开 PlatformIO Serial Monitor，否则串口会被占用。也不要同时运行 `radar_server.py`，两个服务会争用 8765 端口。

## 无硬件演示

启动模拟 WebSocket 服务：

```powershell
python .\simulator\radar_server.py
```

然后打开 `dashboard/index.html`，页面会显示 3 个模拟运动目标。

## 数据示例

ESP32 输出：

```text
Target 1: X=197 mm, Y=263 mm, speed=-12 cm/s, resolution=320 mm
```

桥接程序发送给网页的 JSON：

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

## 参数调节

可在 `simulator/serial_bridge.py` 中调节：

| 参数 | 当前值 | 作用 |
| --- | ---: | --- |
| `SMOOTHING_ALPHA` | `0.65` | 越大越跟手，越小越平滑 |
| `TARGET_HOLD_SECONDS` | `1.0` | 目标短暂丢失后的保留时间 |
| `maxTrailPoints` | `40` | 网页中每个目标的轨迹点数量 |

## 常见问题

- **提示无法打开串口**：关闭 PlatformIO Serial Monitor，再重启桥接程序。
- **提示 8765 端口被占用**：关闭正在运行的 `radar_server.py` 或其他桥接进程。
- **网页一直显示连接中**：确认串口桥接仍在运行，然后刷新页面。
- **检测不到串口**：检查 USB 线是否支持数据传输，并在设备管理器中确认端口。
- **目标位置方向相反**：检查雷达安装方向；坐标原点位于雷达位置。

## 技术栈

- C++ / Arduino / PlatformIO
- ESP32-C3 UART
- Python / asyncio / pyserial / websockets
- HTML5 Canvas / JavaScript / WebSocket

## 简历描述参考

> 设计并实现基于 ESP32-C3 与 LD2450 的毫米波雷达目标追踪系统，完成二进制串口协议解析、Python 异步 WebSocket 数据桥接及 Canvas 实时可视化；通过指数移动平均、目标短时保留和槽位接续策略降低坐标抖动、丢帧闪烁及重复目标问题。

## 后续计划

- 增加自定义监测区域与越界提醒
- 将仪表盘部署到 ESP32 Flash，实现脱离电脑访问
- 增加数据录制与轨迹回放
- 完善多目标交叉运动时的轨迹关联

## License

[MIT](LICENSE)
