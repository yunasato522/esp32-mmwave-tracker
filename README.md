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

> 接线前请断电。LD2450 使用 5V 供电（发射瞬间峰值电流约 120~200 mA，建议使用供电稳定的 USB 线或独立电源）；其 UART IO 为 3.3V TTL 电平，可直接与 ESP32-C3 GPIO 连接，TX/RX 需要交叉连接。

## 系统架构

### 模式一：ESP32 独立运行（Wi-Fi + FreeRTOS + LittleFS，推荐）

```mermaid
flowchart LR
    A[LD2450] -->|UART 256000 baud| B["ESP32-C3 (FreeRTOS 双任务)"]
    B -->|HTTP :80 LittleFS + WS :8765| C[手机/电脑浏览器]
```

### 模式二：USB 串口桥接 / 无硬件模拟

```mermaid
flowchart LR
    A[LD2450] -->|256000 baud| B[ESP32-C3]
    B -->|USB 串口 115200 baud| C[Python 串口桥接]
    C -->|WebSocket :8765| D[浏览器仪表盘]
```

## 目录结构

```text
esp32-mmwave-tracker/
├─ firmware/                       # PlatformIO 固件
│  ├─ platformio.ini
│  ├─ lib/
│  │  ├─ ld2450_parser/            # LD2450 环形缓冲协议解析模块（纯 C++）
│  │  └─ target_tracker/           # 固件端 EMA 平滑、短时保持与槽位接续模块
│  ├─ src/main.cpp                 # ESP32-C3 串口采集、跟踪与离线诊断入口
│  └─ test/test_ld2450_and_tracker/# Unity 单元测试（协议同步、边界与跟踪）
├─ simulator/
│  ├─ serial_bridge.py             # 真实硬件串口桥接（默认透传固件跟踪结果）
│  ├─ radar_server.py              # 模拟数据 WebSocket 服务
│  └─ radar_simulator.py           # 模拟目标生成器
├─ dashboard/index.html            # Web 雷达仪表盘
├─ docs/                           # 架构说明与项目图片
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

### 2. 配置 Wi-Fi（可选）并上传固件与网页文件系统

如需连接路由器（STA 模式），复制 `firmware/include/wifi_config.example.h` 为 `firmware/include/wifi_config.h`（已加入 `.gitignore`）并填写 `WIFI_STA_SSID` 和 `WIFI_STA_PASSWORD`。
若不配置或连接超时，ESP32 会自动回退为热点模式（SoftAP：`ESP32-Radar` / `radar1234`）。

```powershell
cd firmware
pio run --target upload
pio run --target uploadfs
cd ..
```

### 3. 直接通过浏览器访问（脱离电脑）

- **热点模式（默认）**：连接 Wi-Fi `ESP32-Radar`（密码 `radar1234`），浏览器访问 `http://192.168.4.1/`。
- **路由器模式（STA）**：查看串口输出的局域网 IP，或直接访问 `http://mmwave-radar.local/`。
- **设备状态与双向控制接口**：
  - `GET /api/status`：查看 Wi-Fi RSSI、堆内存、WebSocket 客户端数、雷达离线状态与解析帧统计。
  - `GET /api/radar/version`：通过 GPIO5 下发 `0x00A0` 指令读取 LD2450 固件版本。
  - `POST /api/radar/mode?mode=single|multi`：切换单目标（`0x0080`）/ 多目标（`0x0090`）模式。
  - `POST /api/radar/zone?type=0|1|2&x1=...&y1=...&x2=...&y2=...`：配置 LD2450 芯片端区域过滤/屏蔽区（`0x00C2`），并在雷达图上实时叠加虚线区域。

### 4. 可选：USB 串口桥接模式

如果你仍想通过 USB 串口调试或使用本地 `dashboard/index.html`：

```powershell
python .\simulator\serial_bridge.py
```

程序会自动选择最可能的 ESP32 串口。电脑连接多个串口设备时，可手动指定：

```powershell
python .\simulator\serial_bridge.py --port COM15
```

然后使用浏览器打开 `dashboard/index.html`。页面显示“已连接”后即可查看实时目标。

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

跟踪与滤波算法默认运行在 ESP32 固件端（`firmware/lib/target_tracker/target_tracker.h`）：

| 参数 | 默认值 | 位置 | 作用 |
| --- | ---: | --- | --- |
| `smoothing_alpha` | `0.65f` | `target_tracker.h` | 越大越跟手，越小越平滑 |
| `hold_timeout_ms` | `1000` | `target_tracker.h` | 目标短暂丢失后的保留时间（ms） |
| `sensor_offline_timeout_ms` | `1000` | `target_tracker.h` | 雷达无有效帧超时判定离线（ms） |
| `maxTrailPoints` | `40` | `dashboard/index.html` | 网页中每个目标的轨迹点数量 |

### 固件单元测试

固件解析与跟踪模块完全解耦 Arduino API，可脱离硬件运行 Unity 单元测试（安装 MinGW/GCC 后使用 PlatformIO `native` 环境）：

```powershell
cd firmware
pio test -e native
```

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

> 设计并实现基于 ESP32-C3 与 HLK-LD2450 的独立式毫米波雷达目标追踪设备：采用 FreeRTOS 双任务与无阻塞队列解耦 256000 bps 高速 UART 实时采集与网络服务；编写脱离硬件依赖的环形缓冲协议解析器、双向指令编解码器（版本查询、单/多目标切换、芯片端区域屏蔽）及固件端 EMA 平滑/短时保持/槽位接续算法，并配套 14 项 Unity 单元测试；通过 LittleFS 托管 Web Canvas 仪表盘并结合 WebSocket 与 REST API 实现脱离 PC 的实时可视化与远程控制。

## 后续计划

- 增加数据录制与轨迹回放
- 完善多目标交叉运动时的轨迹关联
- 支持多矩形区域（Zone 1~3）与越界事件推送

## License

[MIT](LICENSE)
