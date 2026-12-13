#include <Arduino.h>
#include <ESPmDNS.h>
#include <LittleFS.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <WiFi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#if __has_include("wifi_config.h")
#include "wifi_config.h"
#else
#include "wifi_config.example.h"
#endif

#include "ld2450_command.h"
#include "ld2450_parser.h"
#include "radar_json.h"
#include "target_tracker.h"

namespace {

constexpr int RADAR_RX_PIN = 4;
constexpr int RADAR_TX_PIN = 5;
constexpr uint32_t RADAR_BAUD = 256000;
constexpr size_t RADAR_RX_BUFFER_SIZE = 1024;

constexpr uint16_t HTTP_PORT = 80;
constexpr uint16_t WS_PORT = 8765;

// Avoid blocking USB CDC writes when no host terminal is attached.
constexpr int MIN_SERIAL_TX_SPACE = 64;
constexpr uint32_t OFFLINE_REPORT_INTERVAL_MS = 1000;
constexpr uint32_t CMD_ACK_TIMEOUT_MS = 350;
constexpr uint32_t CMD_RPC_TIMEOUT_MS = 1500;
constexpr size_t JSON_BUFFER_SIZE = 512;

struct RadarSnapshot {
    ld2450::RadarFrame frame{};
    ld2450::ParserStats stats{};
    uint32_t timestamp_ms = 0;
    bool sensor_offline = false;
};

enum class RadarCmdType : uint8_t {
    ReadVersion = 0,
    SetSingleTarget,
    SetMultiTarget,
    SetZoneConfig,
};

struct RadarCmdRequest {
    RadarCmdType type = RadarCmdType::ReadVersion;
    ld2450::ZoneConfig zone{};
};

struct RadarCmdResponse {
    bool ok = false;
    char message[48]{};
    ld2450::FirmwareVersion version{};
};

QueueHandle_t snapshotQueue = nullptr;
QueueHandle_t cmdRequestQueue = nullptr;
QueueHandle_t cmdResponseQueue = nullptr;

WebServer httpServer(HTTP_PORT);
WebSocketsServer wsServer(WS_PORT);

bool littleFsReady = false;
bool wifiStaConnected = false;

constexpr char INITIAL_JSON[] =
    "{\"timestamp_ms\":0,\"sensor_offline\":false,\"targets\":[]}";

// Owned exclusively by networkTask after scheduler start.
RadarSnapshot latestSnapshot{};
char latestJson[JSON_BUFFER_SIZE] =
    "{\"timestamp_ms\":0,\"sensor_offline\":false,\"targets\":[]}";
size_t latestJsonLen = sizeof(INITIAL_JSON) - 1;
char cachedRadarVersion[24] = "unknown";
char cachedTrackingMode[12] = "multi";
ld2450::ZoneConfig cachedZoneConfig{};

void printSerialFrame(const ld2450::RadarFrame& frame) {
    if (Serial.availableForWrite() < MIN_SERIAL_TX_SPACE) {
        return;
    }

    if (frame.target_count == 0) {
        Serial.println("No target");
        Serial.println();
        return;
    }

    for (uint8_t i = 0; i < frame.target_count; ++i) {
        const ld2450::RadarTarget& target = frame.targets[i];
        Serial.printf(
            "Target %u: X=%d mm, Y=%d mm, speed=%d cm/s, resolution=%u mm\n",
            target.id,
            target.x_mm,
            target.y_mm,
            target.speed_cm_s,
            target.resolution_mm);
    }
    Serial.println();
}

void printSerialOffline(const ld2450::ParserStats& stats) {
    if (Serial.availableForWrite() < MIN_SERIAL_TX_SPACE) {
        return;
    }
    Serial.printf(
        "Sensor offline (valid=%lu, bad_tail=%lu, overflow=%lu)\n\n",
        static_cast<unsigned long>(stats.valid_frames),
        static_cast<unsigned long>(stats.invalid_tail_frames),
        static_cast<unsigned long>(stats.ring_overflow_bytes));
}

bool sendCommandAndWaitAck(
    const uint8_t* cmd_bytes,
    size_t cmd_len,
    uint16_t expected_ack_cmd,
    ld2450::AckFrame& out_ack) {
    if (cmd_len == 0) {
        return false;
    }

    // Drain stale target-stream bytes before sending command.
    while (Serial1.available() > 0) {
        Serial1.read();
    }

    Serial1.write(cmd_bytes, cmd_len);
    Serial1.flush();

    ld2450::Ld2450AckParser ackParser;
    const uint32_t startMs = millis();

    while (static_cast<uint32_t>(millis() - startMs) < CMD_ACK_TIMEOUT_MS) {
        while (Serial1.available() > 0) {
            const uint8_t b = static_cast<uint8_t>(Serial1.read());
            if (ackParser.feedByte(b, out_ack) &&
                out_ack.ack_cmd == expected_ack_cmd) {
                return out_ack.ok();
            }
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }

    return false;
}

RadarCmdResponse executeRadarCommand(
    const RadarCmdRequest& req,
    ld2450::Ld2450Parser& parser) {
    RadarCmdResponse resp{};
    uint8_t cmdBuf[ld2450::MAX_CMD_FRAME_SIZE]{};
    ld2450::AckFrame ack{};

    // Step 1: Enter LD2450 configuration mode (0x00FF).
    size_t len = ld2450::buildEnableConfigCmd(cmdBuf, sizeof(cmdBuf));
    if (!sendCommandAndWaitAck(
            cmdBuf, len, ld2450::CMD_ENABLE_CONFIG | ld2450::ACK_FLAG, ack)) {
        std::snprintf(resp.message, sizeof(resp.message), "enable_config_timeout");
        parser.clearBuffer();
        return resp;
    }

    // Step 2: Execute requested command.
    uint16_t expectedAck = 0;
    switch (req.type) {
        case RadarCmdType::ReadVersion:
            len = ld2450::buildReadVersionCmd(cmdBuf, sizeof(cmdBuf));
            expectedAck = ld2450::CMD_READ_VERSION | ld2450::ACK_FLAG;
            break;
        case RadarCmdType::SetSingleTarget:
            len = ld2450::buildSingleTargetCmd(cmdBuf, sizeof(cmdBuf));
            expectedAck = ld2450::CMD_SINGLE_TARGET | ld2450::ACK_FLAG;
            break;
        case RadarCmdType::SetMultiTarget:
            len = ld2450::buildMultiTargetCmd(cmdBuf, sizeof(cmdBuf));
            expectedAck = ld2450::CMD_MULTI_TARGET | ld2450::ACK_FLAG;
            break;
        case RadarCmdType::SetZoneConfig:
            len = ld2450::buildSetZoneConfigCmd(req.zone, cmdBuf, sizeof(cmdBuf));
            expectedAck = ld2450::CMD_SET_ZONE_FILTER | ld2450::ACK_FLAG;
            break;
    }

    const bool stepOk = sendCommandAndWaitAck(cmdBuf, len, expectedAck, ack);
    if (stepOk) {
        if (req.type == RadarCmdType::ReadVersion) {
            if (ld2450::decodeFirmwareVersion(ack, resp.version)) {
                resp.ok = true;
                std::snprintf(resp.message, sizeof(resp.message), "%s", resp.version.text);
            } else {
                std::snprintf(resp.message, sizeof(resp.message), "version_decode_error");
            }
        } else {
            resp.ok = true;
            std::snprintf(resp.message, sizeof(resp.message), "ok");
        }
    } else {
        std::snprintf(resp.message, sizeof(resp.message), "command_ack_failed");
    }

    // Step 3: Always exit configuration mode (0x00FE) so target stream resumes.
    len = ld2450::buildEndConfigCmd(cmdBuf, sizeof(cmdBuf));
    ld2450::AckFrame endAck{};
    sendCommandAndWaitAck(
        cmdBuf, len, ld2450::CMD_END_CONFIG | ld2450::ACK_FLAG, endAck);

    parser.clearBuffer();
    return resp;
}

// High-priority FreeRTOS task: exclusively owns Serial1 for real-time UART
// ingestion, ring-buffer parsing, tracking, and bidirectional config commands.
void radarAcquireTask(void* /*param*/) {
    ld2450::Ld2450Parser parser;
    ld2450::TargetTracker tracker;
    ld2450::RadarFrame rawFrame{};
    uint32_t lastOfflineReportMs = 0;

    for (;;) {
        // Handle any pending configuration command from networkTask.
        RadarCmdRequest req{};
        if (xQueueReceive(cmdRequestQueue, &req, 0) == pdTRUE) {
            const RadarCmdResponse resp = executeRadarCommand(req, parser);
            xQueueOverwrite(cmdResponseQueue, &resp);
            continue;
        }

        bool producedFrame = false;

        while (Serial1.available() > 0) {
            const uint8_t value = static_cast<uint8_t>(Serial1.read());
            if (parser.feedByte(value, rawFrame)) {
                const uint32_t nowMs = millis();
                const ld2450::RadarFrame trackedFrame =
                    tracker.update(rawFrame, nowMs);

                RadarSnapshot snapshot{};
                snapshot.frame = trackedFrame;
                snapshot.stats = parser.stats();
                snapshot.timestamp_ms = nowMs;
                snapshot.sensor_offline = false;
                xQueueOverwrite(snapshotQueue, &snapshot);

                printSerialFrame(trackedFrame);
                producedFrame = true;
            }
        }

        const uint32_t nowMs = millis();
        if (!producedFrame && tracker.isSensorOffline(nowMs)) {
            const ld2450::RadarFrame expiredFrame = tracker.tick(nowMs);
            if (static_cast<uint32_t>(nowMs - lastOfflineReportMs) >=
                OFFLINE_REPORT_INTERVAL_MS) {
                lastOfflineReportMs = nowMs;

                RadarSnapshot snapshot{};
                snapshot.frame = expiredFrame;
                snapshot.stats = parser.stats();
                snapshot.timestamp_ms = nowMs;
                snapshot.sensor_offline = true;
                xQueueOverwrite(snapshotQueue, &snapshot);

                printSerialOffline(snapshot.stats);
            }
        }

        // Yield briefly so lower-priority network and IDLE tasks run smoothly;
        // at 256000 baud, 5 ms is at most ~128 bytes (< 1024-byte RX buffer).
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

bool dispatchRadarCommand(const RadarCmdRequest& req, RadarCmdResponse& resp) {
    // Clear any stale response before sending a new request.
    RadarCmdResponse discard{};
    xQueueReceive(cmdResponseQueue, &discard, 0);

    if (xQueueOverwrite(cmdRequestQueue, &req) != pdPASS) {
        std::snprintf(resp.message, sizeof(resp.message), "queue_busy");
        return false;
    }

    if (xQueueReceive(
            cmdResponseQueue, &resp, pdMS_TO_TICKS(CMD_RPC_TIMEOUT_MS)) !=
        pdTRUE) {
        std::snprintf(resp.message, sizeof(resp.message), "rpc_timeout");
        return false;
    }

    return resp.ok;
}

void handleRootRequest() {
    if (!littleFsReady || !LittleFS.exists("/index.html")) {
        httpServer.send(
            503,
            "text/plain; charset=utf-8",
            "LittleFS /index.html missing. Run: pio run --target uploadfs");
        return;
    }

    File file = LittleFS.open("/index.html", "r");
    if (!file) {
        httpServer.send(500, "text/plain; charset=utf-8", "Failed to open /index.html");
        return;
    }

    httpServer.streamFile(file, "text/html; charset=utf-8");
    file.close();
}

void handleStatusRequest() {
    char statusBuf[560];
    const IPAddress ip = wifiStaConnected ? WiFi.localIP() : WiFi.softAPIP();
    const int rssi = wifiStaConnected ? WiFi.RSSI() : 0;

    std::snprintf(
        statusBuf,
        sizeof(statusBuf),
        "{\"wifi_mode\":\"%s\",\"ip\":\"%s\",\"rssi\":%d,"
        "\"uptime_ms\":%lu,\"free_heap\":%lu,\"ws_clients\":%u,"
        "\"sensor_offline\":%s,\"radar_version\":\"%s\","
        "\"tracking_mode\":\"%s\",\"zone_type\":%u,"
        "\"zone_x1\":%d,\"zone_y1\":%d,\"zone_x2\":%d,\"zone_y2\":%d,"
        "\"valid_frames\":%lu,\"invalid_tail_frames\":%lu,"
        "\"invalid_range_targets\":%lu,\"ring_overflow_bytes\":%lu}",
        wifiStaConnected ? "STA" : "AP",
        ip.toString().c_str(),
        rssi,
        static_cast<unsigned long>(millis()),
        static_cast<unsigned long>(ESP.getFreeHeap()),
        wsServer.connectedClients(),
        latestSnapshot.sensor_offline ? "true" : "false",
        cachedRadarVersion,
        cachedTrackingMode,
        static_cast<unsigned>(cachedZoneConfig.type),
        cachedZoneConfig.zones[0].x1_mm,
        cachedZoneConfig.zones[0].y1_mm,
        cachedZoneConfig.zones[0].x2_mm,
        cachedZoneConfig.zones[0].y2_mm,
        static_cast<unsigned long>(latestSnapshot.stats.valid_frames),
        static_cast<unsigned long>(latestSnapshot.stats.invalid_tail_frames),
        static_cast<unsigned long>(latestSnapshot.stats.invalid_range_targets),
        static_cast<unsigned long>(latestSnapshot.stats.ring_overflow_bytes));

    httpServer.send(200, "application/json; charset=utf-8", statusBuf);
}

void handleReadVersionRequest() {
    RadarCmdRequest req{};
    req.type = RadarCmdType::ReadVersion;
    RadarCmdResponse resp{};

    const bool ok = dispatchRadarCommand(req, resp);
    if (ok && resp.version.valid) {
        std::snprintf(
            cachedRadarVersion, sizeof(cachedRadarVersion), "%s", resp.version.text);
    }

    char body[128];
    std::snprintf(
        body,
        sizeof(body),
        "{\"ok\":%s,\"version\":\"%s\",\"message\":\"%s\"}",
        ok ? "true" : "false",
        ok ? resp.version.text : cachedRadarVersion,
        resp.message);
    httpServer.send(ok ? 200 : 504, "application/json; charset=utf-8", body);
}

void handleSetModeRequest() {
    const String mode = httpServer.arg("mode");
    RadarCmdRequest req{};
    if (mode == "single") {
        req.type = RadarCmdType::SetSingleTarget;
    } else if (mode == "multi") {
        req.type = RadarCmdType::SetMultiTarget;
    } else {
        httpServer.send(
            400,
            "application/json; charset=utf-8",
            "{\"ok\":false,\"message\":\"invalid_mode_use_single_or_multi\"}");
        return;
    }

    RadarCmdResponse resp{};
    const bool ok = dispatchRadarCommand(req, resp);
    if (ok) {
        std::snprintf(
            cachedTrackingMode,
            sizeof(cachedTrackingMode),
            "%s",
            (req.type == RadarCmdType::SetSingleTarget) ? "single" : "multi");
    }

    char body[128];
    std::snprintf(
        body,
        sizeof(body),
        "{\"ok\":%s,\"mode\":\"%s\",\"message\":\"%s\"}",
        ok ? "true" : "false",
        cachedTrackingMode,
        resp.message);
    httpServer.send(ok ? 200 : 504, "application/json; charset=utf-8", body);
}

void handleSetZoneRequest() {
    const int typeVal = httpServer.arg("type").toInt();
    if (typeVal < 0 || typeVal > 2) {
        httpServer.send(
            400,
            "application/json; charset=utf-8",
            "{\"ok\":false,\"message\":\"invalid_zone_type_0_1_2\"}");
        return;
    }

    RadarCmdRequest req{};
    req.type = RadarCmdType::SetZoneConfig;
    req.zone.type = static_cast<ld2450::ZoneFilterType>(typeVal);

    if (typeVal != 0) {
        const long x1 = httpServer.arg("x1").toInt();
        const long y1 = httpServer.arg("y1").toInt();
        const long x2 = httpServer.arg("x2").toInt();
        const long y2 = httpServer.arg("y2").toInt();

        const bool inRange =
            x1 >= -ld2450::MAX_ABS_X_MM && x1 <= ld2450::MAX_ABS_X_MM &&
            x2 >= -ld2450::MAX_ABS_X_MM && x2 <= ld2450::MAX_ABS_X_MM &&
            y1 >= ld2450::MIN_Y_MM && y1 <= ld2450::MAX_Y_MM &&
            y2 >= ld2450::MIN_Y_MM && y2 <= ld2450::MAX_Y_MM &&
            x1 != x2 && y1 != y2;

        if (!inRange) {
            httpServer.send(
                400,
                "application/json; charset=utf-8",
                "{\"ok\":false,\"message\":\"zone_coords_out_of_range\"}");
            return;
        }

        req.zone.zones[0].x1_mm = static_cast<int16_t>(x1);
        req.zone.zones[0].y1_mm = static_cast<int16_t>(y1);
        req.zone.zones[0].x2_mm = static_cast<int16_t>(x2);
        req.zone.zones[0].y2_mm = static_cast<int16_t>(y2);
    }

    RadarCmdResponse resp{};
    const bool ok = dispatchRadarCommand(req, resp);
    if (ok) {
        cachedZoneConfig = req.zone;
    }

    char body[160];
    std::snprintf(
        body,
        sizeof(body),
        "{\"ok\":%s,\"zone_type\":%u,\"message\":\"%s\"}",
        ok ? "true" : "false",
        static_cast<unsigned>(cachedZoneConfig.type),
        resp.message);
    httpServer.send(ok ? 200 : 504, "application/json; charset=utf-8", body);
}

void onWebSocketEvent(
    uint8_t clientNum,
    WStype_t type,
    uint8_t* /*payload*/,
    size_t /*length*/) {
    if (type == WStype_CONNECTED) {
        wsServer.sendTXT(clientNum, latestJson, latestJsonLen);
    }
}

// Lower-priority FreeRTOS task: serves LittleFS dashboard, REST API,
// and broadcasts tracked radar frames over WebSocket.
void networkTask(void* /*param*/) {
    httpServer.on("/", HTTP_GET, handleRootRequest);
    httpServer.on("/index.html", HTTP_GET, handleRootRequest);
    httpServer.on("/api/status", HTTP_GET, handleStatusRequest);
    httpServer.on("/api/radar/version", HTTP_GET, handleReadVersionRequest);
    httpServer.on("/api/radar/version", HTTP_POST, handleReadVersionRequest);
    httpServer.on("/api/radar/mode", HTTP_POST, handleSetModeRequest);
    httpServer.on("/api/radar/zone", HTTP_POST, handleSetZoneRequest);
    httpServer.begin();

    wsServer.begin();
    wsServer.onEvent(onWebSocketEvent);

    RadarSnapshot incoming{};

    for (;;) {
        httpServer.handleClient();
        wsServer.loop();

        if (xQueueReceive(snapshotQueue, &incoming, 0) == pdTRUE) {
            latestSnapshot = incoming;
            const size_t written = ld2450::formatFrameJson(
                latestJson,
                sizeof(latestJson),
                incoming.timestamp_ms,
                incoming.frame,
                incoming.sensor_offline);

            if (written > 0) {
                latestJsonLen = written;
                if (wsServer.connectedClients() > 0) {
                    wsServer.broadcastTXT(latestJson, latestJsonLen);
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

void initWiFi() {
    WiFi.persistent(false);
    WiFi.setSleep(false);

    if (WIFI_STA_SSID[0] != '\0') {
        WiFi.mode(WIFI_STA);
        // ESP32-C3 Super Mini ceramic antenna has RF mismatch at max TX power;
        // capping TX power to 8.5 dBm prevents beacon distortion and drops.
        WiFi.setTxPower(WIFI_POWER_8_5dBm);
        Serial.printf("Connecting to Wi-Fi SSID: %s\n", WIFI_STA_SSID);
        WiFi.setAutoReconnect(true);
        WiFi.begin(WIFI_STA_SSID, WIFI_STA_PASSWORD);

        const uint32_t startMs = millis();
        while (WiFi.status() != WL_CONNECTED &&
               static_cast<uint32_t>(millis() - startMs) <
                   WIFI_STA_CONNECT_TIMEOUT_MS) {
            delay(250);
        }

        if (WiFi.status() == WL_CONNECTED) {
            wifiStaConnected = true;
            Serial.printf(
                "Wi-Fi STA connected: http://%s (ws://%s:%u)\n",
                WiFi.localIP().toString().c_str(),
                WiFi.localIP().toString().c_str(),
                WS_PORT);
            if (MDNS.begin(MDNS_HOSTNAME)) {
                MDNS.addService("http", "tcp", HTTP_PORT);
                Serial.printf("mDNS active: http://%s.local\n", MDNS_HOSTNAME);
            }
            return;
        }

        Serial.println("Wi-Fi STA timeout, falling back to SoftAP...");
    }

    WiFi.mode(WIFI_AP);
    const bool apOk = WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASSWORD, 6, 0, 4);
    WiFi.setTxPower(WIFI_POWER_8_5dBm);
    wifiStaConnected = false;
    Serial.printf(
        "Wi-Fi SoftAP %s: SSID=%s PASS=%s CH=6 TX=8.5dBm URL=http://%s\n",
        apOk ? "active" : "FAILED",
        WIFI_AP_SSID,
        WIFI_AP_PASSWORD,
        WiFi.softAPIP().toString().c_str());
}

}  // namespace

void setup() {
    Serial.begin(115200);
    delay(1500);

    Serial1.setRxBufferSize(RADAR_RX_BUFFER_SIZE);
    Serial1.begin(
        RADAR_BAUD,
        SERIAL_8N1,
        RADAR_RX_PIN,
        RADAR_TX_PIN);

    littleFsReady = LittleFS.begin(false);
    if (!littleFsReady) {
        Serial.println(
            "Warning: LittleFS mount failed. Upload filesystem with: "
            "pio run --target uploadfs");
    }

    initWiFi();

    snapshotQueue = xQueueCreate(1, sizeof(RadarSnapshot));
    cmdRequestQueue = xQueueCreate(1, sizeof(RadarCmdRequest));
    cmdResponseQueue = xQueueCreate(1, sizeof(RadarCmdResponse));
    if (snapshotQueue == nullptr || cmdRequestQueue == nullptr ||
        cmdResponseQueue == nullptr) {
        Serial.println("Fatal: failed to create FreeRTOS queues");
        return;
    }

    xTaskCreate(
        radarAcquireTask,
        "radar_acquire",
        4096,
        nullptr,
        3,
        nullptr);

    xTaskCreate(
        networkTask,
        "network_srv",
        6144,
        nullptr,
        1,
        nullptr);

    Serial.println("ESP32-C3 LD2450 dual-task bidirectional tracker started");
}

void loop() {
    vTaskDelay(pdMS_TO_TICKS(1000));
}
