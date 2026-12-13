#include "radar_json.h"

#include <cstdio>

namespace ld2450 {

size_t formatFrameJson(
    char* buffer,
    size_t buffer_size,
    uint32_t timestamp_ms,
    const RadarFrame& frame,
    bool sensor_offline) {
    if (buffer == nullptr || buffer_size < 32) {
        return 0;
    }

    int written = std::snprintf(
        buffer,
        buffer_size,
        "{\"timestamp_ms\":%lu,\"sensor_offline\":%s,\"targets\":[",
        static_cast<unsigned long>(timestamp_ms),
        sensor_offline ? "true" : "false");

    if (written < 0 || static_cast<size_t>(written) >= buffer_size) {
        return 0;
    }

    size_t pos = static_cast<size_t>(written);

    for (uint8_t i = 0; i < frame.target_count; ++i) {
        const RadarTarget& t = frame.targets[i];
        written = std::snprintf(
            buffer + pos,
            buffer_size - pos,
            "%s{\"id\":%u,\"x_mm\":%d,\"y_mm\":%d,\"speed_cm_s\":%d,"
            "\"resolution_mm\":%u}",
            (i > 0) ? "," : "",
            t.id,
            t.x_mm,
            t.y_mm,
            t.speed_cm_s,
            t.resolution_mm);

        if (written < 0 || static_cast<size_t>(written) >= buffer_size - pos) {
            return 0;
        }
        pos += static_cast<size_t>(written);
    }

    written = std::snprintf(buffer + pos, buffer_size - pos, "]}");
    if (written < 0 || static_cast<size_t>(written) >= buffer_size - pos) {
        return 0;
    }

    return pos + static_cast<size_t>(written);
}

}  // namespace ld2450
