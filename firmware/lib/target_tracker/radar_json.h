#ifndef RADAR_JSON_H
#define RADAR_JSON_H

#include <cstddef>
#include <cstdint>

#include "ld2450_parser.h"

namespace ld2450 {

// Serialize a RadarFrame into a fixed-size buffer as JSON (no heap allocation).
// Format matches the WebSocket payload expected by dashboard/index.html:
// {"timestamp_ms":1234,"sensor_offline":false,"targets":[...]}
// Returns number of bytes written (excluding null terminator), or 0 on overflow.
size_t formatFrameJson(
    char* buffer,
    size_t buffer_size,
    uint32_t timestamp_ms,
    const RadarFrame& frame,
    bool sensor_offline);

}  // namespace ld2450

#endif  // RADAR_JSON_H
