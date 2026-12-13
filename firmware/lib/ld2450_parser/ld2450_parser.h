#ifndef LD2450_PARSER_H
#define LD2450_PARSER_H

#include <cstddef>
#include <cstdint>

namespace ld2450 {

constexpr size_t FRAME_SIZE = 30;
constexpr uint8_t MAX_TARGETS = 3;
constexpr size_t RING_BUFFER_SIZE = 128;

// Physical detection envelope of HLK-LD2450 (6 m range).
constexpr int16_t MAX_ABS_X_MM = 6000;
constexpr int16_t MIN_Y_MM = 0;
constexpr int16_t MAX_Y_MM = 6000;

struct RadarTarget {
    uint8_t id = 0;            // 1..3 sensor slot ID
    int16_t x_mm = 0;          // signed X coordinate in mm
    int16_t y_mm = 0;          // Y coordinate in mm (in front of radar)
    int16_t speed_cm_s = 0;    // radial speed in cm/s
    uint16_t resolution_mm = 0;
};

struct RadarFrame {
    RadarTarget targets[MAX_TARGETS];
    uint8_t target_count = 0;
};

struct ParserStats {
    uint32_t bytes_processed = 0;
    uint32_t valid_frames = 0;
    uint32_t invalid_tail_frames = 0;
    uint32_t invalid_range_targets = 0;
    uint32_t ring_overflow_bytes = 0;
};

// LD2450 encodes signed fields (X, Y, speed) in sign-magnitude format:
//   - bit 15 == 1 => positive (+magnitude)
//   - bit 15 == 0 => negative (-magnitude)
//   - bits 14..0  => 15-bit magnitude
int16_t decodeSignedValue(uint8_t low, uint8_t high);
uint16_t decodeUnsignedValue(uint8_t low, uint8_t high);

class Ld2450Parser {
public:
    Ld2450Parser();

    void reset();
    // Clear only the ring buffer without resetting diagnostic statistics.
    void clearBuffer();

    // Feed a single byte into the internal ring buffer.
    // Returns true and populates out_frame when a complete valid frame is parsed.
    bool feedByte(uint8_t byte, RadarFrame& out_frame);

    const ParserStats& stats() const { return stats_; }

private:
    uint8_t peekAt(size_t offset) const;
    void popFront(size_t n);
    void pushBack(uint8_t byte);
    bool hasHeaderAtFront() const;
    bool hasTailAtFrameEnd() const;
    void parseFrontFrame(RadarFrame& out_frame);

    uint8_t ring_[RING_BUFFER_SIZE];
    size_t head_ = 0;
    size_t count_ = 0;
    ParserStats stats_{};
};

}  // namespace ld2450

#endif  // LD2450_PARSER_H
