#include "ld2450_parser.h"

namespace ld2450 {

namespace {
constexpr uint8_t FRAME_HEADER[4] = {0xAA, 0xFF, 0x03, 0x00};
constexpr uint8_t FRAME_TAIL[2] = {0x55, 0xCC};
}  // namespace

int16_t decodeSignedValue(uint8_t low, uint8_t high) {
    const uint16_t raw =
        static_cast<uint16_t>(low) | (static_cast<uint16_t>(high) << 8);
    const int16_t magnitude = static_cast<int16_t>(raw & 0x7FFFU);
    return (raw & 0x8000U) ? magnitude : static_cast<int16_t>(-magnitude);
}

uint16_t decodeUnsignedValue(uint8_t low, uint8_t high) {
    return static_cast<uint16_t>(low) | (static_cast<uint16_t>(high) << 8);
}

Ld2450Parser::Ld2450Parser() { reset(); }

void Ld2450Parser::reset() {
    clearBuffer();
    stats_ = ParserStats{};
}

void Ld2450Parser::clearBuffer() {
    head_ = 0;
    count_ = 0;
}

uint8_t Ld2450Parser::peekAt(size_t offset) const {
    return ring_[(head_ + offset) % RING_BUFFER_SIZE];
}

void Ld2450Parser::popFront(size_t n) {
    if (n >= count_) {
        head_ = 0;
        count_ = 0;
        return;
    }
    head_ = (head_ + n) % RING_BUFFER_SIZE;
    count_ -= n;
}

void Ld2450Parser::pushBack(uint8_t byte) {
    if (count_ == RING_BUFFER_SIZE) {
        // Drop oldest byte to avoid deadlock on garbage streams.
        head_ = (head_ + 1) % RING_BUFFER_SIZE;
        count_--;
        stats_.ring_overflow_bytes++;
    }
    const size_t tail_idx = (head_ + count_) % RING_BUFFER_SIZE;
    ring_[tail_idx] = byte;
    count_++;
}

bool Ld2450Parser::hasHeaderAtFront() const {
    if (count_ < 4) {
        return false;
    }
    for (size_t i = 0; i < 4; ++i) {
        if (peekAt(i) != FRAME_HEADER[i]) {
            return false;
        }
    }
    return true;
}

bool Ld2450Parser::hasTailAtFrameEnd() const {
    if (count_ < FRAME_SIZE) {
        return false;
    }
    return peekAt(FRAME_SIZE - 2) == FRAME_TAIL[0] &&
           peekAt(FRAME_SIZE - 1) == FRAME_TAIL[1];
}

void Ld2450Parser::parseFrontFrame(RadarFrame& out_frame) {
    out_frame.target_count = 0;

    for (uint8_t idx = 0; idx < MAX_TARGETS; ++idx) {
        const size_t offset = 4 + static_cast<size_t>(idx) * 8;

        const int16_t x = decodeSignedValue(peekAt(offset), peekAt(offset + 1));
        const int16_t y =
            decodeSignedValue(peekAt(offset + 2), peekAt(offset + 3));
        const int16_t speed =
            decodeSignedValue(peekAt(offset + 4), peekAt(offset + 5));
        const uint16_t resolution =
            decodeUnsignedValue(peekAt(offset + 6), peekAt(offset + 7));

        if (x == 0 && y == 0 && speed == 0 && resolution == 0) {
            continue;
        }

        if (x < -MAX_ABS_X_MM || x > MAX_ABS_X_MM || y < MIN_Y_MM ||
            y > MAX_Y_MM) {
            stats_.invalid_range_targets++;
            continue;
        }

        RadarTarget& target = out_frame.targets[out_frame.target_count++];
        target.id = static_cast<uint8_t>(idx + 1);
        target.x_mm = x;
        target.y_mm = y;
        target.speed_cm_s = speed;
        target.resolution_mm = resolution;
    }
}

bool Ld2450Parser::feedByte(uint8_t byte, RadarFrame& out_frame) {
    stats_.bytes_processed++;
    pushBack(byte);

    while (count_ >= 4) {
        if (!hasHeaderAtFront()) {
            popFront(1);
            continue;
        }

        if (count_ < FRAME_SIZE) {
            return false;
        }

        if (hasTailAtFrameEnd()) {
            parseFrontFrame(out_frame);
            popFront(FRAME_SIZE);
            stats_.valid_frames++;
            return true;
        }

        // Tail mismatch: discard only the first byte so any valid header
        // embedded later in this 30-byte window is immediately re-synced.
        stats_.invalid_tail_frames++;
        popFront(1);
    }

    return false;
}

}  // namespace ld2450
