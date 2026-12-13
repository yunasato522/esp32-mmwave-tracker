#include "ld2450_command.h"

#include <cstdio>
#include <cstring>

namespace ld2450 {

namespace {

constexpr uint8_t CMD_HEADER[4] = {0xFD, 0xFC, 0xFB, 0xFA};
constexpr uint8_t CMD_FOOTER[4] = {0x04, 0x03, 0x02, 0x01};

void writeU16LE(uint8_t* dst, uint16_t value) {
    dst[0] = static_cast<uint8_t>(value & 0xFFU);
    dst[1] = static_cast<uint8_t>((value >> 8) & 0xFFU);
}

void writeI16LE(uint8_t* dst, int16_t value) {
    writeU16LE(dst, static_cast<uint16_t>(value));
}

uint16_t readU16LE(const uint8_t* src) {
    return static_cast<uint16_t>(src[0]) |
           (static_cast<uint16_t>(src[1]) << 8);
}

size_t buildCommandFrame(
    uint16_t cmd_word,
    const uint8_t* value,
    size_t value_len,
    uint8_t* out,
    size_t max_len) {
    const size_t body_len = 2 + value_len;
    const size_t total_len = 4 + 2 + body_len + 4;
    if (out == nullptr || max_len < total_len) {
        return 0;
    }

    std::memcpy(out, CMD_HEADER, 4);
    writeU16LE(out + 4, static_cast<uint16_t>(body_len));
    writeU16LE(out + 6, cmd_word);
    if (value_len > 0 && value != nullptr) {
        std::memcpy(out + 8, value, value_len);
    }
    std::memcpy(out + 8 + value_len, CMD_FOOTER, 4);
    return total_len;
}

}  // namespace

size_t buildEnableConfigCmd(uint8_t* out, size_t max_len) {
    const uint8_t val[2] = {0x01, 0x00};
    return buildCommandFrame(CMD_ENABLE_CONFIG, val, sizeof(val), out, max_len);
}

size_t buildEndConfigCmd(uint8_t* out, size_t max_len) {
    return buildCommandFrame(CMD_END_CONFIG, nullptr, 0, out, max_len);
}

size_t buildSingleTargetCmd(uint8_t* out, size_t max_len) {
    return buildCommandFrame(CMD_SINGLE_TARGET, nullptr, 0, out, max_len);
}

size_t buildMultiTargetCmd(uint8_t* out, size_t max_len) {
    return buildCommandFrame(CMD_MULTI_TARGET, nullptr, 0, out, max_len);
}

size_t buildReadVersionCmd(uint8_t* out, size_t max_len) {
    return buildCommandFrame(CMD_READ_VERSION, nullptr, 0, out, max_len);
}

size_t buildSetZoneConfigCmd(const ZoneConfig& cfg, uint8_t* out, size_t max_len) {
    uint8_t payload[2 + MAX_ZONES * 8]{};
    writeU16LE(payload, static_cast<uint16_t>(cfg.type));

    for (uint8_t i = 0; i < MAX_ZONES; ++i) {
        const size_t base = 2 + static_cast<size_t>(i) * 8;
        writeI16LE(payload + base + 0, cfg.zones[i].x1_mm);
        writeI16LE(payload + base + 2, cfg.zones[i].y1_mm);
        writeI16LE(payload + base + 4, cfg.zones[i].x2_mm);
        writeI16LE(payload + base + 6, cfg.zones[i].y2_mm);
    }

    return buildCommandFrame(
        CMD_SET_ZONE_FILTER, payload, sizeof(payload), out, max_len);
}

bool decodeFirmwareVersion(const AckFrame& ack, FirmwareVersion& out) {
    out = FirmwareVersion{};
    if (ack.ack_cmd != (CMD_READ_VERSION | ACK_FLAG) || !ack.ok() ||
        ack.payload_len < 8) {
        return false;
    }

    out.valid = true;
    out.firmware_type = readU16LE(ack.payload + 0);
    // Major/minor version bytes are little-endian BCD-like hex:
    // payload[2]=minor, payload[3]=major; payload[4..7]=build (LE).
    out.minor = ack.payload[2];
    out.major = ack.payload[3];
    out.build = static_cast<uint32_t>(ack.payload[4]) |
                (static_cast<uint32_t>(ack.payload[5]) << 8) |
                (static_cast<uint32_t>(ack.payload[6]) << 16) |
                (static_cast<uint32_t>(ack.payload[7]) << 24);

    std::snprintf(
        out.text,
        sizeof(out.text),
        "V%X.%02X.%02X%02X%02X%02X",
        out.major,
        out.minor,
        ack.payload[7],
        ack.payload[6],
        ack.payload[5],
        ack.payload[4]);
    return true;
}

Ld2450AckParser::Ld2450AckParser() { reset(); }

void Ld2450AckParser::reset() {
    pos_ = 0;
    expected_total_ = 0;
}

bool Ld2450AckParser::feedByte(uint8_t byte, AckFrame& out_ack) {
    if (pos_ < 4) {
        if (byte == CMD_HEADER[pos_]) {
            buf_[pos_++] = byte;
        } else {
            pos_ = (byte == CMD_HEADER[0]) ? 1 : 0;
            if (pos_ == 1) {
                buf_[0] = byte;
            }
        }
        return false;
    }

    if (pos_ >= BUF_SIZE) {
        reset();
        return false;
    }

    buf_[pos_++] = byte;

    if (pos_ == 6) {
        const uint16_t body_len = readU16LE(buf_ + 4);
        // Minimum valid ACK body is 4 bytes (2B cmd + 2B status).
        if (body_len < 4 || static_cast<size_t>(body_len) + 10 > BUF_SIZE) {
            reset();
            return false;
        }
        expected_total_ = static_cast<size_t>(body_len) + 10;
        return false;
    }

    if (expected_total_ > 0 && pos_ == expected_total_) {
        const bool footer_ok =
            std::memcmp(buf_ + expected_total_ - 4, CMD_FOOTER, 4) == 0;
        if (!footer_ok) {
            reset();
            return false;
        }

        out_ack = AckFrame{};
        out_ack.ack_cmd = readU16LE(buf_ + 6);
        out_ack.status = readU16LE(buf_ + 8);
        const size_t payload_len = expected_total_ - 14;
        out_ack.payload_len =
            (payload_len <= MAX_ACK_PAYLOAD_SIZE) ? payload_len : MAX_ACK_PAYLOAD_SIZE;
        if (out_ack.payload_len > 0) {
            std::memcpy(out_ack.payload, buf_ + 10, out_ack.payload_len);
        }

        reset();
        return true;
    }

    return false;
}

}  // namespace ld2450
