#ifndef LD2450_COMMAND_H
#define LD2450_COMMAND_H

#include <cstddef>
#include <cstdint>

namespace ld2450 {

// HLK-LD2450 command words (little-endian on wire).
constexpr uint16_t CMD_ENABLE_CONFIG = 0x00FF;
constexpr uint16_t CMD_END_CONFIG = 0x00FE;
constexpr uint16_t CMD_SINGLE_TARGET = 0x0080;
constexpr uint16_t CMD_MULTI_TARGET = 0x0090;
constexpr uint16_t CMD_READ_VERSION = 0x00A0;
constexpr uint16_t CMD_SET_ZONE_FILTER = 0x00C2;

constexpr uint16_t ACK_FLAG = 0x0100;
constexpr size_t MAX_CMD_FRAME_SIZE = 48;
constexpr size_t MAX_ACK_PAYLOAD_SIZE = 32;
constexpr uint8_t MAX_ZONES = 3;

enum class ZoneFilterType : uint16_t {
    Disabled = 0,
    DetectOnlyInside = 1,
    ExcludeInside = 2,
};

struct ZoneRect {
    int16_t x1_mm = 0;
    int16_t y1_mm = 0;
    int16_t x2_mm = 0;
    int16_t y2_mm = 0;
};

struct ZoneConfig {
    ZoneFilterType type = ZoneFilterType::Disabled;
    ZoneRect zones[MAX_ZONES];
};

struct FirmwareVersion {
    bool valid = false;
    uint16_t firmware_type = 0;
    uint8_t major = 0;
    uint8_t minor = 0;
    uint32_t build = 0;
    char text[24] = "unknown";
};

struct AckFrame {
    uint16_t ack_cmd = 0;
    uint16_t status = 0xFFFF;
    uint8_t payload[MAX_ACK_PAYLOAD_SIZE]{};
    size_t payload_len = 0;

    bool ok() const { return status == 0x0000; }
};

// Command frame builders. Return encoded frame size in bytes, or 0 on error.
size_t buildEnableConfigCmd(uint8_t* out, size_t max_len);
size_t buildEndConfigCmd(uint8_t* out, size_t max_len);
size_t buildSingleTargetCmd(uint8_t* out, size_t max_len);
size_t buildMultiTargetCmd(uint8_t* out, size_t max_len);
size_t buildReadVersionCmd(uint8_t* out, size_t max_len);
size_t buildSetZoneConfigCmd(const ZoneConfig& cfg, uint8_t* out, size_t max_len);

// Decode 0x01A0 ACK payload into human-readable version (e.g. "V2.02.23090617").
bool decodeFirmwareVersion(const AckFrame& ack, FirmwareVersion& out);

// Byte-by-byte parser for LD2450 ACK frames (FD FC FB FA ... 04 03 02 01).
class Ld2450AckParser {
public:
    Ld2450AckParser();
    void reset();
    bool feedByte(uint8_t byte, AckFrame& out_ack);

private:
    static constexpr size_t BUF_SIZE = 64;
    uint8_t buf_[BUF_SIZE]{};
    size_t pos_ = 0;
    size_t expected_total_ = 0;
};

}  // namespace ld2450

#endif  // LD2450_COMMAND_H
