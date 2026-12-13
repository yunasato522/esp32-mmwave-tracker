#include <unity.h>

#include <array>
#include <cstdint>
#include <vector>

#include "ld2450_command.h"
#include "ld2450_parser.h"
#include "radar_json.h"
#include "target_tracker.h"

using ld2450::FRAME_SIZE;
using ld2450::Ld2450Parser;
using ld2450::RadarFrame;
using ld2450::RadarTarget;
using ld2450::TargetTracker;
using ld2450::TrackerConfig;

namespace {

// Helper to encode signed values using LD2450 sign-magnitude format:
// bit 15 == 1 => positive, bit 15 == 0 => negative.
void encodeSigned(int16_t value, uint8_t& low, uint8_t& high) {
    uint16_t raw = 0;
    if (value >= 0) {
        raw = static_cast<uint16_t>(value) | 0x8000U;
    } else {
        raw = static_cast<uint16_t>(-value) & 0x7FFFU;
    }
    low = static_cast<uint8_t>(raw & 0xFFU);
    high = static_cast<uint8_t>((raw >> 8) & 0xFFU);
}

void encodeUnsigned(uint16_t value, uint8_t& low, uint8_t& high) {
    low = static_cast<uint8_t>(value & 0xFFU);
    high = static_cast<uint8_t>((value >> 8) & 0xFFU);
}

std::array<uint8_t, FRAME_SIZE> makeFrame(
    const std::vector<RadarTarget>& targets) {
    std::array<uint8_t, FRAME_SIZE> buf{};
    buf[0] = 0xAA;
    buf[1] = 0xFF;
    buf[2] = 0x03;
    buf[3] = 0x00;

    for (const auto& t : targets) {
        if (t.id < 1 || t.id > 3) {
            continue;
        }
        const size_t offset = 4 + static_cast<size_t>(t.id - 1) * 8;
        encodeSigned(t.x_mm, buf[offset], buf[offset + 1]);
        encodeSigned(t.y_mm, buf[offset + 2], buf[offset + 3]);
        encodeSigned(t.speed_cm_s, buf[offset + 4], buf[offset + 5]);
        encodeUnsigned(t.resolution_mm, buf[offset + 6], buf[offset + 7]);
    }

    buf[28] = 0x55;
    buf[29] = 0xCC;
    return buf;
}

bool feedAll(Ld2450Parser& parser, const uint8_t* data, size_t len,
             RadarFrame& out) {
    bool parsed = false;
    for (size_t i = 0; i < len; ++i) {
        if (parser.feedByte(data[i], out)) {
            parsed = true;
        }
    }
    return parsed;
}

}  // namespace

void setUp() {}
void tearDown() {}

void test_decode_signed_sign_magnitude() {
    uint8_t lo = 0, hi = 0;

    encodeSigned(197, lo, hi);
    TEST_ASSERT_EQUAL_INT16(197, ld2450::decodeSignedValue(lo, hi));

    encodeSigned(-197, lo, hi);
    TEST_ASSERT_EQUAL_INT16(-197, ld2450::decodeSignedValue(lo, hi));

    encodeSigned(0, lo, hi);
    TEST_ASSERT_EQUAL_INT16(0, ld2450::decodeSignedValue(lo, hi));

    // All-zero raw bytes (0x0000) also decode to 0.
    TEST_ASSERT_EQUAL_INT16(0, ld2450::decodeSignedValue(0x00, 0x00));

    encodeSigned(-6000, lo, hi);
    TEST_ASSERT_EQUAL_INT16(-6000, ld2450::decodeSignedValue(lo, hi));
}

void test_parse_single_target_frame() {
    Ld2450Parser parser;
    RadarFrame out{};

    const auto frame = makeFrame({{1, 197, 263, -12, 320}});
    TEST_ASSERT_TRUE(feedAll(parser, frame.data(), frame.size(), out));
    TEST_ASSERT_EQUAL_UINT8(1, out.target_count);
    TEST_ASSERT_EQUAL_UINT8(1, out.targets[0].id);
    TEST_ASSERT_EQUAL_INT16(197, out.targets[0].x_mm);
    TEST_ASSERT_EQUAL_INT16(263, out.targets[0].y_mm);
    TEST_ASSERT_EQUAL_INT16(-12, out.targets[0].speed_cm_s);
    TEST_ASSERT_EQUAL_UINT16(320, out.targets[0].resolution_mm);
    TEST_ASSERT_EQUAL_UINT32(1, parser.stats().valid_frames);

    // clearBuffer() must preserve lifetime statistics while dropping partial bytes.
    parser.feedByte(0xAA, out);
    parser.clearBuffer();
    TEST_ASSERT_EQUAL_UINT32(1, parser.stats().valid_frames);
}

void test_parse_three_targets_and_no_target() {
    Ld2450Parser parser;
    RadarFrame out{};

    const auto fullFrame = makeFrame({
        {1, -500, 1200, 15, 300},
        {2, 0, 2500, 0, 350},
        {3, 850, 4100, -40, 400},
    });
    TEST_ASSERT_TRUE(feedAll(parser, fullFrame.data(), fullFrame.size(), out));
    TEST_ASSERT_EQUAL_UINT8(3, out.target_count);
    TEST_ASSERT_EQUAL_INT16(-500, out.targets[0].x_mm);
    TEST_ASSERT_EQUAL_INT16(2500, out.targets[1].y_mm);
    TEST_ASSERT_EQUAL_INT16(-40, out.targets[2].speed_cm_s);

    const auto emptyFrame = makeFrame({});
    TEST_ASSERT_TRUE(feedAll(parser, emptyFrame.data(), emptyFrame.size(), out));
    TEST_ASSERT_EQUAL_UINT8(0, out.target_count);
    TEST_ASSERT_EQUAL_UINT32(2, parser.stats().valid_frames);
}

void test_parse_with_leading_noise_and_false_header() {
    Ld2450Parser parser;
    RadarFrame out{};

    std::vector<uint8_t> stream = {0x11, 0xAA, 0x22, 0xAA, 0xFF, 0x99};
    const auto validFrame = makeFrame({{2, -320, 1500, 25, 310}});
    stream.insert(stream.end(), validFrame.begin(), validFrame.end());

    TEST_ASSERT_TRUE(feedAll(parser, stream.data(), stream.size(), out));
    TEST_ASSERT_EQUAL_UINT8(1, out.target_count);
    TEST_ASSERT_EQUAL_UINT8(2, out.targets[0].id);
    TEST_ASSERT_EQUAL_INT16(-320, out.targets[0].x_mm);
    TEST_ASSERT_EQUAL_UINT32(1, parser.stats().valid_frames);

    // clearBuffer() must preserve lifetime statistics while dropping partial bytes.
    parser.feedByte(0xAA, out);
    parser.clearBuffer();
    TEST_ASSERT_EQUAL_UINT32(1, parser.stats().valid_frames);
}

void test_ring_buffer_recovers_from_truncated_frame_with_embedded_header() {
    Ld2450Parser parser;
    RadarFrame out{};

    // Simulate a truncated frame (only 12 bytes) immediately followed by a
    // valid 30-byte frame. A naive reset-on-bad-tail parser would drop the
    // embedded header and lose the valid frame; the ring buffer must recover.
    const auto brokenFrame = makeFrame({{1, 100, 100, 0, 300}});
    const auto validFrame = makeFrame({{1, 420, 1800, -18, 320}});

    std::vector<uint8_t> stream(brokenFrame.begin(), brokenFrame.begin() + 12);
    stream.insert(stream.end(), validFrame.begin(), validFrame.end());

    TEST_ASSERT_TRUE(feedAll(parser, stream.data(), stream.size(), out));
    TEST_ASSERT_EQUAL_UINT8(1, out.target_count);
    TEST_ASSERT_EQUAL_INT16(420, out.targets[0].x_mm);
    TEST_ASSERT_EQUAL_INT16(1800, out.targets[0].y_mm);
    TEST_ASSERT_EQUAL_UINT32(1, parser.stats().invalid_tail_frames);
    TEST_ASSERT_EQUAL_UINT32(1, parser.stats().valid_frames);

    // clearBuffer() must preserve lifetime statistics while dropping partial bytes.
    parser.feedByte(0xAA, out);
    parser.clearBuffer();
    TEST_ASSERT_EQUAL_UINT32(1, parser.stats().valid_frames);
}

void test_out_of_range_target_is_filtered() {
    Ld2450Parser parser;
    RadarFrame out{};

    const auto frame = makeFrame({
        {1, 7000, 1000, 0, 300},  // X > 6000 mm -> invalid
        {2, 200, -50, 0, 300},    // Y < 0 mm -> invalid
        {3, 300, 1200, 5, 300},   // valid
    });

    TEST_ASSERT_TRUE(feedAll(parser, frame.data(), frame.size(), out));
    TEST_ASSERT_EQUAL_UINT8(1, out.target_count);
    TEST_ASSERT_EQUAL_UINT8(3, out.targets[0].id);
    TEST_ASSERT_EQUAL_UINT32(2, parser.stats().invalid_range_targets);
}

void test_tracker_ema_smoothing() {
    TrackerConfig cfg;
    cfg.smoothing_alpha = 0.5f;
    TargetTracker tracker(cfg);

    RadarFrame f1{};
    f1.target_count = 1;
    f1.targets[0] = {1, 100, 1000, 10, 300};
    const RadarFrame r1 = tracker.update(f1, 100);
    TEST_ASSERT_EQUAL_INT16(100, r1.targets[0].x_mm);
    TEST_ASSERT_EQUAL_INT16(1000, r1.targets[0].y_mm);

    RadarFrame f2{};
    f2.target_count = 1;
    f2.targets[0] = {1, 200, 1200, 30, 320};
    const RadarFrame r2 = tracker.update(f2, 200);
    TEST_ASSERT_EQUAL_INT16(150, r2.targets[0].x_mm);
    TEST_ASSERT_EQUAL_INT16(1100, r2.targets[0].y_mm);
    TEST_ASSERT_EQUAL_INT16(20, r2.targets[0].speed_cm_s);
    TEST_ASSERT_EQUAL_UINT16(320, r2.targets[0].resolution_mm);
}

void test_tracker_holds_target_then_expires() {
    TrackerConfig cfg;
    cfg.hold_timeout_ms = 1000;
    TargetTracker tracker(cfg);

    RadarFrame present{};
    present.target_count = 1;
    present.targets[0] = {1, 300, 1500, 0, 300};
    tracker.update(present, 1000);

    RadarFrame empty{};
    // 500 ms later: still held
    const RadarFrame held = tracker.update(empty, 1500);
    TEST_ASSERT_EQUAL_UINT8(1, held.target_count);
    TEST_ASSERT_EQUAL_UINT8(1, held.targets[0].id);

    // 1000 ms later: boundary still held (diff == 1000, expires when > 1000)
    const RadarFrame boundary = tracker.update(empty, 2000);
    TEST_ASSERT_EQUAL_UINT8(1, boundary.target_count);

    // 1001 ms later: expired
    const RadarFrame expired = tracker.update(empty, 2001);
    TEST_ASSERT_EQUAL_UINT8(0, expired.target_count);
}

void test_tracker_single_target_slot_reassignment() {
    TrackerConfig cfg;
    cfg.smoothing_alpha = 0.5f;
    cfg.hold_timeout_ms = 1000;
    TargetTracker tracker(cfg);

    RadarFrame slot1{};
    slot1.target_count = 1;
    slot1.targets[0] = {1, 100, 1000, 0, 300};
    tracker.update(slot1, 100);

    // Person briefly disappears and returns assigned to slot 2.
    RadarFrame slot2{};
    slot2.target_count = 1;
    slot2.targets[0] = {2, 200, 1200, 10, 300};
    const RadarFrame result = tracker.update(slot2, 300);

    // Must not duplicate into 2 dots; should smoothly transition onto slot 2.
    TEST_ASSERT_EQUAL_UINT8(1, result.target_count);
    TEST_ASSERT_EQUAL_UINT8(2, result.targets[0].id);
    TEST_ASSERT_EQUAL_INT16(150, result.targets[0].x_mm);
    TEST_ASSERT_EQUAL_INT16(1100, result.targets[0].y_mm);
}

void test_tracker_millis_wraparound_safety() {
    TrackerConfig cfg;
    cfg.hold_timeout_ms = 1000;
    TargetTracker tracker(cfg);

    RadarFrame present{};
    present.target_count = 1;
    present.targets[0] = {1, 100, 1000, 0, 300};
    tracker.update(present, 0xFFFFFE00U);  // 512 ms before rollover

    RadarFrame empty{};
    // 512 + 200 = 712 ms elapsed across rollover -> still held
    const RadarFrame held = tracker.update(empty, 200U);
    TEST_ASSERT_EQUAL_UINT8(1, held.target_count);

    // 512 + 600 = 1112 ms elapsed -> expired
    const RadarFrame expired = tracker.update(empty, 600U);
    TEST_ASSERT_EQUAL_UINT8(0, expired.target_count);
}

void test_tracker_sensor_offline_timeout() {
    TrackerConfig cfg;
    cfg.sensor_offline_timeout_ms = 1000;
    cfg.hold_timeout_ms = 500;
    TargetTracker tracker(cfg);

    TEST_ASSERT_FALSE(tracker.isSensorOffline(500));
    TEST_ASSERT_TRUE(tracker.isSensorOffline(1001));

    RadarFrame present{};
    present.target_count = 1;
    present.targets[0] = {1, 100, 1000, 0, 300};
    tracker.update(present, 2000);
    TEST_ASSERT_FALSE(tracker.isSensorOffline(2500));
    TEST_ASSERT_TRUE(tracker.isSensorOffline(3001));

    // tick() expires targets when sensor goes silent
    const RadarFrame afterTick = tracker.tick(3001);
    TEST_ASSERT_EQUAL_UINT8(0, afterTick.target_count);
}

void test_format_frame_json_targets_and_offline() {
    char buf[512];

    RadarFrame frame{};
    frame.target_count = 2;
    frame.targets[0] = {1, 197, 263, -12, 320};
    frame.targets[1] = {2, -450, 1800, 35, 360};

    const size_t len = ld2450::formatFrameJson(buf, sizeof(buf), 12345, frame, false);
    TEST_ASSERT_GREATER_THAN_UINT32(0, static_cast<uint32_t>(len));
    TEST_ASSERT_EQUAL_STRING(
        "{\"timestamp_ms\":12345,\"sensor_offline\":false,\"targets\":["
        "{\"id\":1,\"x_mm\":197,\"y_mm\":263,\"speed_cm_s\":-12,\"resolution_mm\":320},"
        "{\"id\":2,\"x_mm\":-450,\"y_mm\":1800,\"speed_cm_s\":35,\"resolution_mm\":360}"
        "]}",
        buf);

    RadarFrame empty{};
    const size_t emptyLen = ld2450::formatFrameJson(buf, sizeof(buf), 99999, empty, true);
    TEST_ASSERT_GREATER_THAN_UINT32(0, static_cast<uint32_t>(emptyLen));
    TEST_ASSERT_EQUAL_STRING(
        "{\"timestamp_ms\":99999,\"sensor_offline\":true,\"targets\":[]}",
        buf);

    // Too-small buffer must fail safely and return 0.
    char tiny[16];
    TEST_ASSERT_EQUAL_UINT32(
        0, static_cast<uint32_t>(ld2450::formatFrameJson(tiny, sizeof(tiny), 1, frame, false)));
}

void test_command_frame_builders() {
    uint8_t buf[ld2450::MAX_CMD_FRAME_SIZE]{};

    const uint8_t expectedEnable[14] = {
        0xFD, 0xFC, 0xFB, 0xFA, 0x04, 0x00, 0xFF, 0x00, 0x01, 0x00,
        0x04, 0x03, 0x02, 0x01};
    TEST_ASSERT_EQUAL_UINT32(
        14, static_cast<uint32_t>(ld2450::buildEnableConfigCmd(buf, sizeof(buf))));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expectedEnable, buf, 14);

    const uint8_t expectedEnd[12] = {
        0xFD, 0xFC, 0xFB, 0xFA, 0x02, 0x00, 0xFE, 0x00, 0x04, 0x03, 0x02, 0x01};
    TEST_ASSERT_EQUAL_UINT32(
        12, static_cast<uint32_t>(ld2450::buildEndConfigCmd(buf, sizeof(buf))));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expectedEnd, buf, 12);

    const uint8_t expectedSingle[12] = {
        0xFD, 0xFC, 0xFB, 0xFA, 0x02, 0x00, 0x80, 0x00, 0x04, 0x03, 0x02, 0x01};
    TEST_ASSERT_EQUAL_UINT32(
        12, static_cast<uint32_t>(ld2450::buildSingleTargetCmd(buf, sizeof(buf))));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expectedSingle, buf, 12);

    const uint8_t expectedMulti[12] = {
        0xFD, 0xFC, 0xFB, 0xFA, 0x02, 0x00, 0x90, 0x00, 0x04, 0x03, 0x02, 0x01};
    TEST_ASSERT_EQUAL_UINT32(
        12, static_cast<uint32_t>(ld2450::buildMultiTargetCmd(buf, sizeof(buf))));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expectedMulti, buf, 12);

    ld2450::ZoneConfig zcfg{};
    zcfg.type = ld2450::ZoneFilterType::ExcludeInside;
    zcfg.zones[0] = {-1000, 500, 1000, 2000};
    const size_t zlen = ld2450::buildSetZoneConfigCmd(zcfg, buf, sizeof(buf));
    TEST_ASSERT_EQUAL_UINT32(38, static_cast<uint32_t>(zlen));
    TEST_ASSERT_EQUAL_UINT8(0x1C, buf[4]);  // body len = 28
    TEST_ASSERT_EQUAL_UINT8(0x00, buf[5]);
    TEST_ASSERT_EQUAL_UINT8(0xC2, buf[6]);  // cmd 0x00C2
    TEST_ASSERT_EQUAL_UINT8(0x00, buf[7]);
    TEST_ASSERT_EQUAL_UINT8(0x02, buf[8]);  // ExcludeInside = 2
    TEST_ASSERT_EQUAL_UINT8(0x00, buf[9]);
    // -1000 in two's complement int16_t = 0xFC18 -> LE: 0x18, 0xFC
    TEST_ASSERT_EQUAL_UINT8(0x18, buf[10]);
    TEST_ASSERT_EQUAL_UINT8(0xFC, buf[11]);
    // Footer check
    TEST_ASSERT_EQUAL_UINT8(0x04, buf[34]);
    TEST_ASSERT_EQUAL_UINT8(0x01, buf[37]);
}

void test_ack_parser_and_firmware_version_decode() {
    ld2450::Ld2450AckParser ackParser;
    ld2450::AckFrame ack{};

    // Leading noise followed by valid 0x01A0 firmware version ACK:
    // V2.02.23090617 -> type=0x0000, minor=0x02, major=0x02, build=17 06 09 23
    const uint8_t stream[] = {
        0xAA, 0xFF, 0x03, 0x00, 0x55, 0xCC,
        0xFD, 0xFC, 0xFB, 0xFA,
        0x0C, 0x00,              // body len = 12
        0xA0, 0x01,              // ACK for 0x00A0
        0x00, 0x00,              // status = success
        0x00, 0x00,              // firmware type
        0x02, 0x02,              // minor=02, major=02
        0x17, 0x06, 0x09, 0x23,  // build 23090617
        0x04, 0x03, 0x02, 0x01};

    bool parsed = false;
    for (uint8_t b : stream) {
        if (ackParser.feedByte(b, ack)) {
            parsed = true;
        }
    }

    TEST_ASSERT_TRUE(parsed);
    TEST_ASSERT_TRUE(ack.ok());
    TEST_ASSERT_EQUAL_UINT16(0x01A0, ack.ack_cmd);
    TEST_ASSERT_EQUAL_UINT32(8, static_cast<uint32_t>(ack.payload_len));

    ld2450::FirmwareVersion ver{};
    TEST_ASSERT_TRUE(ld2450::decodeFirmwareVersion(ack, ver));
    TEST_ASSERT_TRUE(ver.valid);
    TEST_ASSERT_EQUAL_STRING("V2.02.23090617", ver.text);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_decode_signed_sign_magnitude);
    RUN_TEST(test_parse_single_target_frame);
    RUN_TEST(test_parse_three_targets_and_no_target);
    RUN_TEST(test_parse_with_leading_noise_and_false_header);
    RUN_TEST(test_ring_buffer_recovers_from_truncated_frame_with_embedded_header);
    RUN_TEST(test_out_of_range_target_is_filtered);
    RUN_TEST(test_tracker_ema_smoothing);
    RUN_TEST(test_tracker_holds_target_then_expires);
    RUN_TEST(test_tracker_single_target_slot_reassignment);
    RUN_TEST(test_tracker_millis_wraparound_safety);
    RUN_TEST(test_tracker_sensor_offline_timeout);
    RUN_TEST(test_format_frame_json_targets_and_offline);
    RUN_TEST(test_command_frame_builders);
    RUN_TEST(test_ack_parser_and_firmware_version_decode);
    return UNITY_END();
}
