#ifndef TARGET_TRACKER_H
#define TARGET_TRACKER_H

#include <cstdint>

#include "ld2450_parser.h"

namespace ld2450 {

struct TrackerConfig {
    // Higher values react faster; 0.65 keeps light smoothing without obvious lag.
    float smoothing_alpha = 0.65f;
    // Retain briefly lost targets for 1 second to reduce flicker.
    uint32_t hold_timeout_ms = 1000;
    // Mark sensor offline if no valid frame arrives within this window.
    uint32_t sensor_offline_timeout_ms = 1000;
};

class TargetTracker {
public:
    explicit TargetTracker(const TrackerConfig& config = TrackerConfig{});

    void reset();

    // Update tracker state with a freshly parsed radar frame at timestamp now_ms.
    // Returns the smoothed and held targets sorted by slot ID (1..3).
    RadarFrame update(const RadarFrame& detected, uint32_t now_ms);

    // Expire stale targets when no new frame has arrived.
    RadarFrame tick(uint32_t now_ms);

    // Returns true when valid frames have stopped arriving for longer than
    // sensor_offline_timeout_ms (or never arrived within that window after boot).
    bool isSensorOffline(uint32_t now_ms) const;

    const TrackerConfig& config() const { return config_; }

private:
    struct TrackedSlot {
        bool active = false;
        RadarTarget target{};
        uint32_t last_seen_ms = 0;
    };

    void expireStaleSlots(uint32_t now_ms);
    RadarFrame collectVisibleTargets() const;
    int16_t smoothValue(int16_t detected, int16_t previous) const;

    TrackerConfig config_;
    TrackedSlot slots_[MAX_TARGETS];
    bool has_received_frame_ = false;
    uint32_t last_frame_ms_ = 0;
};

}  // namespace ld2450

#endif  // TARGET_TRACKER_H
