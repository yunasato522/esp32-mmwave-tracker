#include "target_tracker.h"

#include <cmath>

namespace ld2450 {

TargetTracker::TargetTracker(const TrackerConfig& config) : config_(config) {
    reset();
}

void TargetTracker::reset() {
    for (uint8_t i = 0; i < MAX_TARGETS; ++i) {
        slots_[i] = TrackedSlot{};
    }
    has_received_frame_ = false;
    last_frame_ms_ = 0;
}

int16_t TargetTracker::smoothValue(int16_t detected, int16_t previous) const {
    const float blended = config_.smoothing_alpha * static_cast<float>(detected) +
                          (1.0f - config_.smoothing_alpha) *
                              static_cast<float>(previous);
    return static_cast<int16_t>(std::lround(blended));
}

void TargetTracker::expireStaleSlots(uint32_t now_ms) {
    for (uint8_t i = 0; i < MAX_TARGETS; ++i) {
        if (!slots_[i].active) {
            continue;
        }
        // Unsigned subtraction handles uint32_t millis() wraparound safely.
        if (static_cast<uint32_t>(now_ms - slots_[i].last_seen_ms) >
            config_.hold_timeout_ms) {
            slots_[i].active = false;
        }
    }
}

RadarFrame TargetTracker::collectVisibleTargets() const {
    RadarFrame output{};
    for (uint8_t i = 0; i < MAX_TARGETS; ++i) {
        if (slots_[i].active) {
            output.targets[output.target_count++] = slots_[i].target;
        }
    }
    return output;
}

RadarFrame TargetTracker::update(const RadarFrame& detected, uint32_t now_ms) {
    has_received_frame_ = true;
    last_frame_ms_ = now_ms;

    // LD2450 target IDs are sensor slots rather than persistent person IDs.
    // In the unambiguous single-target case (1 detected in an inactive slot,
    // 1 previously active slot missing), migrate the previous state so the
    // hold window does not produce a duplicate dot.
    if (detected.target_count == 1) {
        const uint8_t detected_id = detected.targets[0].id;
        if (detected_id >= 1 && detected_id <= MAX_TARGETS) {
            const uint8_t new_idx = static_cast<uint8_t>(detected_id - 1);
            if (!slots_[new_idx].active) {
                uint8_t missing_count = 0;
                uint8_t missing_idx = 0;
                for (uint8_t i = 0; i < MAX_TARGETS; ++i) {
                    if (slots_[i].active && i != new_idx) {
                        missing_count++;
                        missing_idx = i;
                    }
                }
                if (missing_count == 1) {
                    slots_[new_idx] = slots_[missing_idx];
                    slots_[new_idx].target.id = detected_id;
                    slots_[missing_idx].active = false;
                }
            }
        }
    }

    for (uint8_t i = 0; i < detected.target_count; ++i) {
        const RadarTarget& incoming = detected.targets[i];
        if (incoming.id < 1 || incoming.id > MAX_TARGETS) {
            continue;
        }

        const uint8_t idx = static_cast<uint8_t>(incoming.id - 1);
        RadarTarget smoothed = incoming;

        if (slots_[idx].active) {
            smoothed.x_mm = smoothValue(incoming.x_mm, slots_[idx].target.x_mm);
            smoothed.y_mm = smoothValue(incoming.y_mm, slots_[idx].target.y_mm);
            smoothed.speed_cm_s =
                smoothValue(incoming.speed_cm_s, slots_[idx].target.speed_cm_s);
        }

        slots_[idx].active = true;
        slots_[idx].target = smoothed;
        slots_[idx].last_seen_ms = now_ms;
    }

    expireStaleSlots(now_ms);
    return collectVisibleTargets();
}

RadarFrame TargetTracker::tick(uint32_t now_ms) {
    expireStaleSlots(now_ms);
    return collectVisibleTargets();
}

bool TargetTracker::isSensorOffline(uint32_t now_ms) const {
    if (!has_received_frame_) {
        return now_ms > config_.sensor_offline_timeout_ms;
    }
    return static_cast<uint32_t>(now_ms - last_frame_ms_) >
           config_.sensor_offline_timeout_ms;
}

}  // namespace ld2450
