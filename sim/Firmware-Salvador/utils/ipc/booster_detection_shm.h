#pragma once

#include <cstddef>
#include <cstdint>

namespace booster_detection {

const char* const SHM_NAME = "/htwk_detection_shm";
const char* const SEM_NAME = "/htwk_detection_sem";
constexpr std::size_t MAX_DETECTIONS = 64;

struct DetectionItem {
    float center_x;
    float center_y;
    float size_x;
    float size_y;
    float confidence;
    char class_id[24];
};

struct DetectionFrame {
    uint64_t timestamp_sec;
    uint64_t timestamp_nanosec;
    uint32_t count;
    DetectionItem items[MAX_DETECTIONS];
};

}  // namespace booster_detection
