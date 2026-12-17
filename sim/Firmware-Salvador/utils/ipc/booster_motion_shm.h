#pragma once

#include <cstdint>

namespace booster_motion {

const char* const SHM_NAME = "/htwk_motion_shm";
const char* const SEM_NAME = "/htwk_motion_sem";
constexpr uint32_t CHANGE_MODE = 2000;
constexpr uint32_t MOVE = 2001;
constexpr uint32_t ROTATE_HEAD = 2004;
constexpr uint32_t GET_UP = 2008;

struct MotionFrame {
    uint64_t sequence;
    volatile uint64_t ack_sequence;
    uint32_t api_id;
    float params[3];
};

}  // namespace booster_motion
