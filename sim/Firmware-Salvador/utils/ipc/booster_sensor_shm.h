#pragma once

#include <cstdint>

namespace booster_sensor {

const char* const SHM_NAME = "/htwk_sensor_shm";
const char* const SEM_NAME = "/htwk_sensor_sem";
constexpr uint32_t JOINT_COUNT = 22;

struct MotorState {
    float q;
    float dq;
    float ddq;
    float tau_est;
};

struct SensorFrame {
    uint64_t timestamp_sec;
    uint64_t timestamp_nanosec;
    float gyro[3];
    float rpy[3];
    float acc[3];
    MotorState parallel[JOINT_COUNT];
    MotorState serial[JOINT_COUNT];
};

}  // namespace booster_sensor
