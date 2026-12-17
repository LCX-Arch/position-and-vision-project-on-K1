#pragma once

#include <semaphore.h>
#include <sys/mman.h>

#include <atomic>
#include <thread>

/**
 * Simulation entry point.
 *
 * Supports two simulation backends:
 *  - Booster Studio SDK path: waits for rt/low_state and switches the virtual
 *    robot to walking mode via the locomotion client.
 *  - Shared-memory sensor path: consumes SensorFrame data produced by the
 *    studio_camera_shm_publisher bridge and publishes IMU/joint state.
 */
class SimMock {
public:
    SimMock() = default;
    ~SimMock();

    void start();
    void stop();

private:
    void run();

    std::atomic<bool> running{false};
    std::thread worker;
    int fd = -1;
    void* ptr = MAP_FAILED;
    sem_t* sem = SEM_FAILED;
    float last_odo_yaw = 0.0f;
};
