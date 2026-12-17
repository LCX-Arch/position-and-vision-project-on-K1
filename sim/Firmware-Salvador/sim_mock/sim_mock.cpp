#include "sim_mock.h"

#include <booster/idl/b1/LowState.h>
#include <booster/robot/b1/b1_api_const.hpp>
#include <booster/robot/b1/b1_loco_client.hpp>
#include <booster/robot/channel/channel_subscriber.hpp>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <stdexcept>
#include <thread>

#include "ipc/booster_sensor_shm.h"
#include "logging.h"
#include "robot_time.h"
#include "sensor_pub_sub.h"

namespace {

std::atomic<int> g_low_state_msgs{0};

void low_state_counter(const void* /*msg*/) {
    g_low_state_msgs.fetch_add(1, std::memory_order_relaxed);
}

template <typename Client>
auto wait_for_service(Client& client, int timeout_ms, int)
        -> decltype(client.WaitForService(timeout_ms), bool()) {
    return client.WaitForService(timeout_ms);
}

template <typename Client>
bool wait_for_service(Client&, int, long) {
    return true;
}

}  // namespace

SimMock::~SimMock() {
    stop();
}

void SimMock::start() {
    if (running) {
        return;
    }

    // Prefer the shared-memory sensor bridge when it is available.
    int probe_fd = shm_open(booster_sensor::SHM_NAME, O_RDONLY, 0666);
    if (probe_fd != -1) {
        close(probe_fd);
        for (int attempt = 0; attempt < 20; ++attempt) {
            fd = shm_open(booster_sensor::SHM_NAME, O_RDONLY, 0666);
            if (fd != -1) {
                break;
            }
            usleep(500'000);
        }
        if (fd == -1) {
            throw std::runtime_error("SimMock sensor shm_open failed");
        }

        struct stat info {};
        if (fstat(fd, &info) == -1 || info.st_size != sizeof(booster_sensor::SensorFrame)) {
            close(fd);
            fd = -1;
            throw std::runtime_error("SimMock sensor shared memory size mismatch");
        }
        ptr = mmap(0, sizeof(booster_sensor::SensorFrame), PROT_READ, MAP_SHARED, fd, 0);
        if (ptr == MAP_FAILED) {
            close(fd);
            fd = -1;
            throw std::runtime_error("SimMock sensor mmap failed");
        }
        sem = sem_open(booster_sensor::SEM_NAME, 0);
        if (sem == SEM_FAILED) {
            munmap(ptr, sizeof(booster_sensor::SensorFrame));
            ptr = MAP_FAILED;
            close(fd);
            fd = -1;
            throw std::runtime_error("SimMock sensor sem_open failed");
        }

        running = true;
        worker = std::thread(&SimMock::run, this);
        LOG_F(INFO, "SimMock sensor started");
        return;
    }

    // Booster Studio SDK path.
    LOG_F(INFO, "SimMock: waiting for rt/low_state from booster-physics");

    booster::robot::ChannelSubscriber<booster_interface::msg::LowState> low_state_sub(
            booster::robot::b1::kTopicLowState, &low_state_counter);
    low_state_sub.InitChannel();

    // booster-physics needs a moment after the container starts.  20 s is
    // generous; the renderer/physics typically come up in ~5 s.
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(20);
    while (std::chrono::steady_clock::now() < deadline) {
        if (g_low_state_msgs.load(std::memory_order_relaxed) > 0)
            break;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    if (g_low_state_msgs.load(std::memory_order_relaxed) == 0) {
        LOG_F(ERROR, "SimMock: no rt/low_state after 20 s - is booster-physics running?");
        low_state_sub.CloseChannel();
        return;
    }

    LOG_F(INFO, "SimMock: rt/low_state alive (%d msgs), switching to walking mode",
          g_low_state_msgs.load(std::memory_order_relaxed));

    booster::robot::b1::B1LocoClient client;
    client.Init();
    if (!wait_for_service(client, 5000, 0)) {
        LOG_F(ERROR, "SimMock: locomotion RPC service not available");
        low_state_sub.CloseChannel();
        return;
    }

    const int32_t ret = client.ChangeMode(booster::robot::RobotMode::kWalking);
    if (ret != 0) {
        LOG_F(ERROR, "SimMock: ChangeMode(kWalking) failed with status %d", ret);
    } else {
        LOG_F(INFO, "SimMock: ChangeMode(kWalking) succeeded");
    }

    low_state_sub.CloseChannel();
}

void SimMock::stop() {
    if (!running) {
        return;
    }
    running = false;
    if (sem != SEM_FAILED) {
        sem_post(sem);
    }
    if (worker.joinable()) {
        worker.join();
    }
    if (ptr != MAP_FAILED) {
        munmap(ptr, sizeof(booster_sensor::SensorFrame));
        ptr = MAP_FAILED;
    }
    if (fd != -1) {
        close(fd);
        fd = -1;
    }
    if (sem != SEM_FAILED) {
        sem_close(sem);
        sem = SEM_FAILED;
    }
}

void SimMock::run() {
    while (running) {
        if (sem_wait(sem) == -1 && errno == EINTR) {
            continue;
        }
        if (!running) {
            break;
        }

        booster_sensor::SensorFrame frame{};
        std::memcpy(&frame, ptr, sizeof(frame));
        IMUJointState state{};
        for (int i = 0; i < 3; ++i) {
            state.imu.gyro[i] = frame.gyro[i];
            state.imu.rpy[i] = frame.rpy[i];
            state.imu.acc[i] = frame.acc[i];
        }
        for (uint32_t i = 0; i < booster_sensor::JOINT_COUNT; ++i) {
            state.parallel[i].q = frame.parallel[i].q;
            state.parallel[i].dq = frame.parallel[i].dq;
            state.parallel[i].ddq = frame.parallel[i].ddq;
            state.parallel[i].tau_est = frame.parallel[i].tau_est;
            state.serial[i].q = frame.serial[i].q;
            state.serial[i].dq = frame.serial[i].dq;
            state.serial[i].ddq = frame.serial[i].ddq;
            state.serial[i].tau_est = frame.serial[i].tau_est;
        }

        state.timestamp_us = frame.timestamp_sec * 1'000'000 + frame.timestamp_nanosec / 1000;
        auto shared_state = std::make_shared<IMUJointState>(state);
        htwk::imu_joint_states_channel.publish(shared_state);
        htwk::imu_joint_history.put(state.timestamp_us, shared_state);
        if (htwk::imu_joint_history.size() > 2000) {
            htwk::imu_joint_history.clear_last_n(100);
        }
    }
}
